"""RK map navigation and optional EKF-guided MOVE control over V13."""

import argparse
from collections import deque
from contextlib import contextmanager
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
from pathlib import Path
import sys
import threading
import time
from urllib.parse import parse_qs, urlsplit
import uuid

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'mcu' / 'tools'))
from mcu_v11 import (EXECUTING, LEASE_STATES, RX_FAULT, STOP, STOP_CONFIRMED, LinkError, Rejected,
                     QueuePlan, RequestCancelled, error_record)
from v12_feedback_worker import FeedbackWorker
from v11_ekf_worker import EkfWorker
from v11_map_plan import CollisionError, PlanningError, TURN_TOLERANCE_RAD, load_map
from v11_obstacles import DynamicObstacles
from v12_dock_control import DockSettings, dock_sites, dock_segment, reverse_plan, camera_reverse_plan
from v13_move_control import LineReference, MoveController


PHASES = ('idle', 'loading', 'ready', 'arming', 'move', 'turn',
          'barrier', 'stopping', 'complete', 'failed')
SOURCE_MAX_AGE_S = .500
RENEW_BEFORE_S = 5.
REPLAN_INTERVAL_S = 1.
# Reuse the existing simple-p2p host scan timeout, not an MCU fault threshold.
OBSTACLE_SCAN_TIMEOUT_S = .75
START_SCAN_WAIT_S = 2.
OBSTACLE_WORK_INTERVAL_S = .02
MCU_CANCELLED = 1
ARRIVAL_REACHED = 8
POSE_DISTANCE_TOLERANCE_M = .02
POSE_HEADING_TOLERANCE_RAD = math.radians(2.)
AMCL_CORRECTION_DISTANCE_M = .20
AMCL_CORRECTION_YAW_RAD = math.radians(10.)
MAP_ARRIVAL_DISTANCE_M = .10
DOCK_PHOTO_TIMEOUT_S = 3.
EKF_STOP_LINEAR_M_S = math.pi * .20 * .2 / 60.
EKF_STOP_ANGULAR_RAD_S = 2. * EKF_STOP_LINEAR_M_S / .30


def angle(value):
    return math.atan2(math.sin(value), math.cos(value))


def pose_of(sample):
    return dict(x=sample.x, y=sample.y, yaw=sample.yaw)


def same_pose(current, reference):
    if current is None:
        return False
    distance = math.hypot(current['x'] - reference['x'], current['y'] - reference['y'])
    heading = abs(angle(current['yaw'] - reference['yaw']))
    return distance <= POSE_DISTANCE_TOLERANCE_M and heading <= POSE_HEADING_TOLERANCE_RAD


def compose(first, second):
    c, s = math.cos(first['yaw']), math.sin(first['yaw'])
    return dict(x=first['x'] + c * second['x'] - s * second['y'],
                y=first['y'] + s * second['x'] + c * second['y'],
                yaw=angle(first['yaw'] + second['yaw']))


def inverse(pose):
    c, s = math.cos(pose['yaw']), math.sin(pose['yaw'])
    return dict(x=-c * pose['x'] - s * pose['y'],
                y=s * pose['x'] - c * pose['y'], yaw=-pose['yaw'])


# 串口在独立进程持续查询；导航与 ROS 只消费内存中的反馈历史。
class Navigation:
    def __init__(self, grid, localizer=None, *, mode='ready', clock=time.monotonic, scanner=None,
                 obstacle_scan_timeout_s=OBSTACLE_SCAN_TIMEOUT_S, ekf=None, ekf_turn_test=False,
                 continuous_amcl=False, camera=None,
                 dock_single_step_test=False, dock_config_path=None, move_correction=False):
        if not math.isfinite(obstacle_scan_timeout_s) or obstacle_scan_timeout_s <= 0:
            raise ValueError('Obstacle scan timeout must be positive and finite')
        self.grid, self.localizer, self.mode, self.clock = grid, localizer, mode, clock
        self.continuous_amcl = continuous_amcl
        self.amcl_session_id = None
        self.goal = (dict(target=None, phase='idle', map_arrived=None, distance_m=None, reason=None)
                     if continuous_amcl else None)
        self.goal_stop_time = None
        self.goal_task = None
        self.scanner = scanner
        self.ekf = ekf
        self.camera = camera
        self.dock_settings = DockSettings(grid.metadata()['map_id'], dock_config_path)
        self.dock = dict(phase='idle', message='回桩待命', frame_seq=None, photo_id=None)
        self.dock_motion = None
        self.dock_camera_gap = None
        self.dock_deadline = self.dock_solution = None
        self.dock_search_travel = self.dock_search_yaw = 0.
        self.dock_search_index = 0
        self.dock_plan = None
        self.dock_single_plan = None
        self.dock_capture = None
        self.dock_single_step_test = dock_single_step_test
        self.dock_stop_outcome = None
        if move_correction and ekf is None:
            raise ValueError('直行纠偏需要 EKF')
        self.move_correction = move_correction
        self.ekf_alignment = None
        self.move_controller = self.move_controller_key = None
        self.move_sent_at = None
        self.move_control = dict(enabled=move_correction, phase='idle', message=None)
        self.ekf_turn = (dict(phase='idle', message='仅试验单次原地转向 90°，不会直行',
                              target_deg=90., turned_deg=0., direction=None) if ekf_turn_test else None)
        self.ekf_turn_plan = None
        self.ekf_turn_last_yaw = None
        self.ekf_turn_outcome = None
        self.obstacles = DynamicObstacles(grid)
        self.obstacle_scan_timeout_s = obstacle_scan_timeout_s
        self.scan_stamp = self.last_usable_scan = None
        self.scan_not_before_mono = None
        self.scan_points = self.scan_expires = None
        self.scan_status = 'unavailable'
        self.obstacle_hits = {}
        self.clear_work = None
        self.avoidance_phase, self.avoidance_message, self.replans = 'watching', None, 0
        self.detour = None
        self.lock = threading.RLock()
        self.latest = None
        self.connected = False
        self.source = self.source_time = None
        self.alignment = self.origin = None
        self.localization = dict(mode='unlocalized', reason='请在地图上标出当前位置和朝向')
        self.trail = deque(maxlen=1200)
        self.plan = self.route = None
        self.work = None
        self.pending = None
        self.lease_task = None
        self.stop_requested = False
        self.stop_revision = 0
        self.stop_ack = self.stop_verified = None
        self.stop_evidence = None
        self.error = None
        self.last_scan_failure = None
        self.feedback = None
        self.feedback_cursor = 0
        self.feedback_missed = 0
        self.feedback_lock = threading.Lock()
        self.feedback_error = None
        self.trace_move_control = False

    def _invalidate(self, reason):
        if self.continuous_amcl and self.localizer is not None:
            self.localizer.stop_tracking()
        self.amcl_session_id = None
        if self.goal is not None:
            self.goal.update(target=None, phase='cancelled', map_arrived=None, distance_m=None, reason=reason)
            self.goal_stop_time = None
            self.goal_task = None
        if self._dock_active():
            self._end_dock('failed', reason)
        if self._ekf_turn_active():
            self._end_ekf_turn('failed', reason)
        if self.detour is not None:
            self._cancel_detour(reason)
        self.alignment = self.origin = self.plan = self.route = None
        self.ekf_alignment = None
        self.move_controller = self.move_controller_key = None
        self._clear_obstacles()
        self.trail.clear()
        self.localization = dict(mode='unlocalized', reason=reason)

    def _tracking(self):
        if not self.continuous_amcl or self.localizer is None:
            return None
        return self.localizer.tracking_snapshot()

    def _amcl_observation(self, tracking):
        if (tracking is None or self.localization['mode'] != 'amcl'
                or self.amcl_session_id != tracking['session_id']):
            return False
        odom = tracking['odom_pose']
        sample = self.latest.status if self.latest is not None else None
        return bool(odom and sample and (odom['boot'], odom['epoch']) == (sample.boot, sample.epoch))

    def _apply_amcl_reference(self, tracking):
        self.alignment = dict(tracking['alignment'])
        self.localization.update(stamp_ns=tracking['map_pose']['stamp_ns'])
        self._clear_obstacles()
        self.scan_not_before_mono = self.clock()
        self.trail.clear()
        self.trail.append(self._map_pose())

    def _amcl_correction(self, tracking):
        if self.alignment is None or not self._amcl_observation(tracking):
            return None, None
        predicted = compose(self.alignment, tracking['odom_pose'])
        measured = tracking['map_pose']
        return (math.hypot(measured['x'] - predicted['x'], measured['y'] - predicted['y']),
                angle(measured['yaw'] - predicted['yaw']))

    def _map_replan(self, reason, *, stopped=False):
        self.goal.update(phase='replanning', map_arrived=False, reason=reason)
        self.detour = dict(goal=dict(self.goal['target']), attempt=None, retry_at=0.,
                           map_replan=True, reference_applied=False)
        self.avoidance_phase, self.avoidance_message = 'stopping', reason
        if stopped:
            self.stop_verified = True
            self.lease_task = None
        else:
            self._queue_stop()

    # 执行参考只在真实停车后改变；AMCL 新帧仅决定是否停车，不移动行驶中的车标。
    def _amcl_cycle(self):
        tracking = self._tracking()
        with self.lock:
            if self.goal is None or self.alignment is None or self.latest is None:
                return
            if self._ekf_turn_active() or (self.route is self.ekf_turn_plan and self.ekf_turn_plan is not None):
                return
            sample = self.latest.status
            goal = self.goal
            if goal['target'] is None or goal['phase'] in ('complete', 'cancelled', 'idle'):
                return
            if sample.first_error not in (0, MCU_CANCELLED) or sample.first_drive_error or sample.flags & RX_FAULT:
                return
            stopped = self._stationary() and bool(sample.flags & STOP_CONFIRMED)
            if (sample.state == 8 and sample.flags & ARRIVAL_REACHED and stopped and self.detour is None
                    and self.goal_task == (sample.boot, sample.epoch, sample.task)):
                if self.goal_stop_time is None:
                    self.goal_stop_time = self.source_time
                goal.update(phase='unverified', map_arrived=None, reason='动作完成，等待停车后的 AMCL 确认地图到点')
            if not self._amcl_observation(tracking):
                return
            if goal['phase'] == 'unverified':
                if (not stopped or not tracking['fresh']
                        or tracking['source_monotonic_s'] <= self.goal_stop_time):
                    return
                measured, target = tracking['map_pose'], goal['target']
                distance = math.hypot(measured['x'] - target['x'], measured['y'] - target['y'])
                goal['distance_m'] = distance
                if distance <= MAP_ARRIVAL_DISTANCE_M:
                    self._apply_amcl_reference(tracking)
                    goal.update(phase='complete', map_arrived=True, reason='AMCL 已确认地图到点')
                    return
                self._map_replan('动作完成但地图未到点，重新规划', stopped=True)
            elif goal['phase'] == 'executing' and tracking['fresh']:
                distance, yaw = self._amcl_correction(tracking)
                if distance >= AMCL_CORRECTION_DISTANCE_M or abs(yaw) >= AMCL_CORRECTION_YAW_RAD:
                    self._map_replan('AMCL 累计修正达到阈值，停车后重新规划')
            detour = self.detour
            if (detour is not None and self.stop_verified and not self.stop_requested
                    and stopped and not detour.get('reference_applied')):
                # 失效时使用同会话最后可信变换，不能制造新的定位结果。
                self._apply_amcl_reference(tracking)
                detour['reference_applied'] = True
                detour.pop('remaining', None)
                detour['map_replan'] = True
                detour['attempt'] = None
                self.goal.update(phase='replanning', map_arrived=False,
                                 reason='已停稳并更新地图参考，等待新雷达配对后重新规划')
                self.avoidance_phase, self.avoidance_message = 'waiting', self.goal['reason']

    def _fresh(self):
        if not self.connected or self.latest is None:
            return False
        sample = self.latest.status
        return (sample.source_valid and self.source_time is not None
                and 0 <= self.clock() - self.source_time < SOURCE_MAX_AGE_S)

    def _stationary(self):
        if not self._fresh():
            return False
        sample = self.latest.status
        parked = (not sample.flags & (EXECUTING | RX_FAULT) and not sample.first_drive_error
                  and max(abs(sample.left_tenths_rpm), abs(sample.right_tenths_rpm)) <= 2)
        if parked and self.move_correction:
            estimate = self.ekf.ekf_snapshot()
            return (estimate is not None and estimate['fresh']
                    and abs(estimate['linear_x_m_s']) <= EKF_STOP_LINEAR_M_S
                    and abs(estimate['angular_z_rad_s']) <= EKF_STOP_ANGULAR_RAD_S)
        return parked

    def _require_stationary(self):
        if not self._stationary():
            raise ValueError('需要新鲜有效的里程计、底盘无故障且小车已停稳')
        return self.latest.status

    def _map_pose(self):
        if self.alignment is None or not self._fresh():
            return None
        if self.move_correction:
            estimate = self.ekf.ekf_snapshot()
            if self.ekf_alignment is None or estimate is None or not estimate['fresh']:
                return None
            return compose(self.ekf_alignment, estimate['pose'])
        return compose(self.alignment, pose_of(self.latest.status))

    # 只有新的有效 MCU 测量能续鲜；boot 或 epoch 改变时必须重新定位。
    def observe(self, exchange):
        if self.feedback is not None:
            self._consume_feedback()
            return
        self._observe_exchange(exchange)

    def _observe_exchange(self, exchange):
        sample = exchange.status
        identity = sample.boot, sample.epoch
        key = (*identity, sample.sample_sequence, sample.measurement_tick_ms)
        with self.lock:
            previous = self.latest
            self.latest, self.connected = exchange, True
            if previous and (previous.status.boot, previous.status.epoch) != identity:
                self._invalidate('MCU 会话已变化，请重新定位')
                self.stop_ack = self.stop_verified = None
                self.stop_evidence = None
            if exchange.opcode == STOP and sample.ack_result == 0:
                self.stop_ack = True
            distinct = sample.source_valid and key != self.source
            if distinct:
                self.source = key
                self.source_time = exchange.sent_at - (sample.source_age_ms + 1) / 1000
            if not sample.source_valid:
                if self.alignment is not None:
                    self._invalidate('里程计失效，请重新定位')
            elif distinct and self._fresh():
                pose = self._map_pose()
                if pose is not None and (not self.trail or pose != self.trail[-1]):
                    self.trail.append(pose)
        if self.localizer is not None:
            self.localizer.publish(exchange)
        if self.scanner is not None:
            self.scanner.publish(exchange)
        if self.ekf is not None:
            self.ekf.publish(exchange)

    def _consume_feedback(self):
        # 命令结果与后台消费都走同一游标，避免较新的 ACK 越过尚未读到的失效样本。
        with self.feedback_lock:
            batch = self.feedback.history_since(self.feedback_cursor)
            if batch['missed']:
                self.feedback_missed += batch['missed']
                for adapter in (self.scanner, self.localizer, self.ekf):
                    if adapter is not None:
                        adapter.invalidate_history()
                with self.lock:
                    self._invalidate('反馈缓存遗漏，请重新定位')
                    self.pending = self.lease_task = None
                    self.error = '反馈缓存遗漏（cache_overrun），已取消待执行路线'
                    sample = batch['exchanges'][-1].status
                    if self.mode == 'drive' and sample.flags & EXECUTING:
                        self._queue_stop()
                print(json.dumps(dict(event='v12_feedback_overrun', missed=batch['missed'],
                                      cursor=batch['cursor'])), flush=True)
            for exchange in batch['exchanges']:
                self._observe_exchange(exchange)
            self.feedback_cursor = batch['cursor']
            if not batch['connected']:
                error = batch['error']
                raise LinkError(error['message'] if error else '串口采集进程已退出')

    def _run_feedback_consumer(self, closed):
        try:
            while not closed.wait(.01):
                self._consume_feedback()
                self._ekf_turn_cycle()
                self._dock_cycle()
                # 纠偏不能等待主导航的扫掠检查或重新规划完成。
                self._move_correction_cycle(self.feedback, consume_feedback=False)
        except Exception as exc:
            with self.lock:
                self.feedback_error = exc
                self.error = str(exc)
                self.connected = False
                self.pending = self.lease_task = None
                self._invalidate('串口已关闭，请重新连接并定位')

    def _clear_obstacles(self):
        self.obstacles.clear()
        self.scan_stamp = self.last_usable_scan = None
        self.scan_not_before_mono = None
        self.scan_points = self.scan_expires = None
        self.scan_status = 'unavailable'
        self.obstacle_hits.clear()
        self.clear_work = None

    def _scan_points(self):
        if self._scan_current():
            return self.scan_points
        return None

    def _scan_current(self):
        return self.scan_expires is not None and self.clock() < self.scan_expires and self._fresh()

    def _scan_diagnostics(self):
        diagnostic = getattr(self.scanner, 'diagnostics', None)
        now = self.clock()
        return dict(localization=self.localization['mode'], source_fresh=self._fresh(),
                    source_age_ms=(None if self.source_time is None else (now-self.source_time)*1000),
                    cached_scan_stamp_ns=self.scan_stamp,
                    cached_scan_remaining_ms=(None if self.scan_expires is None else
                                              (self.scan_expires-now)*1000),
                    pairing=diagnostic() if callable(diagnostic) else None)

    def _record_scan_failure(self, event, stage, error):
        self.last_scan_failure = dict(event=event, stage=stage, error=error,
                                      automatic_resume=self.detour is not None,
                                      task=self.latest.status.task if self.latest else None,
                                      monotonic_s=self.clock(), diagnostic=self._scan_diagnostics())
        print(json.dumps(self.last_scan_failure, ensure_ascii=False), flush=True)

    # 按扫描时刻的实测里程计投影障碍；提交前再次核对定位及数据时效。
    def update_scan(self):
        with self.lock:
            if self.alignment is None or not self._fresh():
                return
            anchor, last_stamp, not_before = self.alignment, self.scan_stamp, self.scan_not_before_mono
            ekf_anchor = self.ekf_alignment
            identity = self.latest.status.boot, self.latest.status.epoch
        frame = self.scanner.latest_observation()
        if frame is None or (last_stamp is not None and frame['stamp_ns'] <= last_stamp):
            return
        if not_before is not None and frame['source_mono'] <= not_before:
            return
        odom = frame['pose']
        if (odom['boot'], odom['epoch']) != identity:
            return
        stamp = frame['stamp_ns']
        if not frame['usable']:
            scan_status = ('filtered_ranges' if frame.get('finite_count', 0) else
                           'invalid_ranges' if frame.get('invalid_count', 0) else
                           'no_return' if frame.get('no_return_count', 0) else 'no_usable_ranges')
            points, hits, rays = None, frozenset(), ()
        else:
            if self.move_correction:
                estimate_pose = self.ekf.pose_at(stamp)
                if estimate_pose is None:
                    return
                pose = compose(ekf_anchor, estimate_pose)
            else:
                pose = compose(anchor, odom)
            c, s = math.cos(pose['yaw']), math.sin(pose['yaw'])

            def project(x, y):
                return pose['x'] + c*x - s*y, pose['y'] + s*x + c*y

            scan_status = 'usable'
            points = tuple(project(x, y) for x, y in frame['points'])
            hits = self.grid.obstacle_cells(points)
            rays = tuple((*project(x0, y0), *project(x1, y1)) for x0, y0, x1, y1 in frame['clear_rays'])
        with self.lock:
            if self.alignment is not anchor or not self._fresh() or self.clock() >= frame['expires_mono']:
                return
            if self.scan_stamp is not None and stamp <= self.scan_stamp:
                return
            self.scan_stamp, self.scan_expires = stamp, frame['expires_mono']
            self.scan_status, self.scan_points = scan_status, points
            self.clear_work = None
            if points is not None:
                self.last_usable_scan = frame['source_mono']
                older_cells = self.obstacles.cells - hits
                self.obstacles.cells |= hits
                self.obstacle_hits.update(dict.fromkeys(hits, stamp))
                if older_cells and rays:
                    self.clear_work = anchor, stamp, frame['source_mono'], older_cells, rays

    # 射线在锁外计算，清除时保留同一帧及更新帧命中的障碍。
    def clear_obstacle_rays(self):
        with self.lock:
            work, self.clear_work = self.clear_work, None
        if work is None:
            return
        anchor, stamp, source_mono, cells, rays = work
        cleared = self.obstacles.cleared_cells(cells, rays)
        with self.lock:
            if (self.alignment is not anchor or self._scan_points() is None
                    or self.clock() - source_mono >= self.obstacle_scan_timeout_s):
                return
            # A hit from this scan or a newer one overrides the older clear ray.
            cleared = {cell for cell in cleared if self.obstacle_hits.get(cell, stamp) < stamp}
            self.obstacles.cells -= cleared
            for cell in cleared:
                del self.obstacle_hits[cell]

    def run_obstacle_worker(self, closed, work):
        while not closed.wait(OBSTACLE_WORK_INTERVAL_S):
            work()

    def _cancel_detour(self, reason):
        if self.detour is not None and self.goal is not None:
            self.goal.update(target=None, phase='cancelled', map_arrived=None, reason=reason)
        self.detour = None
        self.avoidance_phase, self.avoidance_message = 'cancelled', reason

    @contextmanager
    def _stationary_work(self, name):
        with self.lock:
            if self.work or self.stop_requested or self.detour is not None or self._ekf_turn_active() or self._dock_active():
                raise ValueError('当前操作正在处理')
            self._require_stationary()
            self.work, self.error = name, None
            stop_revision = self.stop_revision
        try:
            yield stop_revision
        finally:
            with self.lock:
                if self.work == name:
                    self.work = None

    # 手动对齐建立地图到里程计的变换；对齐期间车体移动则放弃。
    def align(self, seed, mode):
        with self._stationary_work('localizing' if mode == 'amcl' else 'aligning') as stop_revision:
            with self.lock:
                before = self.latest.status
                initial = pose_of(before)
                self.plan = self.route = None
                previous_alignment = self.alignment
                if self.goal is not None:
                    self.goal.update(target=None, phase='idle', map_arrived=None, distance_m=None, reason=None)
                    self.goal_stop_time = None
                    self.goal_task = None
            try:
                if mode == 'amcl':
                    if self.localizer is None:
                        raise ValueError('AMCL 当前不可用，可手动对齐')
                    if self.continuous_amcl:
                        map_pose, odom_pose = self.localizer.localize(
                            seed, cancelled=lambda: self.stop_revision != stop_revision)
                    else:
                        map_pose, odom_pose = self.localizer.localize(seed)
                else:
                    if self.continuous_amcl and self.localizer is not None:
                        self.localizer.stop_tracking()
                    map_pose = seed
                with self.lock:
                    current = self._require_stationary()
                    if (current.boot, current.epoch) != (before.boot, before.epoch):
                        raise ValueError('定位期间 MCU 会话已变化')
                    if self.stop_revision != stop_revision:
                        raise ValueError('定位已取消')
                    if mode == 'manual':
                        odom_pose = pose_of(current)
                        if not same_pose(odom_pose, initial):
                            raise ValueError('置零期间车体位置发生变化，请停稳后重试')
                    alignment = compose(map_pose, inverse(odom_pose))
                    if self.move_correction:
                        estimate = self.ekf.ekf_snapshot()
                        if estimate is None or not estimate['fresh']:
                            raise ValueError('定位需要新鲜 EKF 位姿')
                        map_current = compose(alignment, pose_of(current))
                        self.ekf_alignment = compose(map_current, inverse(estimate['pose']))
                    self.alignment = alignment
                    self.move_controller = self.move_controller_key = None
                    self._clear_obstacles()
                    self.origin = dict(x=odom_pose['x'], y=odom_pose['y'], yaw=odom_pose['yaw'])
                    self.localization = dict(mode=mode, reason=None, stamp_ns=map_pose.get('stamp_ns'),
                                             boot=str(current.boot), epoch=current.epoch)
                    self.amcl_session_id = (self._tracking()['session_id']
                                            if mode == 'amcl' and self.continuous_amcl else None)
                    self.trail.clear()
                    self.trail.append(self._map_pose())
            except Exception as exc:
                if self.continuous_amcl and self.localizer is not None:
                    self.localizer.stop_tracking()
                with self.lock:
                    if self.continuous_amcl and previous_alignment is not None and self.alignment is previous_alignment:
                        self.localization['reason'] = str(exc)
                    else:
                        self._invalidate(str(exc))
                raise

    # 规划后重新核对起点和定位，避免执行过期预览。
    def preview(self, goal):
        with self._stationary_work('planning') as stop_revision:
            tracking = self._tracking()
            with self.lock:
                if self._amcl_observation(tracking) and tracking['fresh']:
                    self._apply_amcl_reference(tracking)
                anchor, pose = self.alignment, self._map_pose()
                self.plan = None
                if pose is None:
                    raise ValueError('请先完成地图定位')
                cells = self.obstacles.cells
            plan = (self.grid.plan(pose, goal, obstacle_cells=cells)
                    if self.scanner is not None else self.grid.plan(pose, goal))
            plan = self._guided_plan(plan)
            with self.lock:
                if (self.stop_revision != stop_revision or anchor is not self.alignment
                        or not same_pose(self._map_pose(), pose)):
                    raise ValueError('规划期间起点已变化，请重新预览')
                self.plan = dict(plan, id=uuid.uuid4().hex)

    def _guided_plan(self, plan):
        if not self.move_correction or plan['no_motion']:
            return plan
        segments = [dict(segment, guided=True) if segment['kind'] == 'move' else dict(segment)
                    for segment in plan['segments']]
        checksum = QueuePlan.from_document(dict(segments=segments)).checksum
        return dict(plan, segments=segments, queue_crc32=checksum)

    def _move_control_failed(self, message):
        self.move_control.update(phase='stopping', message=message)
        self.error = message
        if self.detour is not None:
            self._cancel_detour(message)
        self._queue_stop()

    # 差速占用唯一串口 owner 的普通命令时隙，STOP 使用原来的独立取消代次。
    def _move_correction_cycle(self, master, *, consume_feedback=True):
        if not self.move_correction:
            return
        if self.feedback is not None and consume_feedback:
            self._consume_feedback()
        with self.lock:
            status = self.latest.status if self.latest is not None else None
            if (self.stop_requested or self.route is None or self.lease_task is None
                    or status is None or status.state not in LEASE_STATES):
                self.move_controller = self.move_controller_key = None
                if not self.stop_requested and self.move_control['phase'] == 'active':
                    self.move_control.update(phase='stopped', message='直行段已结束')
                return
            estimate = self.ekf.ekf_snapshot()
            if not self._fresh() or self.ekf_alignment is None or estimate is None or not estimate['fresh']:
                self._move_control_failed('直行纠偏的 EKF 或轮式反馈已过期')
                return
            segment = self.route['segments'][status.index]
            if status.state != 4 or not segment.get('guided'):
                self.move_controller = self.move_controller_key = None
                self.move_control.update(phase='waiting', message='等待直行段')
                return
            now = self.clock()
            key = status.boot, status.epoch, status.task, status.index
            if key != self.move_controller_key:
                self.move_controller = MoveController(LineReference.from_plan(self.route, status.index))
                self.move_controller_key, self.move_sent_at = key, None
            if self.move_sent_at is not None and now - self.move_sent_at < .1:
                return
            pose = compose(self.ekf_alignment, estimate['pose'])
            control = self.move_controller.command(pose, estimate['angular_z_rad_s'])
            interval = None if self.move_sent_at is None else now-self.move_sent_at
            self.move_sent_at = now
            revision = self.feedback.stop_revision if self.feedback is not None else None
            arguments = status.task, status.index, control['differential_millirpm'], status.measurement_tick_ms
        trace = dict(event='v13_steer', task=status.task, index=status.index,
                     basis_tick_ms=status.measurement_tick_ms,
                     bias_millirpm=control['differential_millirpm'], submitted_monotonic_s=now,
                     submission_gap_ms=None if interval is None else interval*1000,
                     result='failed')
        exchange = None
        try:
            reply = (master.steer(*arguments, revision=revision) if self.feedback is not None
                     else master.steer(*arguments))
            exchange = reply
            trace['result'] = 'acknowledged'
            self.observe(reply)
        except RequestCancelled:
            trace['result'] = 'cancelled'
            return
        except (Rejected, ValueError) as exc:
            trace.update(result='rejected', error=str(exc))
            if isinstance(exc, Rejected):
                exchange = exc.exchange
                self.observe(exc.exchange)
            elif self.feedback is not None:
                self._consume_feedback()
            with self.lock:
                current = self.latest.status
                if (current.boot, current.epoch, current.task, current.index) == key and current.state == 4:
                    self._move_control_failed('MCU 拒绝本段直行修正')
                else:
                    self.move_controller = self.move_controller_key = None
                    self.move_control.update(phase='waiting', message='直行段已切换')
            return
        except LinkError as exc:
            exchange = exc.exchange
            trace['error'] = str(exc)
            raise
        finally:
            if self.trace_move_control:
                if exchange is not None:
                    trace.update(sent_monotonic_s=exchange.sent_at,
                                 received_monotonic_s=exchange.received_at,
                                 ack_result=exchange.status.ack_result, mcu_error=exchange.status.first_error,
                                 publication_tick_ms=exchange.status.publication_tick_ms, flags=exchange.status.flags)
                trace.update(finished_monotonic_s=self.clock(),
                             duration_ms=(self.clock()-now)*1000)
                print(json.dumps(trace), flush=True)
        with self.lock:
            if not self.stop_requested and self.move_controller_key == key:
                self.move_control.update(control, phase='active', message='沿规划直线纠偏',
                                         segment_index=status.index)

    def _ekf_turn_active(self):
        return self.ekf_turn is not None and self.ekf_turn['phase'] in (
            'uploading', 'starting', 'turning', 'stopping')

    def _dock_active(self):
        return self.dock['phase'] in ('approaching', 'capturing', 'uploading', 'starting',
                                      'searching', 'turning', 'backing', 'moving', 'stopping')

    def _dock_anchor(self):
        status = self._require_stationary()
        capture = self.dock_capture
        if (status.boot, status.epoch) != capture['session'] or self.stop_revision != capture['revision']:
            raise ValueError('拍照后底盘会话变化或动作已取消')
        if not same_pose(pose_of(status), capture['pose']):
            raise ValueError('拍照后起点变化超过2厘米或2度')
        if status.first_error not in (0, MCU_CANCELLED):
            raise ValueError('底盘故障，取消回桩')

    def configure_dock(self, body):
        with self.lock:
            if self.work or self.stop_requested or self._dock_active() or self._ekf_turn_active() or self.detour is not None:
                raise ValueError('当前操作正在处理')
            self._require_stationary()
            self.dock_settings.save(body)

    def _dock_ready(self):
        if self.mode != 'drive':
            raise ValueError('当前模式不允许回桩')
        if self.work or self.stop_requested or self.detour is not None or self._ekf_turn_active() or self._dock_active():
            raise ValueError('当前操作正在处理')
        self._require_stationary()
        if self.camera is None:
            raise ValueError('后视相机未启用')

    def _begin_dock(self, single=None):
        self.dock_camera_gap = None
        self.dock_single_plan = single
        self.dock_plan = self.dock_capture = self.dock_solution = None
        self.dock_deadline = None
        self.dock_search_index = 0
        self.dock_search_travel = 0.
        self.dock_search_yaw = self.latest.status.yaw
        self.dock_motion = 'step' if single is not None else 'approach'
        self.dock.update(frame_seq=None, photo_id=None, plan=None, search_angle_deg=0.,
                         reverse_budget_s=None)

    def request_dock(self):
        with self.lock:
            self._dock_ready()
            pose = self._map_pose()
            if pose is None:
                raise ValueError('回桩驶近需要先手动建立地图位姿')
            waiting = dock_sites(self.dock_settings.value)['waiting']
            nearby = math.hypot(pose['x']-waiting['x'], pose['y']-waiting['y']) <= .10
        if not nearby:
            self.preview(waiting)
        with self.lock:
            self._dock_ready()
            self._begin_dock()
            if nearby:
                self.plan = self.route = None
                self.dock.update(phase='stopping', message='已在等待点，正在确认停稳')
                self.dock_stop_outcome = 'continue'
                self._queue_stop()
            else:
                self.request_start(self.plan['id'])
                self.dock.update(phase='approaching', message='正在沿保存地图驶向桩前等待点')

    def request_dock_step(self, kind, value):
        if not self.dock_single_step_test:
            raise ValueError('未启用现场单步验收')
        if kind == 'move' and not -.05 <= value <= -.02:
            raise ValueError('验收倒车距离须为2至5厘米')
        plan = dock_segment(kind, value)
        with self.lock:
            self._dock_ready()
            self._begin_dock(plan)
            self.plan = self.route = None
            self.dock.update(phase='stopping', message='正在确认停稳，随后拍照单步验收')
            self.dock_stop_outcome = 'continue'
            self._queue_stop()

    def _start_dock_photo(self):
        status = self._require_stationary()
        if self.dock_motion == 'approach':
            self.dock_search_travel = 0.
            self.dock_search_yaw = status.yaw
        self.dock_capture = dict(id=self.camera.request_photo(), session=(status.boot, status.epoch),
                                 pose=pose_of(status), revision=self.stop_revision,
                                 deadline=self.clock() + DOCK_PHOTO_TIMEOUT_S)
        self.dock.update(phase='capturing', message='已停稳，正在拍摄新的标签照片')

    def request_camera_reverse(self):
        if not self.dock_single_step_test:
            raise ValueError('未启用现场单步验收')
        with self.lock:
            self._dock_ready()
            self._begin_dock()
            self.dock_camera_gap = .10
            self.plan = self.route = None
            self.dock.update(phase='stopping', message='正在确认停稳，随后拍摄ID1并估算倒退至镜头10厘米')
            self.dock_stop_outcome = 'continue'
            self._queue_stop()

    def _queue_dock_motion(self, role, plan):
        self.dock_motion, self.dock_plan = role, plan
        self.pending = plan
        self.work, self.error = 'uploading', None
        self.dock.update(phase='uploading', message='正在上传' + {'search':'搜索转向', 'align':'初始转向',
                          'reverse':'连续倒车', 'step':'单步验收'}[role])
        self.stop_ack = self.stop_verified = self.stop_evidence = None

    def _dock_after_stop(self):
        if self.dock_motion == 'align':
            status = self._require_stationary()
            self.dock_capture.update(pose=pose_of(status), revision=self.stop_revision)
            self._queue_dock_motion('reverse', dock_segment('move', -self.dock_solution['reverse_m']))
        else:
            self._start_dock_photo()

    def _end_dock(self, outcome, message):
        capturing = self.dock['phase'] == 'capturing'
        if capturing and self.dock_capture is not None:
            self.camera.cancel_photo(self.dock_capture['id'])
        self.dock_deadline = None
        self.detour = None
        self.dock_stop_outcome = outcome
        if outcome in ('failed', 'cancelled'):
            self.dock['photo_id'] = None
            self.pending = self.lease_task = None
        if self.stop_requested and self.stop_verified:
            self.dock.update(phase=outcome, message=message)
            return
        self.dock.update(phase='stopping' if self.connected else 'failed', message=message)
        if self.connected and not self.stop_requested:
            self._queue_stop()

    def _dock_cycle(self):
        with self.lock:
            if not self._dock_active():
                return
            status = self.latest.status if self.latest else None
            if self.dock['phase'] == 'stopping':
                if (not self._fresh() or status.flags & RX_FAULT or status.first_drive_error
                        or status.first_error not in (0, MCU_CANCELLED)):
                    self.dock_stop_outcome = 'failed'
                    self.dock['message'] = '停车期间底盘反馈失效或故障'
                return
            try:
                if not self._fresh():
                    raise ValueError('底盘反馈已过期')
                if status.flags & RX_FAULT or status.first_drive_error or status.first_error not in (0, MCU_CANCELLED):
                    raise ValueError('底盘故障，取消回桩')
                if self.dock_solution is None:
                    self.dock_search_travel += angle(status.yaw - self.dock_search_yaw)
                self.dock_search_yaw = status.yaw
                self.dock['search_angle_deg'] = math.degrees(self.dock_search_travel)
                if self.dock_deadline is not None and self.clock() >= self.dock_deadline:
                    raise ValueError('连续倒车总预算到期')
                if self.work or self.stop_requested:
                    return
                phase = self.dock['phase']
                if phase in ('approaching', 'searching', 'turning', 'backing', 'moving'):
                    if phase == 'approaching' and self.detour is not None:
                        return
                    if status.state in (7, 8) and status.flags & ARRIVAL_REACHED:
                        outcome = ('complete' if self.dock_motion == 'reverse' else
                                   'step_complete' if self.dock_motion == 'step' else 'continue')
                        self._end_dock(outcome, '倒车计划执行完成' if outcome == 'complete' else '动作完成，正在确认停稳')
                    elif status.state not in LEASE_STATES or not status.flags & EXECUTING:
                        raise ValueError('底盘动作意外结束')
                    return
                if phase != 'capturing':
                    return
                self._dock_anchor()
                observation = self.camera.photo_result(self.dock_capture['id'])
                if observation is None:
                    if self.clock() >= self.dock_capture['deadline']:
                        raise ValueError('拍摄超过3秒或没有新的图像')
                    return
                if observation['photo_id'] != self.dock_capture['id']:
                    raise ValueError('照片编号不匹配')
                if not observation['ready'] or observation.get('tag_id') != 1:
                    if not observation.get('image_valid') or observation.get('tag_id') == 1:
                        raise ValueError(observation.get('reason') or '照片无效')
                    if self.dock_single_plan is not None or self.dock_camera_gap is not None:
                        raise ValueError('单步验收需要有效ID1')
                    if self.dock_search_index >= 12:
                        raise ValueError('一圈搜索未发现ID1，已停止；角度以实测累计值为准')
                    self.dock_search_index += 1
                    turn = self.dock_search_index * math.pi / 6 - self.dock_search_travel
                    self._queue_dock_motion('search', dock_segment('normal_turn', turn))
                    return
                self.dock.update(photo_id=self.dock_capture['id'], frame_seq=observation['frame_seq'])
                if self.dock_single_plan is not None:
                    self._queue_dock_motion('step', self.dock_single_plan)
                    return
                if self.dock_camera_gap is not None:
                    self.dock_solution = camera_reverse_plan(observation, self.dock_camera_gap)
                    self.dock['plan'] = dict(self.dock_solution)
                    self.dock['reverse_budget_s'] = self.dock_solution['budget_s']
                    self._queue_dock_motion('reverse', dock_segment('move', -self.dock_solution['reverse_m']))
                    return
                self.dock_solution = reverse_plan(observation)
                self.dock['plan'] = dict(self.dock_solution)
                pose = self._map_pose()
                if pose is not None:
                    self.dock['plan']['target_map'] = compose(pose, dict(self.dock_solution['target_body'], yaw=0.))
                self.dock['reverse_budget_s'] = self.dock_solution['budget_s']
                turn = self.dock_solution['turn_rad']
                if abs(turn) > TURN_TOLERANCE_RAD:
                    self._queue_dock_motion('align', dock_segment('normal_turn', turn))
                else:
                    self._queue_dock_motion('reverse', dock_segment('move', -self.dock_solution['reverse_m']))
            except (ValueError, RuntimeError) as exc:
                self._end_dock('failed', str(exc))


    def _turn_feedback(self):
        if self.mode != 'drive' or self.ekf_turn is None:
            raise ValueError('未启用 EKF 原地转向试验')
        if not self._fresh() or self._map_pose() is None:
            raise ValueError('EKF 转向需要有效轮式反馈和地图起点')
        status = self.latest.status
        if status.flags & RX_FAULT or status.first_drive_error or status.first_error not in (0, MCU_CANCELLED):
            raise ValueError('底盘故障，取消 EKF 转向')
        if self.scanner is None or self._scan_points() is None:
            raise ValueError('雷达配对已失效，取消 EKF 转向')
        estimate = self.ekf.ekf_snapshot() if self.ekf is not None else None
        if estimate is None or not estimate['fresh']:
            raise ValueError('EKF 航向已过期，取消转向')
        return estimate

    def request_ekf_turn(self, direction):
        if type(direction) is not int or direction not in (-1, 1):
            raise ValueError('转向方向只能为 1 或 -1')
        with self._stationary_work('turn_preparing') as revision:
            with self.lock:
                self._turn_feedback()
                pose, anchor, cells = self._map_pose(), self.alignment, self.obstacles.cells
            # 同一点的规划仍检查完整车体圆盘，和 TURN 的扫掠圆盘一致。
            point = dict(x=pose['x'], y=pose['y'])
            self.grid.plan(pose, point, obstacle_cells=cells)
            segments = [dict(kind='turn', angle_rad=direction * math.radians(102.))]
            plan = dict(id=uuid.uuid4().hex, map_id=self.grid.map_id, start=pose, goal=point,
                        segments=segments, queue_crc32=QueuePlan.from_document(dict(segments=segments)).checksum,
                        path=[point], no_motion=False, distance_m=0., nominal_duration_s=30.)
            with self.lock:
                self._turn_feedback()
                if (revision != self.stop_revision or anchor is not self.alignment
                        or not same_pose(self._map_pose(), pose)):
                    raise ValueError('转向准备期间起点已变化或已取消')
                self.ekf_turn.update(phase='uploading', message='准备单次转向；MCU 上限 102°，EKF 接近 90° 时停车',
                                     direction=direction, turned_deg=0.)
                self.ekf_turn_plan = plan
                if self.goal is not None:
                    self.goal.update(target=None, phase='cancelled', map_arrived=None, distance_m=None,
                                     reason='已切换为单次 EKF 转向试验')
                    self.goal_stop_time = None
                    self.goal_task = None
                self.ekf_turn_last_yaw = self.ekf_turn_outcome = None
                self.plan = None
                self.pending = self.route = plan
                self.work, self.error = 'uploading', None
                self.stop_ack = self.stop_verified = self.stop_evidence = None

    def _end_ekf_turn(self, outcome, message):
        self.ekf_turn_outcome = outcome
        self.ekf_turn.update(phase='stopping' if self.connected else 'failed', message=message)
        self.detour = None
        if self.connected and not self.stop_requested:
            self._queue_stop()

    def _ekf_turn_cycle(self):
        with self.lock:
            if not self._ekf_turn_active() or self.ekf_turn['phase'] == 'stopping':
                return
            if self._scan_points() is not None:
                self._check_ekf_turn_locked()
                return
        if self.feedback is not None:
            self._consume_feedback()
        self.update_scan()
        with self.lock:
            if not self._ekf_turn_active() or self.ekf_turn['phase'] == 'stopping':
                return
            self._check_ekf_turn_locked()

    def _check_ekf_turn_locked(self):
        try:
            estimate = self._turn_feedback()
            status = self.latest.status
            if self.ekf_turn['phase'] == 'turning' and (status.state not in LEASE_STATES
                    or not status.flags & EXECUTING):
                raise ValueError('MCU 转向上限已结束或底盘已停止，本次未由 EKF 完成')
            if self.grid.route_blocked(self._map_pose(), self.ekf_turn_plan, 0, 0., self.obstacles.cells):
                raise ValueError('转向扫掠内出现障碍，取消试验')
            if self.ekf_turn_last_yaw is None:
                return
            yaw = estimate['yaw_rad']
            self.ekf_turn['turned_deg'] += math.degrees(angle(yaw - self.ekf_turn_last_yaw))
            self.ekf_turn_last_yaw = yaw
            if self.ekf_turn['direction'] * self.ekf_turn['turned_deg'] >= 90. - math.degrees(TURN_TOLERANCE_RAD):
                self._end_ekf_turn('complete', 'EKF 已进入 90° 转向容差，正在停车')
        except ValueError as exc:
            self._record_scan_failure('v12_ekf_turn_failed', self.ekf_turn['phase'], str(exc))
            self._end_ekf_turn('failed', str(exc))

    def _validate_upload(self, pose, plan, cells, stage):
        try:
            if plan is self.ekf_turn_plan:
                self._turn_feedback()
                self.grid.plan(pose, dict(x=pose['x'], y=pose['y']), obstacle_cells=cells)
            elif cells:
                self.grid.validate_plan(pose, plan, obstacle_cells=cells)
            else:
                self.grid.validate_plan(pose, plan)
            return True
        except CollisionError as exc:
            with self.lock:
                if self.detour is None:
                    raise
                self.error = str(exc)
                self._record_scan_failure('v12_navigation_rejected', stage, self.error)
                self.pending = self.work = None
                self.detour['attempt'] = None
                self.detour['retry_at'] = self.clock() + REPLAN_INTERVAL_S
                self.avoidance_phase = 'waiting'
                self.avoidance_message = '续行路线复验未通过，保持停车等待重试'
            return False

    # 开始请求消费预览并排队，真正的串口上传由唯一 owner 完成。
    def request_start(self, plan_id):
        with self.lock:
            self._require_stationary()
            if self.work or self.stop_requested or self.detour is not None or self._ekf_turn_active() or self._dock_active():
                raise ValueError('当前操作正在处理')
            if self.plan is None or self.plan['id'] != plan_id or not self.plan['segments']:
                raise ValueError('请预览一条可执行的新路径')
            self.avoidance_phase, self.avoidance_message, self.replans = 'watching', None, 0
            self.pending = self.route = self.plan
            self.plan = None
            if self.goal is not None:
                self.goal.update(target=dict(self.route['goal']), phase='executing', map_arrived=None,
                                 distance_m=None, reason='正在执行 MCU 动作队列')
                self.goal_stop_time = None
                self.goal_task = None
            self.work, self.error = 'uploading', None
            self.stop_ack = self.stop_verified = None
            self.stop_evidence = None

    def request_stop(self):
        with self.lock:
            if self.mode != 'drive':
                raise ValueError('静止验收模式使用查询和上传')
            if not self.connected:
                raise ValueError('串口状态未知，请在现场停车')
            if self.goal is not None:
                self.goal.update(target=None, phase='cancelled', map_arrived=None, distance_m=None,
                                 reason='已人工停车，自动续行已取消')
                self.goal_stop_time = None
                self.goal_task = None
            if self._dock_active():
                self._end_dock('cancelled', '已人工取消视觉对准')
                return
            if self._ekf_turn_active():
                self._end_ekf_turn('cancelled', '已人工取消 EKF 转向')
                return
            self._cancel_detour('已人工取消')
            self._queue_stop()

    def _queue_stop(self):
        self.plan = self.pending = None
        self.lease_task = None
        self.stop_requested = True
        self.stop_revision += 1
        self.stop_ack = self.stop_verified = None
        self.stop_evidence = None
        if self.feedback is not None:
            self.feedback.request_stop()

    def _observe_upload(self, exchange):
        self.observe(exchange)
        self._amcl_cycle()
        with self.lock:
            if self.stop_requested:
                raise ValueError('上传已取消')

    # 截止时已有有效配对仍可使用；query 在此只等待缓存推进，不发送串口。
    def _wait_start_scan(self, master, deadline, stage):
        while True:
            with self.lock:
                if self.stop_requested:
                    return False
                now = self.clock()
                if self._scan_points() is not None:
                    return True
                if now >= deadline:
                    message = '启动前等待有效的雷达与里程计配对超时（{:g} s）'.format(START_SCAN_WAIT_S)
                    self._record_scan_failure('v12_scan_wait_expired', stage, message)
                    if self.detour is not None:
                        self.pending = self.work = None
                        self.detour['attempt'] = None
                        self.detour['retry_at'] = now + REPLAN_INTERVAL_S
                        self.avoidance_phase = 'waiting'
                        self.avoidance_message = '续行等待雷达与里程计配对超时，保持停车'
                        return False
                    raise ValueError(message)
            # Leave the existing wait budget intact; the serial worker continues independently.
            query_cutoff = deadline - master.reply_timeout
            if now < query_cutoff:
                reply = master.query(start_before=query_cutoff)
                if reply is not None:
                    self.observe(reply)
                    continue
            remaining = deadline - self.clock()
            if remaining > 0:
                master.sleep(min(remaining, OBSTACLE_WORK_INTERVAL_S))

    def _upload_snapshot(self, master, deadline, stage, reference):
        while self.scanner is None or self._wait_start_scan(master, deadline, stage):
            with self.lock:
                if self.stop_requested:
                    return None
                if self.scanner is not None and self._scan_points() is None:
                    continue
                self._require_stationary()
                pose = self._map_pose()
                if pose is None and stage == 'before_upload':
                    raise ValueError('地图定位已失效，请重新定位')
                if not same_pose(pose, reference):
                    raise ValueError('起点已变化，请重新预览' if stage == 'before_upload'
                                     else '上传期间起点已变化，请重新预览')
                return pose, self.obstacles.cells if self.scanner is not None else frozenset()
        return None

    # 上传前和 START 前共用扫描等待期限，并重新核对停稳、起点和障碍。
    def _upload(self, master, plan):
        scan_deadline = self.clock() + START_SCAN_WAIT_S
        snapshot = self._upload_snapshot(master, scan_deadline, 'before_upload', plan['start'])
        if snapshot is None:
            return
        pose, cells = snapshot
        if not self._validate_upload(pose, plan, cells, 'before_upload'):
            return
        with self.lock:
            if self.stop_requested:
                return
            revision = self.feedback.stop_revision if self.feedback is not None else None
        reply = (master.upload(plan, on_ack=self._observe_upload, revision=revision) if self.feedback is not None
                 else master.upload(plan, on_ack=self._observe_upload))[-1]
        with self.lock:
            if self.mode == 'ready' or self.stop_requested:
                return
            revalidate = self.detour is not None
        while True:
            self._amcl_cycle()
            snapshot = self._upload_snapshot(master, scan_deadline, 'before_start', pose)
            if snapshot is None:
                return
            current_pose, current_cells = snapshot
            if revalidate or current_pose != pose or current_cells != cells:
                if not self._validate_upload(current_pose, plan, current_cells, 'before_start'):
                    return
            with self.lock:
                if self.stop_requested:
                    return
                if self.scanner is not None and self._scan_points() is None:
                    # COMMIT 已完成，只复验同一队列，无需再上传。
                    revalidate = True
                    continue
                self._require_stationary()
                if not same_pose(self._map_pose(), current_pose):
                    raise ValueError('上传期间起点已变化，请重新预览')
                if self.scanner is not None and self.obstacles.cells != current_cells:
                    raise ValueError('上传期间障碍已变化，请重新预览')
                if plan is self.ekf_turn_plan:
                    self.ekf_turn_last_yaw = self._turn_feedback()['yaw_rad']
                    self.ekf_turn.update(phase='starting', message='正在启动 EKF 监督的单段转向')
                self.work = 'starting'
                revision = self.feedback.stop_revision if self.feedback is not None else None
                break
        # 子进程在实际发送前复核这一代次，STOP 无需等待导航锁或 ACK。
        started = (master.start(reply.status.task, revision=revision) if self.feedback is not None
                   else master.start(reply.status.task))
        self.observe(started)
        status = started.status
        with self.lock:
            if plan is self.ekf_turn_plan and not self.stop_requested:
                self.ekf_turn.update(phase='turning', message='EKF 正在监督转角；试验结束后不直行')
            if not self.stop_requested and status.state in LEASE_STATES and status.lease_remaining_ms:
                self.lease_task = status.boot, status.epoch, status.task
                if self.goal is not None and self.goal['target'] is not None:
                    self.goal.update(phase='executing', map_arrived=None, reason='正在执行 MCU 动作队列')
                    self.goal_stop_time = None
                    self.goal_task = (status.boot, status.epoch, status.task)
                if self.detour is not None:
                    rejoining = self.detour.get('rejoining', False)
                    self.detour = None
                    if not rejoining:
                        self.replans += 1
                    self.stop_ack = self.stop_verified = self.stop_evidence = None
                    self.avoidance_phase = 'watching'
                    self.avoidance_message = ('沿原路线继续前往目标' if rejoining
                                              else '已换路线，继续前往原目标')
            elif self.detour is not None:
                self._cancel_detour('底盘未进入续行状态，请人工处理')

    def _upload_dock(self, master, plan):
        with self.lock:
            if self.stop_requested:
                return
            self._dock_anchor()
            revision = self.feedback.stop_revision if self.feedback is not None else None
        reply = (master.upload(plan, on_ack=self._observe_upload, revision=revision) if self.feedback is not None
                 else master.upload(plan, on_ack=self._observe_upload))[-1]
        with self.lock:
            if self.stop_requested:
                return
            self._dock_anchor()
            self.work = 'starting'
            self.dock.update(phase='starting', message='正在启动对接单步')
            revision = self.feedback.stop_revision if self.feedback is not None else None
        started = (master.start(reply.status.task, revision=revision) if self.feedback is not None
                   else master.start(reply.status.task))
        self.observe(started)
        with self.lock:
            if self.stop_requested:
                return
            status = started.status
            if status.state not in LEASE_STATES or not status.lease_remaining_ms:
                raise ValueError('底盘未进入对接执行状态')
            self.lease_task = status.boot, status.epoch, status.task
            self.dock_deadline = (started.sent_at + self.dock_solution['budget_s']
                                  if self.dock_motion == 'reverse' else None)
            phase = {'step':'moving', 'search':'searching', 'align':'turning', 'reverse':'backing'}[self.dock_motion]
            self.dock.update(phase=phase, message={'step':'单步验收中', 'search':'搜索ID1，按实测累计转角安排方位',
                'align':'执行一次初始转向', 'reverse':'连续倒车中，不再拍照或调整路线'}[self.dock_motion])

    def _lease_seconds(self, exchange):
        # The MCU computes its remaining time after this send, so this is a lower bound.
        return max(0., exchange.sent_at + exchange.status.lease_remaining_ms / 1000. - self.clock())

    # 仅为当前会话、当前任务且反馈新鲜的有效租约续期。
    def _renew_if_due(self, master, reply):
        if self._ekf_turn_active():
            return
        with self.lock:
            if self._dock_active():
                if self.dock_motion not in ('approach', 'reverse'):
                    return
                if self.dock_motion == 'reverse':
                    if self.dock['phase'] != 'backing':
                        return
                    if self.clock() >= self.dock_deadline:
                        self._end_dock('failed', '连续倒车总预算到期')
                        return
        if self.feedback is not None:
            self._consume_feedback()
        with self.lock:
            if self.lease_task is None:
                return
            reply = self.latest
            status = reply.status
            if (self.lease_task != (status.boot, status.epoch, status.task)
                    or status.state not in LEASE_STATES or not status.lease_remaining_ms):
                self.lease_task = None
                return
            if self.stop_requested or not self._fresh() or not 0 < self._lease_seconds(reply) <= RENEW_BEFORE_S:
                return
            revision = self.feedback.stop_revision if self.feedback is not None else None
        try:
            renewed = (master.renew(status.task, revision=revision) if self.feedback is not None
                       else master.renew(status.task))
            self.observe(renewed)
        except RequestCancelled:
            with self.lock:
                self.lease_task = None
        except ValueError:
            # 子进程可能在 RPC 排队期间已查询到任务结束；这不是串口失效。
            if self.feedback is not None:
                self._consume_feedback()
            with self.lock:
                self.lease_task = None
        except Rejected as exc:
            # The MCU may complete or stop the task while RENEW is in flight.
            self.observe(exc.exchange)
            with self.lock:
                self.lease_task = None
                self.error = '任务续约未获底盘接受'

    # STOP 应答与后续新鲜零速证据分别记录；应答不等于实测停稳。
    def _stop(self, master):
        result = master.stop(on_reply=self.observe)
        error = result.get('error', {})
        with self.lock:
            self.stop_evidence = result
            self.stop_ack = True
            self.stop_verified = result['stop_verified']
            if self.move_correction:
                self.move_control['phase'] = 'stopped' if self.stop_verified else 'stopping'
            if result['stop_verified']:
                self.error = None
            elif error.get('code') == 'stop_proof_deadline':
                self.error = '停稳确认到期，仍在更新底盘状态'
            else:
                self.error = error.get('message', '停车未确认')

            if self.dock['phase'] == 'stopping':
                outcome = self.dock_stop_outcome if self.stop_verified else 'failed'
                if outcome == 'continue':
                    try:
                        self._dock_after_stop()
                    except Exception as exc:
                        self.dock.update(phase='failed', message='无法开始拍照：' + str(exc), photo_id=None)
                else:
                    message = ('倒车计划执行完成，已停稳' if outcome == 'complete' else
                               self.dock['message'] + ('；实测停稳已确认' if self.stop_verified else '；停稳尚未确认'))
                    self.dock.update(phase=outcome, message=message)

            if self.ekf_turn is not None and self.ekf_turn['phase'] == 'stopping':
                estimate = self.ekf.ekf_snapshot() if self.ekf is not None else None
                if estimate is not None and estimate['fresh'] and self.ekf_turn_last_yaw is not None:
                    self.ekf_turn['turned_deg'] += math.degrees(angle(estimate['yaw_rad'] - self.ekf_turn_last_yaw))
                    self.ekf_turn_last_yaw = estimate['yaw_rad']
                outcome = self.ekf_turn_outcome if self.stop_verified else 'failed'
                message = self.ekf_turn['message'] + ('；实测停稳已确认' if self.stop_verified else '；停稳尚未确认')
                if outcome == 'complete':
                    if estimate is None or not estimate['fresh']:
                        outcome, message = 'failed', message + '；最终 EKF 角度过期，不能确认到角'
                    elif abs(self.ekf_turn['turned_deg'] - self.ekf_turn['direction'] * 90.) > math.degrees(TURN_TOLERANCE_RAD):
                        outcome, message = 'failed', message + '；停稳角度超出 90°±3°'
                self.ekf_turn.update(phase=outcome, message=message)

            if self.detour is not None:
                if self.stop_verified:
                    self.avoidance_phase = 'waiting'
                    self.avoidance_message = ('已停稳，等待配对恢复后复验原路线' if 'remaining' in self.detour
                                              else '已停稳，等待重新规划')
                else:
                    self._cancel_detour(self.error)

    # 扫描持续缺失或剩余路线受阻时先停车，不在行驶中直接换路线。
    def _check_route(self, reply):
        status = reply.status
        identity = status.boot, status.epoch, status.task
        # In the handoff state the reported segment has already finished.
        index = status.index + (status.state == 6)
        progress = status.progress if status.state in (4, 5) else 0.
        with self.lock:
            if (self.stop_requested or self.lease_task != identity or status.state not in LEASE_STATES
                    or status.first_error or status.first_drive_error):
                return
            pose, points = self._map_pose(), self._scan_points()
            route, cells = self.route, self.obstacles.cells
            if points is None:
                if (self.last_usable_scan is None or
                        self.clock() - self.last_usable_scan >= self.obstacle_scan_timeout_s):
                    if route is not None:
                        self.detour = dict(goal=route['goal'], attempt=None, retry_at=0.,
                                           remaining=(route, index, progress))
                    self.avoidance_phase, self.avoidance_message = 'stopping', '雷达持续无有效观测，停车等待恢复'
                    self._queue_stop()
                return
        blocked = self.grid.route_blocked(pose, route, index, progress, cells)
        with self.lock:
            if blocked and not self.stop_requested and self.route is route and self.lease_task == identity:
                # Memory survives leaving the fan, but measured free rays can clear it.
                self.detour = dict(goal=route['goal'], attempt=None, retry_at=0.)
                self.avoidance_phase, self.avoidance_message = 'stopping', '前方路线被挡，正在停车'
                self._queue_stop()

    # 缺测停车先复验原路线。仅剩余扫掠被障碍占用时搜索绕行。
    def _avoidance_cycle(self, master, reply):
        with self.lock:
            if self._ekf_turn_active() or (self.route is self.ekf_turn_plan and self.ekf_turn_plan is not None):
                return
            detour = self.detour
        if detour is None:
            if self.scanner is not None:
                self._check_route(reply)
            return
        with self.lock:
            if self.detour is not detour:
                return
            if not self.stop_verified or self.stop_requested or not self._stationary():
                return
            status = self.latest.status
            if status.first_error not in (0, MCU_CANCELLED):
                self._cancel_detour('底盘有故障，取消自动续行')
                return
            if status.flags & ARRIVAL_REACHED and not detour.get('map_replan'):
                self.detour = None
                self.avoidance_phase, self.avoidance_message = 'watching', '原任务已到点'
                return
            points = self._scan_points()
            if (self.scanner is not None and points is None) or self.clock() < detour['retry_at']:
                return
            cells = self.obstacles.cells
            if cells == detour['attempt'] and not detour.get('map_replan'):
                return
            detour['attempt'], detour['retry_at'] = cells, self.clock() + REPLAN_INTERVAL_S
            pose = self._map_pose()
            remaining = detour.get('remaining')

        rejoining = remaining is not None
        try:
            plan = self.grid.resume_route(pose, *remaining, obstacle_cells=cells) if rejoining else None
            if plan is None:
                rejoining = False
                with self.lock:
                    if self.detour is not detour:
                        return
                    self.avoidance_phase, self.avoidance_message = 'replanning', '正在重新规划到原目标'
                plan = self.grid.plan(pose, detour['goal'], obstacle_cells=cells)
        except PlanningError:
            with self.lock:
                if self.detour is detour:
                    self.avoidance_phase = 'waiting'
                    self.avoidance_message = ('无法安全接回原路线，保持停车' if rejoining
                                              else '暂无绕行路线，保持停车')
            return

        plan = self._guided_plan(plan)

        # 等新的缓存反馈后复核起点。
        fresh = master.query()
        if fresh is not None:
            self.observe(fresh)
        with self.lock:
            if self.detour is not detour:
                return
            if fresh is None or not self._stationary() or not same_pose(self._map_pose(), pose):
                detour['attempt'] = None
                self.avoidance_phase, self.avoidance_message = 'waiting', '等待新鲜停稳位姿'
                return
            if plan['no_motion']:
                self.detour = None
                self.avoidance_phase, self.avoidance_message = 'watching', '当前位置已在目标容差内'
                return
            self.pending = self.route = plan
            self.work, self.error = 'uploading', None
            detour['rejoining'] = rejoining
            self.avoidance_phase = 'resuming'
            self.avoidance_message = ('已复验原路线剩余部分，正在下发' if rejoining
                                      else '已找到绕行路线，正在下发')

    # 导航线程只读缓存并提交命令；串口进程的查询不依赖本循环进度。
    def run(self, device, closed, trace_feedback_timing=False):
        master = FeedbackWorker(device, trace_timing=trace_feedback_timing)
        self.feedback = master
        self.feedback_cursor = self.feedback_missed = 0
        self.feedback_error = None
        self.trace_move_control = trace_feedback_timing
        consumer_closed = threading.Event()
        consumer = None
        try:
            master.launch()
            self.observe(master.discover())
            if isinstance(self.ekf, EkfWorker):
                self.ekf.launch(master.cache)
            consumer = threading.Thread(target=self._run_feedback_consumer,
                                        args=(consumer_closed,), name='v12-cache-consumer')
            consumer.start()
            while not closed.is_set():
                if self.feedback_error is not None:
                    raise self.feedback_error
                self._ekf_turn_cycle()
                self._amcl_cycle()
                with self.lock:
                    stop = self.stop_requested
                    plan, self.pending = self.pending, None
                    if stop and self.work in (None, 'uploading', 'starting'):
                        self.work = 'stopping'
                try:
                    if stop:
                        self._stop(master)
                    elif plan is not None:
                        if plan is self.dock_plan:
                            self._upload_dock(master, plan)
                        else:
                            self._upload(master, plan)
                    else:
                        reply = master.query()
                        if reply is not None:
                            self.observe(reply)
                            with self.lock:
                                reply = self.latest
                            self._amcl_cycle()
                            if (self.scanner is not None and self.mode == 'drive'
                                    and (not self._dock_active() or self.dock_motion == 'approach')):
                                self._avoidance_cycle(master, reply)
                            self._renew_if_due(master, reply)
                    if master.failed:
                        raise LinkError(self.error or 'V12 会话已失效')
                except (ValueError, LinkError) as exc:
                    if master.failed or not (stop or plan is not None):
                        raise
                    if isinstance(exc, LinkError) and exc.exchange is not None:
                        self.observe(exc.exchange)
                    with self.lock:
                        self.error = str(exc)
                        if self._dock_active():
                            if stop:
                                self.dock.update(phase='failed', message='停车未确认：' + self.error)
                            else:
                                self._end_dock('failed', self.error)
                        if self._ekf_turn_active():
                            self._end_ekf_turn('failed', self.error)
                        if self.scanner is not None:
                            self._record_scan_failure('v12_navigation_rejected',
                                                      self.work or 'query', self.error)
                        if self.detour is not None and (stop or not self.stop_requested):
                            self._cancel_detour(self.error)
                        if stop:
                            self.stop_ack, self.stop_verified = False, False
                            if self.ekf_turn is not None and self.ekf_turn['phase'] == 'stopping':
                                self.ekf_turn.update(phase='failed', message='停车未确认：' + self.error)
                finally:
                    with self.lock:
                        if stop:
                            self.stop_requested = False
                        if self.work in ('uploading', 'starting', 'stopping') and (stop or plan is not None):
                            self.work = None
        except Exception as exc:
            with self.lock:
                self.error = str(exc)
                task = self.latest.status.task if self.latest is not None else None
            print(json.dumps(dict(event='v12_owner_closed', task=task, error=error_record(exc))),
                  flush=True)
        finally:
            consumer_closed.set()
            if consumer is not None:
                consumer.join()
            if isinstance(self.ekf, EkfWorker):
                self.ekf.close()
            master.close()
            with self.lock:
                self.connected = False
                self.pending = None
                self.lease_task = None
                self.stop_requested = False
                self._invalidate('串口已关闭，请重新连接并定位')

    # 网页读取缓存快照；过期反馈不能证明当前位置或停车状态。
    def snapshot(self):
        tracking = self._tracking()
        feedback = self.feedback.snapshot() if self.feedback is not None else None
        communication = self.feedback.cached_diagnostics(feedback) if feedback is not None else None
        cached = feedback['latest'] if feedback is not None else None
        with self.lock:
            status = self.latest.status if self.latest else None
            pose = self._map_pose()
            fresh = self._fresh()
            status_fresh = (self.connected and self.latest is not None
                            and 0 <= self.clock() - self.latest.sent_at < SOURCE_MAX_AGE_S)
            preparing = (not self.work and not self.stop_requested and self.detour is None
                         and not self._ekf_turn_active() and not self._dock_active() and self._stationary())
            can_ekf_turn = False
            if preparing and self.ekf_turn is not None:
                try:
                    self._turn_feedback()
                    can_ekf_turn = True
                except ValueError:
                    pass
            avoidance = None
            points = None
            if self.scanner is not None:
                points = self._scan_points()
                scan_status = self.scan_status if self._scan_current() else 'unavailable'
                message = self.avoidance_message
                if points is None and self.work == 'uploading':
                    message = '启动前等待有效的雷达与里程计配对'
                elif points is None and self.avoidance_phase == 'watching':
                    message = {'filtered_ranges': '雷达回波被距离配置过滤，等待可用观测',
                               'invalid_ranges': '雷达观测无效，等待有效数据',
                               'no_return': '雷达全无回波，暂不能确认通道情况'}.get(
                                   scan_status, '等待定位和有效雷达数据')
                avoidance = dict(phase=self.avoidance_phase, message=message, replans=self.replans,
                                 scan_status=scan_status, remembered_cells=len(self.obstacles.cells),
                                 diagnostic=self._scan_diagnostics(), last_failure=self.last_scan_failure)
            task = dict(id=str(status.task) if status else None,
                        phase=(self.work if self.work in ('uploading', 'starting', 'stopping')
                               else PHASES[status.state] if status_fresh else 'unknown'),
                        index=status.index if status else 0, count=status.count if status else 0,
                        progress=status.progress if status else 0,
                        lease_remaining_s=self._lease_seconds(self.latest) if status_fresh
                                          and status.lease_remaining_ms else None,
                        arrival=bool(status_fresh and status.flags & ARRIVAL_REACHED),
                        stop_ack=self.stop_ack,
                        stop_verified=(None if not status_fresh or
                                       (self.stop_requested and self.stop_ack is None) else
                                       self.stop_verified if self.stop_ack is not None else
                                       bool(status.flags & STOP_CONFIRMED) if fresh and status else None),
                        stop_evidence=self.stop_evidence,
                        error=self.error or (f'MCU 错误 {status.first_error} / 驱动 {status.first_drive_error}'
                                             if status and (status.first_error or status.first_drive_error)
                                             else None))
            localization = dict(self.localization)
            if self.continuous_amcl:
                usable = self._amcl_observation(tracking)
                correction_distance, correction_yaw = self._amcl_correction(tracking)
                tracking_state = (tracking['status'] if tracking is not None else 'inactive')
                if localization['mode'] == 'amcl' and (not usable or not tracking['fresh']):
                    tracking_state = 'odom_fallback'
                elif localization['mode'] == 'manual':
                    tracking_state = 'manual'
                elif localization['mode'] == 'unlocalized' and tracking_state != 'initializing':
                    tracking_state = 'unlocalized'
                localization.update(continuous=True, tracking_state=tracking_state,
                                    amcl_pose=tracking['map_pose'] if usable else None,
                                    amcl_age_ms=tracking['age_ms'] if usable else None,
                                    sigma_x_m=tracking['sigma_x_m'] if usable else None,
                                    sigma_y_m=tracking['sigma_y_m'] if usable else None,
                                    sigma_yaw_rad=tracking['sigma_yaw_rad'] if usable else None,
                                    correction_distance_m=correction_distance,
                                    correction_yaw_rad=correction_yaw)
            result = dict(map=self.grid.metadata(), localization=localization, pose=pose,
                        local_pose=(compose(inverse(self.origin), pose_of(status))
                                    if pose is not None and self.origin else None),
                        trail=list(self.trail), preview=self.plan, route=self.route,
                        connected=self.connected,
                        source_fresh=fresh, busy=bool(self.work or self.stop_requested or self._ekf_turn_active() or self._dock_active()), mode=self.mode,
                        task=task, avoidance=avoidance, can_prepare=preparing,
                        can_localize=preparing and self.localizer is not None,
                        goal=dict(self.goal, target=dict(self.goal['target']) if self.goal['target'] else None)
                             if self.goal is not None else None,
                        ekf_turn=dict(self.ekf_turn) if self.ekf_turn is not None else None,
                        can_ekf_turn=can_ekf_turn,
                        move_control=dict(self.move_control),
                        can_start=bool(preparing and pose and self.plan and self.plan['segments']),
                        can_stop=self.connected and self.mode == 'drive', error=self.error)
            result['camera'] = self.camera.snapshot() if self.camera is not None else None
            result['dock'] = dict(self.dock, config=dict(self.dock_settings.value),
                                  sites=dock_sites(self.dock_settings.value))
            result['can_dock'] = bool(preparing and pose and self.mode == 'drive' and self.camera is not None)
            result['can_dock_step'] = bool(self.dock_single_step_test and preparing and self.mode == 'drive' and self.camera is not None)
            if communication is not None:
                communication = dict(communication, consumer_missed=self.feedback_missed,
                                     consumer_lag_ms=(None if cached is None or self.latest is None else
                                         max(0., cached.received_at-self.latest.received_at)*1000))
            result['communication'] = communication
        if avoidance is not None:
            avoidance['points'] = [dict(x=x, y=y) for x, y in points or ()]
        if self.ekf is not None:
            result['imu'] = self.ekf.imu_snapshot()
            result['ekf'] = self.ekf.ekf_snapshot()
        return result


def checked_body(body, keys):
    if not isinstance(body, dict) or set(body) != set(keys):
        raise ValueError('请求字段不正确')
    if keys == ('plan_id',):
        if not isinstance(body['plan_id'], str):
            raise ValueError('路径标识不正确')
    elif any(type(body[k]) not in (int, float) or not math.isfinite(body[k]) for k in keys):
        raise ValueError('地图坐标必须是有限数值')
    return body


def handler_for(nav):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def send(self, code, value, content_type='application/json; charset=utf-8'):
            raw = (json.dumps(value, ensure_ascii=False, allow_nan=False).encode('utf-8')
                   if isinstance(value, dict) else value)
            self.send_response(code)
            self.send_header('Content-Type', content_type)
            self.send_header('Content-Length', str(len(raw)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(raw)

        def do_GET(self):
            if self.path == '/api/state':
                self.send(200, nav.snapshot())
            elif urlsplit(self.path).path == '/api/dock/reference.jpg':
                params = parse_qs(urlsplit(self.path).query, keep_blank_values=True)
                values = params.get('photo_id', [])
                if set(params) != {'photo_id'} or len(values) != 1 or not values[0].isascii() or not values[0].isdigit():
                    self.send(404, dict(error='参考照片不存在'))
                    return
                photo_id = int(values[0])
                with nav.lock:
                    frame = (nav.camera.reference_frame(photo_id)
                             if nav.camera is not None and photo_id == nav.dock['photo_id'] else None)
                if frame is None:
                    self.send(404, dict(error='参考照片不存在'))
                else:
                    self.send(200, frame, 'image/jpeg')
            elif self.path == '/api/dock/frame.jpg' and nav.camera is not None:
                frame = nav.camera.frame()
                if frame is None:
                    self.send(503, dict(error='后视画面不可用'))
                else:
                    self.send(200, frame, 'image/jpeg')
            elif (self.path == '/api/feedback-timing' and nav.feedback is not None
                  and nav.feedback.timing is not None):
                self.send(200, nav.feedback.timing.snapshot())
            elif self.path == '/map.pgm':
                self.send(200, nav.grid.pgm_bytes, 'image/x-portable-graymap')
            else:
                self.send(404, dict(error='未知页面'))

        def do_POST(self):
            if (self.headers.get('Host') != '127.0.0.1:8767'
                    or self.headers.get('Origin') is not None
                    or self.headers.get_content_type() != 'application/json'):
                self.send(403, dict(error='请使用本机导航网页'))
                return
            try:
                length = int(self.headers.get('Content-Length', '0'))
                if not 0 < length <= 1024:
                    raise ValueError('请求大小不正确')
                body = json.loads(self.rfile.read(length))
                if self.path in ('/api/localize', '/api/zero'):
                    pose = checked_body(body, ('x', 'y', 'yaw'))
                    nav.align(pose, 'amcl' if self.path.endswith('localize') else 'manual')
                elif self.path == '/api/preview':
                    nav.preview(checked_body(body, ('x', 'y')))
                elif self.path == '/api/start':
                    nav.request_start(checked_body(body, ('plan_id',))['plan_id'])
                elif self.path == '/api/ekf-turn':
                    nav.request_ekf_turn(checked_body(body, ('direction',))['direction'])
                elif self.path == '/api/dock/config':
                    nav.configure_dock(body)
                elif self.path == '/api/dock/start':
                    checked_body(body, ())
                    nav.request_dock()
                elif self.path == '/api/dock/step':
                    if (not isinstance(body, dict) or set(body) != {'kind', 'value'}
                            or body['kind'] not in ('move', 'turn')
                            or type(body['value']) not in (int, float) or not math.isfinite(body['value'])):
                        raise ValueError('单步验收参数不正确')
                    nav.request_dock_step(body['kind'], body['value'])
                elif self.path == '/api/dock/reverse':
                    checked_body(body, ())
                    nav.request_camera_reverse()
                elif self.path == '/api/stop':
                    checked_body(body, ())
                    nav.request_stop()
                else:
                    self.send(404, dict(error='未知操作'))
                    return
            except Exception as exc:
                self.send(409, dict(error=str(exc)))
                return
            self.send(200, nav.snapshot())
    return Handler


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', required=True, help='已核实的 RK RS485 设备路径')
    parser.add_argument('--map-yaml', required=True, type=Path)
    parser.add_argument('--map-pgm', required=True, type=Path)
    parser.add_argument('--map-sha256', required=True)
    parser.add_argument('--yaml-sha256', required=True)
    parser.add_argument('--scan-topic', default='/lidar1/laser_fan')
    parser.add_argument('--laser-x', type=float, default=.13, help='雷达相对车体的前向偏移（米）')
    parser.add_argument('--laser-y', type=float, default=0., help='雷达相对车体的左向偏移（米）')
    parser.add_argument('--laser-yaw', type=float, default=0., help='雷达相对车体的偏航（弧度）')
    parser.add_argument('--obstacle-min-range', type=float, default=1.,
                        help='避障采用的最小雷达距离（米），按实际安装确认后设置')
    parser.add_argument('--obstacle-scan-timeout', type=float, default=OBSTACLE_SCAN_TIMEOUT_S,
                        help='持续缺少可用扫描后的 RK 停车等待时间（秒）')
    parser.add_argument('--mode', choices=('ready', 'drive'), default='ready')
    localization = parser.add_mutually_exclusive_group()
    localization.add_argument('--manual-only', action='store_true', help='只启用地图手动对齐')
    localization.add_argument('--continuous-amcl', action='store_true', help='持续 AMCL 跟踪，停车后修正地图参考并重规划')
    parser.add_argument('--no-modeled-error-margin', action='store_true',
                        help='路线扫掠只检查车体包络，不叠加动作结束误差')
    parser.add_argument('--obstacle-test', action='store_true', help='启用前方雷达挡路停车与自动重规划')
    parser.add_argument('--trace-feedback-timing', action='store_true',
                        help='在 RK 本机接口记录最近 4096 条 QUERY 的分段计时')
    parser.add_argument('--ekf-imu-topic', help='启用二维融合，使用此 IMU 陀螺仪话题')
    parser.add_argument('--ekf-executable', type=Path, help='使用指定的 robot_localization EKF 程序')
    parser.add_argument('--ekf-turn-test', action='store_true', help='允许显式触发单次 EKF 监督的原地 90° 转向试验')
    parser.add_argument('--dock-config', type=Path,
                        default=Path.home()/'.local/state/liantong-robot/dock-config.json',
                        help='绑定地图的桩位JSON，服务重启后保留')
    parser.add_argument('--dock-camera', help='后视相机设备，启用只读画面')
    parser.add_argument('--dock-tag-id', type=int, help='实际识别并确认的 tag36h11 ID')
    parser.add_argument('--dock-tag-size-m', type=float, help='尺量的标签黑边边长（米）')
    parser.add_argument('--dock-camera-height-m', type=float, help='尺量的相机高度（米）')
    parser.add_argument('--dock-camera-yaw-deg', type=float, help='相机安装偏航（度）')
    parser.add_argument('--dock-camera-pitch-deg', type=float, help='相机安装俯仰（度）')
    parser.add_argument('--dock-camera-roll-deg', type=float, help='相机安装横滚（度）')
    parser.add_argument('--dock-visual-verified', action='store_true', help='静态多距离和偏移验证通过后启用对接动作')
    parser.add_argument('--dock-single-step-test', action='store_true', help='允许人工看护的对接单步现场验收')
    parser.add_argument('--ekf-move-correction', action='store_true', help='启用 EKF 航向与横向误差的直行闭环纠偏')
    args = parser.parse_args(argv)
    if args.ekf_executable is not None and not args.ekf_imu_topic:
        parser.error('--ekf-executable 需要 --ekf-imu-topic')
    if args.ekf_turn_test and (not args.ekf_imu_topic or not args.obstacle_test):
        parser.error('--ekf-turn-test 需要 --ekf-imu-topic 和 --obstacle-test')
    if args.ekf_move_correction and not args.ekf_imu_topic:
        parser.error('--ekf-move-correction 需要 --ekf-imu-topic')
    if (not all(math.isfinite(v) for v in (args.laser_x, args.laser_y, args.laser_yaw,
                                          args.obstacle_min_range, args.obstacle_scan_timeout))
            or args.obstacle_min_range < 0 or args.obstacle_scan_timeout <= 0):
        parser.error('雷达参数必须为有限数；最小距离不能为负，缺测等待时间必须为正')
    mounting = dict(laser_x=args.laser_x, laser_y=args.laser_y, laser_yaw=args.laser_yaw)
    grid = load_map(args.map_pgm, args.map_yaml, args.map_sha256, args.yaml_sha256,
                    use_modeled_error_margin=not args.no_modeled_error_margin)
    localizer = None
    if not args.manual_only:
        from v11_ros import RosLocalizer
        localizer = RosLocalizer(args.map_yaml, args.scan_topic, continuous=args.continuous_amcl, **mounting)
    scanner = None
    if args.obstacle_test:
        from v11_ros import RosObstacleScanner
        scanner = RosObstacleScanner(args.scan_topic, min_range_m=args.obstacle_min_range, **mounting)
    ekf = None
    if args.ekf_imu_topic:
        ekf = EkfWorker(args.ekf_imu_topic, args.ekf_executable)
    camera = None
    if args.dock_camera:
        from v12_dock_camera import DockCamera
        camera = DockCamera(args.dock_camera, target_id=args.dock_tag_id, tag_size_m=args.dock_tag_size_m,
                            mount_yaw_deg=args.dock_camera_yaw_deg, mount_pitch_deg=args.dock_camera_pitch_deg,
                            mount_roll_deg=args.dock_camera_roll_deg, camera_height_m=args.dock_camera_height_m,
                            verified=args.dock_visual_verified)
        camera.start()
    nav = Navigation(grid, localizer, mode=args.mode, scanner=scanner, ekf=ekf, ekf_turn_test=args.ekf_turn_test,
                     camera=camera, dock_single_step_test=args.dock_single_step_test, dock_config_path=args.dock_config,
                     obstacle_scan_timeout_s=args.obstacle_scan_timeout,
                     continuous_amcl=args.continuous_amcl, move_correction=args.ekf_move_correction)
    closed = threading.Event()
    workers = [threading.Thread(target=nav.run, args=(args.port, closed, args.trace_feedback_timing),
                                name='v12-navigation')]
    if scanner is not None:
        for work in (nav.update_scan, nav.clear_obstacle_rays):
            workers.append(threading.Thread(target=nav.run_obstacle_worker, args=(closed, work), name=work.__name__))
    try:
        with ThreadingHTTPServer(('127.0.0.1', 8767), handler_for(nav)) as server:
            for worker in workers:
                worker.start()
            print('RK V12 map API: http://127.0.0.1:8767 ({})'.format(args.mode), flush=True)
            server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        closed.set()
        for worker in workers:
            if worker.ident is not None:
                worker.join()
        if localizer is not None:
            localizer.close()
        if scanner is not None:
            scanner.close()
        if ekf is not None:
            ekf.close()
        if camera is not None:
            camera.close()


if __name__ == '__main__':
    main()
