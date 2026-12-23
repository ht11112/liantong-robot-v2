#include "mq.h"
#include <math.h>
#include <string.h>

#ifndef MQ_MOVE_CRUISE_RPM
#define MQ_MOVE_CRUISE_RPM 2
#endif
#ifndef MQ_MOVE_NEAR_RPM
#define MQ_MOVE_NEAR_RPM 1
#endif
#ifndef MQ_TURN_RPM
#define MQ_TURN_RPM 1
#endif
#if MQ_MOVE_CRUISE_RPM < 0 || MQ_MOVE_CRUISE_RPM > INT16_MAX || \
    MQ_MOVE_NEAR_RPM < 0 || MQ_MOVE_NEAR_RPM > INT16_MAX || \
    MQ_TURN_RPM < 0 || MQ_TURN_RPM > INT16_MAX
#error "Wheel RPM magnitudes must be integers from 0 to INT16_MAX"
#endif

static bool after(uint32_t a,uint32_t b) { return (int32_t)(a-b)>0; }
static float absf(float a) { return a<0.f?-a:a; }
static float wrap(float a) { return atan2f(sinf(a),cosf(a)); }
static bool zero_sample(const MQOdom *o) {
  return o->left_tenths_rpm>=-2 && o->left_tenths_rpm<=2 &&
         o->right_tenths_rpm>=-2 && o->right_tenths_rpm<=2;
}
static MQDriveView view(MQ *q) { return q->drive.view(q->drive_user); }
static bool verified_stopped(MQ *q) {
  MQDriveView d=view(q);
  return !mq_is_executing(q) && d.state==MQ_DRIVE_STOPPED && d.stop_verified &&
    d.guard_valid && !d.error;
}
bool mq_is_executing(const MQ *q) {
  return q->state==MQ_ARMING || q->state==MQ_MOVE || q->state==MQ_TURN ||
         q->state==MQ_BARRIER || q->state==MQ_STOPPING;
}
static bool lease_active(const MQ *q) {
  return mq_is_executing(q) && q->state!=MQ_STOPPING;
}
uint32_t mq_lease_remaining_ms(const MQ *q,uint32_t now) {
  uint32_t elapsed=now-q->lease_started_ms;
  return lease_active(q) && elapsed<MQ_LEASE_MS ? MQ_LEASE_MS-elapsed : 0;
}
void mq_init(MQ *q,uint64_t boot_id,const MQDriveOps *ops,void *user) {
  memset(q,0,sizeof(*q));q->boot_id=boot_id;q->drive=*ops;q->drive_user=user;
  q->odom.epoch=1;q->state=MQ_IDLE;
  if(!boot_id){q->first_error=MQ_ERR_BOOT;q->critical_latched=true;}
}
/* 保留首个故障并进入停车流程；串口和启动故障还会锁存。 */
void mq_fault(MQ *q,uint32_t error,uint32_t now) {
  if(error==MQ_ERR_UART || error==MQ_ERR_BOOT)q->critical_latched=true;
  if(!q->first_error){q->first_error=error;q->first_error_tick_ms=now;}
  if(q->state!=MQ_STOPPING){
    q->state=MQ_STOPPING;q->target_pending=false;
    q->physical_stop_confirmed=false;q->drive.stop(q->drive_user,now);
  }
}
/* 里程计只积分连续真实样本；异常恢复要求停稳及连续有效反馈。 */
void mq_sample(MQ *q,const MQSample *s) {
  MQOdom *o=&q->odom;
  bool stationary=s->left_tenths_rpm>=-2 && s->left_tenths_rpm<=2 &&
    s->right_tenths_rpm>=-2 && s->right_tenths_rpm<=2;
  if(!s->valid) {
    uint32_t previous_sequence=o->valid?o->sample_sequence:o->recovery_sequence;
    uint32_t previous_tick=o->valid?o->measurement_tick_ms:o->recovery_tick;
    /* Repeated invalid sources reset the good count, never move the window. */
    if(o->valid)o->recovery_start_tick=o->measurement_tick_ms;
    bool safe=o->initialized && (o->valid || o->recovery_allowed) && zero_sample(o) &&
      stationary && verified_stopped(q) && s->sequence-previous_sequence==1u &&
      s->tick_ms-previous_tick>0u && s->tick_ms-previous_tick<=MQ_SAMPLE_TIMEOUT_MS &&
      s->tick_ms-o->recovery_start_tick<=MQ_SAMPLE_TIMEOUT_MS;
    o->valid=false;o->discontinuities++;
    o->recovery_allowed=safe;o->recovery_count=0;
    o->recovery_sequence=s->sequence;o->recovery_tick=s->tick_ms;
    if(mq_is_executing(q))mq_fault(q,MQ_ERR_ODOM,s->tick_ms);
    return;
  }
  /* The boot STOP must finish before a real zero-speed source sets the origin. */
  if(!o->initialized && (!stationary || !verified_stopped(q)))return;
  if(o->initialized && s->sequence==o->sample_sequence) return;
  float l=(float)s->left_tenths_rpm*(MQ_PI*MQ_DIAMETER_M/600.f);
  float r=-(float)s->right_tenths_rpm*(MQ_PI*MQ_DIAMETER_M/600.f);
  float v=(l+r)*.5f,w=(r-l)/MQ_SEPARATION_M;
  uint32_t dt=s->tick_ms-o->measurement_tick_ms;
  uint32_t sequence_step=s->sequence-o->sample_sequence;
  bool continuous=sequence_step==1u && dt>0u && dt<=MQ_SAMPLE_TIMEOUT_MS;
  bool recovering=o->initialized && !o->valid;
  if(o->initialized && o->valid && !continuous) {
    /* Discard a forward source gap while parked. This is only recovery sample
       one; neither this gap nor the later recovery samples are integrated. */
    o->recovery_allowed=sequence_step>1u && sequence_step<0x80000000u &&
      dt>0u && dt<=MQ_SAMPLE_TIMEOUT_MS && zero_sample(o) && stationary && verified_stopped(q);
    o->recovery_start_tick=o->measurement_tick_ms;
    o->recovery_sequence=s->sequence;o->recovery_tick=s->tick_ms;
    o->recovery_count=o->recovery_allowed?1u:0u;
    o->valid=false;o->discontinuities++;recovering=true;
  } else if(recovering) {
    if(!o->recovery_allowed || !verified_stopped(q) || !stationary ||
       s->sequence-o->recovery_sequence!=1u ||
       s->tick_ms-o->recovery_tick==0u || s->tick_ms-o->recovery_tick>MQ_SAMPLE_TIMEOUT_MS ||
       s->tick_ms-o->recovery_start_tick>MQ_SAMPLE_TIMEOUT_MS) {
      o->recovery_allowed=false;o->recovery_count=0;
    } else {
      o->recovery_sequence=s->sequence;o->recovery_tick=s->tick_ms;
      if(++o->recovery_count>=3u){o->valid=true;o->recovery_allowed=false;}
    }
  }
  if(o->initialized && !recovering) {
    if(continuous && o->valid) {
      float seconds=(float)dt*.001f;
      float ds=(o->previous_v+v)*.5f*seconds;
      float angle=(o->previous_w+w)*.5f*seconds;
      float half=angle*.5f,scale=absf(half)>.000001f?sinf(half)/half:1.f;
      o->x+=ds*scale*cosf(o->yaw+half);o->y+=ds*scale*sinf(o->yaw+half);
      o->travel+=ds;o->yaw_total+=angle;o->yaw=wrap(o->yaw+angle);
    } else if(!continuous) { o->valid=false;o->discontinuities++; }
  } else if(!o->initialized) { o->valid=true;o->initialized=true; }
  o->previous_v=v;o->previous_w=w;o->v=v;o->w=w;
  o->sample_sequence=s->sequence;o->measurement_tick_ms=s->tick_ms;
  o->left_tenths_rpm=s->left_tenths_rpm;o->right_tenths_rpm=s->right_tenths_rpm;
  o->position_left=s->position_left;o->position_right=s->position_right;
  if(!o->valid && mq_is_executing(q))mq_fault(q,MQ_ERR_ODOM,s->tick_ms);
  if(q->state==MQ_BARRIER && q->barrier_applied && s->sequence!=q->barrier_sample &&
      after(s->tick_ms,q->target_requested_ms)) {
    q->barrier_sample=s->sequence;
    q->zero_count=zero_sample(o)?q->zero_count+1u:0;
  }
}
static uint32_t crc_byte(uint32_t c,uint8_t b) {
  c^=b;for(unsigned j=0;j<8;j++)c=(c>>1)^((0u-(c&1u))&0xedb88320u);return c;
}
uint32_t mq_segments_crc(const MQSegment *segments,uint16_t count) {
  uint32_t crc=0xffffffffu;
  for(uint16_t i=0;i<count;i++) {
    uint32_t words[2];words[0]=segments[i].kind;memcpy(&words[1],&segments[i].value,4);
    for(unsigned j=0;j<2;j++)for(unsigned k=0;k<4;k++)crc=crc_byte(crc,(uint8_t)(words[j]>>(k*8)));
  }
  return ~crc;
}
static bool segment_valid(MQSegment s) {
  return isfinite(s.value) && (s.kind==MQ_KIND_MOVE || s.kind==MQ_KIND_MOVE_GUIDED ? s.value>0.f && s.value<=1000.f :
    s.kind==MQ_KIND_TURN ? absf(s.value)>0.f && absf(s.value)<=2.f*MQ_PI :
    s.kind==MQ_KIND_DOCK_MOVE ? s.value<-.005f && s.value>=-1.f :
    s.kind==MQ_KIND_DOCK_TURN && absf(s.value)>MQ_PI/180.f && absf(s.value)<=MQ_PI/36.f);
}
/* BEGIN 建立待上传队列，不启动电机；任务号在本次启动内单调递增。 */
MQResult mq_begin(MQ *q,uint64_t task,uint32_t epoch,uint16_t count,
                  uint32_t crc,uint32_t lease_ms) {
  if(!task || !count || count>MQ_CAPACITY || lease_ms!=MQ_LEASE_MS)return MQ_INVALID;
  if(epoch!=q->odom.epoch)return MQ_IDENTITY;
  if(task<q->task_id)return MQ_ORDER; /* Monotonic boot-local replay watermark. */
  if(task==q->task_id) {
    return q->count==count && q->expected_crc==crc ? MQ_OK:MQ_ORDER;
  }
  if(mq_is_executing(q))return MQ_BUSY;
  MQDriveView d=view(q);
  if(d.state!=MQ_DRIVE_STOPPED || !d.stop_verified || !d.guard_valid || d.error || !q->odom.valid || q->critical_latched)return MQ_UNHEALTHY;
  q->task_id=task;q->count=count;q->expected_crc=crc;
  q->received=q->index=0;q->epoch_at_upload=epoch;q->state=MQ_LOADING;
  q->committed=q->has_started=q->arrival_reached=q->physical_stop_confirmed=false;
  q->first_error=q->first_drive_error=q->first_error_tick_ms=0;
  q->target_pending=false;q->zero_count=0;q->progress=q->yaw_deviation=q->lateral_deviation=0.f;
  return MQ_OK;
}
/* 相同序号和内容可重复确认；新段必须按顺序上传。 */
MQResult mq_append(MQ *q,uint64_t task,uint16_t index,MQSegment s) {
  if(task!=q->task_id)return MQ_IDENTITY;
  if(!segment_valid(s) || index>=q->count || (s.kind>=MQ_KIND_DOCK_MOVE && q->count!=1u))return MQ_INVALID;
  if(index<q->received) {
    return q->segments[index].kind==s.kind && q->segments[index].value==s.value?MQ_OK:MQ_ORDER;
  }
  if(q->state!=MQ_LOADING)return MQ_BUSY;
  if(index!=q->received)return MQ_ORDER;
  q->segments[q->received++]=s;return MQ_OK;
}
/* 全部分段及 CRC 校验通过后才进入 READY。 */
MQResult mq_commit(MQ *q,uint64_t task) {
  if(task!=q->task_id || q->epoch_at_upload!=q->odom.epoch)return MQ_IDENTITY;
  if(q->committed)return MQ_OK;
  if(q->state!=MQ_LOADING || q->received!=q->count)return MQ_ORDER;
  if(mq_segments_crc(q->segments,q->count)!=q->expected_crc)return MQ_CRC;
  q->committed=true;q->state=MQ_READY;return MQ_OK;
}
/* START 仅接受当前 READY 队列，并要求底盘健康、反馈新鲜和实测零速。 */
MQResult mq_start(MQ *q,uint64_t task,uint32_t now) {
  if(task!=q->task_id || q->epoch_at_upload!=q->odom.epoch)return MQ_IDENTITY;
  /* Critical boot/UART faults also invalidate an old successful START ACK. */
  if(q->critical_latched)return MQ_UNHEALTHY;
  if(q->has_started)return MQ_OK; /* A repeated START never runs a finished task again. */
  if(q->state!=MQ_READY || !q->committed)return MQ_ORDER;
  MQDriveView d=view(q);
  if(d.state!=MQ_DRIVE_STOPPED || !d.stop_verified || !d.guard_valid || d.error || q->first_error || !q->boot_id)return MQ_UNHEALTHY;
  if(!q->odom.valid || !q->odom.initialized || now-q->odom.measurement_tick_ms>=MQ_SAMPLE_TIMEOUT_MS || !zero_sample(&q->odom))return MQ_STALE;
  q->has_started=true;q->started_ms=q->lease_started_ms=now;q->index=0;q->state=MQ_ARMING;
  q->drive.arm(q->drive_user,now);return MQ_OK;
}
/* 只续当前活动任务；过期租约不能通过迟到续约恢复。 */
MQResult mq_renew(MQ *q,uint64_t task,uint32_t now) {
  if(task!=q->task_id || q->epoch_at_upload!=q->odom.epoch)return MQ_IDENTITY;
  if(!lease_active(q))return MQ_ORDER;
  if(!mq_lease_remaining_ms(q,now)){
    mq_fault(q,MQ_ERR_DEADLINE,now);return MQ_EXPIRED;
  }
  MQDriveView d=view(q);
  if(q->critical_latched || q->first_error || d.error || !d.guard_valid ||
     (d.state!=MQ_DRIVE_ENABLED && !(q->state==MQ_ARMING && d.state==MQ_DRIVE_ARMING)))
    return MQ_UNHEALTHY;
  if(!q->odom.valid || now-q->odom.measurement_tick_ms>=MQ_SAMPLE_TIMEOUT_MS)return MQ_STALE;
  q->lease_started_ms=now;
  return MQ_OK;
}
static bool guided_move(const MQ *q) {
  return q->state==MQ_MOVE && q->segments[q->index].kind==MQ_KIND_MOVE_GUIDED;
}
bool mq_steer_active(const MQ *q,uint32_t now) {
  return guided_move(q) && q->steer_valid && now-q->steer_basis_ms<MQ_STEER_TIMEOUT_MS;
}
static bool steer_expired(MQ *q,uint32_t now) {
  if(now-(q->steer_valid?q->steer_basis_ms:q->steer_wait_ms)<MQ_STEER_TIMEOUT_MS)return false;
  mq_fault(q,MQ_ERR_STEER,now);return true;
}
MQResult mq_steer(MQ *q,uint64_t task,uint16_t index,int16_t bias_millirpm,
                  uint32_t basis_ms,uint32_t now) {
  if(task!=q->task_id || q->epoch_at_upload!=q->odom.epoch)return MQ_IDENTITY;
  if(bias_millirpm < -2000 || bias_millirpm > 2000)return MQ_INVALID;
  if(!guided_move(q) || index!=q->index)return MQ_ORDER;
  if(!mq_lease_remaining_ms(q,now)){mq_fault(q,MQ_ERR_DEADLINE,now);return MQ_EXPIRED;}
  if(steer_expired(q,now))return MQ_EXPIRED;
  MQDriveView d=view(q);
  if(q->first_error || q->critical_latched || d.error || !d.guard_valid || d.state!=MQ_DRIVE_ENABLED)return MQ_UNHEALTHY;
  if(!q->odom.valid || now-q->odom.measurement_tick_ms>=MQ_SAMPLE_TIMEOUT_MS ||
     now-basis_ms>=MQ_STEER_TIMEOUT_MS || (q->steer_valid && after(q->steer_basis_ms,basis_ms)))return MQ_STALE;
  if(!bias_millirpm || (bias_millirpm<0)!=(q->steer_bias_millirpm<0))q->steer_residual=0;
  q->steer_basis_ms=basis_ms;q->steer_bias_millirpm=bias_millirpm;q->steer_valid=true;
  return MQ_OK;
}
/* STOP 作废尚未执行的队列；物理停稳由驱动反馈确认。 */
void mq_stop(MQ *q,uint32_t now) {
  if(q->has_started && q->state!=MQ_COMPLETE && q->state!=MQ_FAILED)mq_fault(q,MQ_ERR_CANCEL,now);
  else {
    q->state=MQ_STOPPING;q->physical_stop_confirmed=false;
    q->drive.stop(q->drive_user,now);
  }
  q->committed=false; /* STOP invalidates every queued but unexecuted action. */
}
MQResult mq_reset_odom(MQ *q,uint32_t now) {
  if(q->critical_latched)return MQ_UNHEALTHY;
  MQDriveView d=view(q);
  if(mq_is_executing(q) || d.state!=MQ_DRIVE_STOPPED || !d.stop_verified || !d.guard_valid || d.error)return MQ_BUSY;
  if(!q->odom.initialized || now-q->odom.measurement_tick_ms>=MQ_SAMPLE_TIMEOUT_MS || !zero_sample(&q->odom))return MQ_STALE;
  MQOdom old=q->odom;memset(&q->odom,0,sizeof(q->odom));
  q->odom.epoch=old.epoch+1u;if(!q->odom.epoch)q->odom.epoch=1;
  q->odom.sample_sequence=old.sample_sequence;q->odom.measurement_tick_ms=old.measurement_tick_ms;
  q->odom.left_tenths_rpm=old.left_tenths_rpm;q->odom.right_tenths_rpm=old.right_tenths_rpm;
  q->odom.position_left=old.position_left;q->odom.position_right=old.position_right;
  q->odom.previous_v=old.v;q->odom.previous_w=old.w;
  q->odom.initialized=q->odom.valid=true;q->state=MQ_IDLE;
  q->committed=q->has_started=q->arrival_reached=false;
  q->count=q->received=q->index=0;q->first_error=q->first_drive_error=0;
  return MQ_OK;
}
static void begin_segment(MQ *q,uint32_t now) {
  q->segment_travel=q->odom.travel;q->segment_yaw=q->odom.yaw_total;
  q->segment_x=q->odom.x;q->segment_y=q->odom.y;
  q->progress=q->yaw_deviation=q->lateral_deviation=0.f;
  q->desired_left=q->desired_right=0;q->target_generation=0;q->target_pending=false;
  q->steer_valid=false;q->steer_residual=0;q->steer_bias_millirpm=0;q->steer_wait_ms=now;
  uint32_t kind=q->segments[q->index].kind;
  q->state=(kind==MQ_KIND_TURN || kind==MQ_KIND_DOCK_TURN)?MQ_TURN:MQ_MOVE;
}
static bool request_target(MQ *q,int16_t l,int16_t r,uint32_t now) {
  if(q->target_pending)return false;
  if(q->target_generation && l==q->desired_left && r==q->desired_right && now-q->last_target_ms<100u)return false;
  uint32_t generation=q->drive.target(q->drive_user,l,r,now);
  if(!generation){mq_fault(q,MQ_ERR_DRIVE,now);return false;}
  q->desired_left=l;q->desired_right=r;q->target_generation=generation;
  q->target_requested_ms=q->last_target_ms=now;q->target_pending=true;
  return true;
}
static void guided_target(MQ *q,int16_t rpm,uint32_t now) {
  if(!q->steer_valid){request_target(q,0,0,now);return;}
  /* Advance fractional RPM only when a real 100ms target slot is accepted.
     Delayed CAN application stretches a slot; missed slots are never replayed. */
  if(q->target_pending || (q->target_generation && now-q->last_target_ms<100u))return;
  uint16_t total=q->steer_residual+(uint16_t)(q->steer_bias_millirpm<0?-q->steer_bias_millirpm:q->steer_bias_millirpm);
  int16_t trim=(int16_t)(total/1000u);
  if(trim>rpm)trim=rpm;
  int16_t left=rpm,right=rpm;
  if(q->steer_bias_millirpm>0)left-=trim;else right-=trim;
  if(request_target(q,left,(int16_t)-right,now))q->steer_residual=total%1000u;
}
/* 周期状态机检查反馈与租约，段间先下发零速并等待实测停稳。 */
void mq_tick(MQ *q,uint32_t now) {
  MQDriveView d=view(q);
  if(d.error && !q->first_drive_error)q->first_drive_error=d.error;
  if(q->state==MQ_STOPPING) {
    if((d.error || d.state==MQ_DRIVE_FAILED) && !q->first_error) {
      q->first_error=MQ_ERR_DRIVE;q->first_error_tick_ms=now;
    }
    if(d.state==MQ_DRIVE_STOPPED || d.state==MQ_DRIVE_FAILED) {
      q->physical_stop_confirmed=d.stop_verified;
      if(!d.stop_verified && !q->first_error){q->first_error=MQ_ERR_DRIVE;q->first_error_tick_ms=now;}
      if(q->first_error || !d.stop_verified)q->state=MQ_FAILED;
      else q->state=q->arrival_reached?MQ_COMPLETE:q->has_started?MQ_FAILED:MQ_IDLE;
    }
    return;
  }
  if(!mq_is_executing(q))return;
  if(d.error || d.state==MQ_DRIVE_FAILED){mq_fault(q,MQ_ERR_DRIVE,now);return;}
  if(!q->odom.valid || now-q->odom.measurement_tick_ms>=MQ_SAMPLE_TIMEOUT_MS){mq_fault(q,MQ_ERR_ODOM,now);return;}
  if(!mq_lease_remaining_ms(q,now)){mq_fault(q,MQ_ERR_DEADLINE,now);return;}
  if(guided_move(q) && steer_expired(q,now))return;
  if(q->target_pending) {
    if(d.applied_generation==q->target_generation) {
      if(now-q->target_requested_ms>=300u){mq_fault(q,MQ_ERR_APPLY,now);return;}
      q->target_pending=false;
      if(q->state==MQ_BARRIER && q->desired_left==0 && q->desired_right==0) {
        q->barrier_applied=true;q->target_requested_ms=d.applied_tick_ms;
        q->barrier_sample=q->odom.sample_sequence;q->zero_count=0;
      }
    } else if(now-q->target_requested_ms>=300u){mq_fault(q,MQ_ERR_APPLY,now);return;}
  }
  if(q->state==MQ_ARMING) {
    if(d.state==MQ_DRIVE_ENABLED){begin_segment(q,now);}
    else if(now-q->started_ms>=3000u)mq_fault(q,MQ_ERR_DRIVE,now);
    return;
  }
  if(d.state!=MQ_DRIVE_ENABLED || !d.guard_valid){mq_fault(q,MQ_ERR_DRIVE,now);return;}
  if(q->state==MQ_BARRIER) {
    if(now-q->barrier_started_ms>=2000u){mq_fault(q,MQ_ERR_HANDOFF,now);return;}
    if(q->barrier_applied && q->zero_count>=5u){q->index++;begin_segment(q,now);return;}
    if(!q->barrier_applied)request_target(q,0,0,now);
    return;
  }
  MQSegment s=q->segments[q->index];
  q->yaw_deviation=q->odom.yaw_total-q->segment_yaw;
  q->lateral_deviation=-(q->odom.x-q->segment_x)*sinf(q->segment_yaw)+(q->odom.y-q->segment_y)*cosf(q->segment_yaw);
  bool move=s.kind==MQ_KIND_MOVE || s.kind==MQ_KIND_MOVE_GUIDED || s.kind==MQ_KIND_DOCK_MOVE;
  q->progress=(s.value>0.f?1.f:-1.f)*(move?q->odom.travel-q->segment_travel:
    q->odom.yaw_total-q->segment_yaw);
  float tolerance=s.kind==MQ_KIND_DOCK_MOVE?.005f:s.kind==MQ_KIND_DOCK_TURN?MQ_PI/180.f:
    move?(q->index+1u==q->count?.10f:.02f):MQ_PI/60.f;
  float remaining=absf(s.value)-q->progress;
  if(remaining<=tolerance) {
    if(q->index+1u==q->count) {
      q->arrival_reached=true;q->state=MQ_STOPPING;q->physical_stop_confirmed=false;
      q->target_pending=false;q->drive.stop(q->drive_user,now);return;
    }
    q->state=MQ_BARRIER;q->barrier_started_ms=now;q->barrier_applied=false;
    q->zero_count=0;
    /* The last nonzero command can still be in flight. Submit zero after its
       original acknowledgement, never relabel it as a zero command. */
    if(!q->target_pending){q->target_generation=0;request_target(q,0,0,now);}
    return;
  }
  if(move) {
    int16_t rpm=s.kind==MQ_KIND_DOCK_MOVE?-1:remaining<=.30f?MQ_MOVE_NEAR_RPM:MQ_MOVE_CRUISE_RPM;
    if(s.kind==MQ_KIND_MOVE_GUIDED)guided_target(q,rpm,now);
    else request_target(q,rpm,(int16_t)-rpm,now);
  } else {
    int16_t speed=s.kind==MQ_KIND_DOCK_TURN?1:MQ_TURN_RPM;
    int16_t rpm=s.value>0.f?-speed:speed;
    request_target(q,rpm,rpm,now);
  }
}
