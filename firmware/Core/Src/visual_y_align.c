#include "visual_y_align.h"
#include "id6_relative.h"
#include "robot_control_config.h"
#include "6020_pid.h"
#include "bsp_can.h"
#include "pi_link.h"
#include "chassis_can.h"
#include "X_V2.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include <limits.h>

volatile visual_y_command_t g_visual_y_command;
volatile visual_y_debug_t g_visual_y;
volatile uint32_t g_visual_y_trigger, g_visual_y_request_id;
volatile uint8_t g_visual_y_motion_gate;
volatile uint8_t g_visual_y_supervised, g_visual_y_expected_color;
static uint8_t continuous, key_position_mode;
static int8_t id6_command_sign;
static uint8_t prepare_started, prepare_fault, prepare_holding, prepare_settling;
static uint32_t prepare_at, prepare_settle_at;
static uint32_t prepare_epoch;
static volatile int32_t position_deci;
static volatile uint32_t position_tick, position_epoch, position_frames, motor_error_count;
static volatile uint8_t position_seen,velocity_seen;
static volatile int32_t velocity_deci;
static volatile uint32_t velocity_tick,velocity_epoch;
static volatile uint32_t rx6, vel6;
static volatile uint32_t raw35;
static volatile uint32_t enable_replies, velocity_replies, position_replies;
static volatile uint8_t position_status;
static struct {
    uint8_t reserve, settling, wait_frame;
    uint32_t issued, stable_at, after;
    float goal, start;
    uint16_t before_px, seq;
    uint8_t samples, good;
} step;
static volatile uint8_t flags_seen, drive_flags;
static volatile uint32_t flags_tick;
static uint32_t flags_query_at;
static volatile uint8_t enable_status, velocity_status;
static uint32_t raw35_base;
static uint8_t poll_velocity;
static uint32_t rx_base, pos_base, vel_base, bad_base;
static id6_relative_t y_ref;
static uint32_t speed_epoch,stop_at;
static uint8_t stopping;
typedef struct { float rpm; uint32_t pos_at,vel_at,epoch; uint8_t seen; } speed_sample_t;
static uint8_t ready, owned, need_arm, hold_settling, aligned_settling, have_position;
static uint8_t origin_set, motor_enabled;
static uint32_t hold_at, align_at, align_frames, started, poll_at, gm_epoch, motor_epoch;
static uint32_t can_errors, pi_errors, drive_errors, last_position_frame;
static uint16_t gimbal_can_errors;
static float origin, last_position;
static pi_target_t binding;

void visual_y_align_can_feedback(CAN_HandleTypeDef *can, const CAN_RxHeaderTypeDef *h,
                                 const uint8_t d[8]) {
#if CPI_VISUAL_Y_ALIGN_ENABLE
    uint32_t mag, now;
    if(can->Instance==CAN1 && h->IDE==CAN_ID_EXT && ((h->ExtId>>8)&255U)==6U) {
        rx6++;
        if(h->RTR==CAN_RTR_DATA && h->DLC && d[0]==0x35U) raw35++;
    }
    if(can->Instance!=CAN1 || h->IDE!=CAN_ID_EXT || h->RTR!=CAN_RTR_DATA || h->ExtId!=0x600U) return;
    if(h->DLC==3U && d[0]==0xFDU && d[2]==0x6BU) {
        position_status=d[1];position_replies++;
        /* Receipt and optional arrival replies are diagnostics, never proof of travel. */
        if(d[1]!=0x02U && d[1]!=0x9FU) motor_error_count++;
        return;
    }
    if(h->DLC==3U && (d[0]==0xF3U || d[0]==0xF6U || d[0]==0xFEU) && d[2]==0x6BU) {
        if(d[0]==0xF3U) { enable_status=d[1];enable_replies++; }
        if(d[0]==0xF6U) { velocity_status=d[1];velocity_replies++; }
        if(d[1]!=2U) motor_error_count++;
        return;
    }
    if(h->DLC==3U && d[0]==0x3AU && d[2]==0x6BU) {
        drive_flags=d[1];flags_tick=HAL_GetTick();flags_seen=1U;
        return;
    }
    if(h->DLC && d[0]==0x35U) {
        if(h->DLC!=5U || d[1]>1U || d[4]!=0x6BU) { motor_error_count++;return; }
        now=HAL_GetTick();
        if(!velocity_seen || now-velocity_tick>=CPI_VISUAL_Y_MOTOR_TIMEOUT_MS) velocity_epoch++;
        velocity_deci=(d[1]?-1:1)*((int32_t)d[2]*256+d[3]);
        velocity_tick=now;velocity_seen=1U;vel6++;
        return;
    }
    if(h->DLC!=7U || d[0]!=0x36U || d[1]>1U || d[6]!=0x6BU) {
        if(h->DLC && d[0]==0x36U) g_visual_y.position_errors++;
        return;
    }
    mag=((uint32_t)d[2]<<24)|((uint32_t)d[3]<<16)|((uint32_t)d[4]<<8)|d[5];
    if(mag>INT32_MAX) { g_visual_y.position_errors++; return; }
    now=HAL_GetTick();
    if(!position_seen || (uint32_t)(now-position_tick)>=CPI_VISUAL_Y_MOTOR_TIMEOUT_MS) position_epoch++;
    position_deci=d[1]?-(int32_t)mag:(int32_t)mag;
    position_tick=now; position_frames++; position_seen=1U;
#else
    (void)can;(void)h;(void)d;
#endif
}
static uint8_t active(void);
static uint8_t motor_snapshot(float *pos, uint32_t *epoch, uint32_t *frames, speed_sample_t *s) {
    uint32_t primask=__get_PRIMASK(), stamp;
    uint8_t seen;
    __disable_irq();
    *pos=(float)position_deci*0.1f; *epoch=position_epoch; *frames=position_frames;
    stamp=position_tick; seen=position_seen;
    s->pos_at=stamp;s->vel_at=velocity_tick;s->rpm=(float)velocity_deci*0.1f;
    s->epoch=velocity_epoch;s->seen=velocity_seen;
    if(owned && active()) {
        g_visual_y.rx6=rx6-rx_base;
        g_visual_y.raw35=raw35-raw35_base;
        g_visual_y.flags_seen=flags_seen;
        g_visual_y.flags_tick=flags_tick;
        g_visual_y.drive_flags=drive_flags;
        g_visual_y.position_replies=position_replies;
        g_visual_y.position_status=position_status;
        g_visual_y.enable_replies=enable_replies;
        g_visual_y.velocity_replies=velocity_replies;
        g_visual_y.enable_status=enable_status;
        g_visual_y.velocity_status=velocity_status;
        g_visual_y.pos6=position_frames-pos_base;
        g_visual_y.vel6=vel6-vel_base;
        g_visual_y.bad6=g_visual_y.position_errors+motor_error_count-bad_base;
    }
    __set_PRIMASK(primask);
    if(owned && active()) {
        uint32_t sample_time=HAL_GetTick();
        g_visual_y.pos_age_ms=sample_time-stamp;
        g_visual_y.vel_age_ms=sample_time-s->vel_at;
    }
    return (uint8_t)(seen && (uint32_t)(HAL_GetTick()-stamp)<CPI_VISUAL_Y_MOTOR_TIMEOUT_MS);
}
static uint8_t active(void) {
    return (uint8_t)(g_visual_y.state==VISUAL_Y_WAIT_HOLD || g_visual_y.state==VISUAL_Y_ALIGNING ||
                     (continuous && g_visual_y.state==VISUAL_Y_REACHED));
}
static void motor_stop(void) {
    if(g_visual_y.step_deg!=0.0f) {
        step.wait_frame=1U;step.after=HAL_GetTick();
    }
    step.reserve=step.settling=step.good=step.samples=0U;
    g_visual_y.step_deg=0.0f;
    if(owned) {
        vTaskSuspendAll(); X_V2_Stop_Now(6U,false); (void)xTaskResumeAll();
    }
    g_visual_y.motor_rpm=0.0f;
}
static void finish(visual_y_state_t state) {
    g_visual_y.hold_ready=0U;
    motor_stop(); aligned_settling=0U;
    g_visual_y.state=(uint32_t)state;
}
static uint32_t submit(uint32_t command) {
    uint32_t id=0U;
    taskENTER_CRITICAL();
    if(CPI_VISUAL_Y_ALIGN_ENABLE && CPI_OPS_NAV_ENABLE && ready &&
       (command==2U || (!active() && g_visual_y_command.request_id==g_visual_y.ack_id))) {
        g_visual_y_command.command=command;
        id=g_visual_y_command.request_id+1U; if(!id) id=1U;
        __DMB();g_visual_y_command.request_id=id;
    }
    taskEXIT_CRITICAL();return id;
}
uint32_t visual_y_align_start(void) { return submit(1U); }
uint32_t visual_y_align_start_continuous(void) { return submit(3U); }
uint8_t visual_y_align_is_ready(void) { return ready; }
uint32_t visual_y_align_stop(void) { return submit(2U); }
void visual_y_align_init(void) {
    ready=1U;owned=0U;origin_set=0U;motor_enabled=0U;prepare_started=prepare_fault=prepare_holding=prepare_settling=0U;
    gimbal_can_errors=g_6020_tx_drop_count;can_errors=g_chassis_can_tx_drop_count;
    g_visual_y.hold_ready=0U;
    g_visual_y.hold_owned=0U;g_visual_y.state=VISUAL_Y_IDLE;
    g_visual_y.ack_id=g_visual_y_command.request_id; /* discard pre-KEY requests */
}
uint8_t visual_y_align_prepare_hold(int16_t *voltage) {
    moto_info_t gm;
    uint32_t epoch;
    uint8_t reached, valid=gm6020_get_feedback(&gm,&epoch);
    uint32_t now=HAL_GetTick();
    *voltage=0;
    if(!ready || !CPI_VISUAL_Y_ALIGN_ENABLE || !CPI_OPS_NAV_ENABLE) return 0U;
    if(prepare_fault) return prepare_fault;
    if(prepare_started && (!valid || epoch!=prepare_epoch)) {
        prepare_fault=2U;gimbal_stop();return 2U;
    }
    if(!valid) return 0U;
    if(!prepare_started) {
        prepare_started=1U;prepare_epoch=epoch;prepare_at=now;
        gimbal_goto_angle(CPI_GM6020_INITIAL_ANGLE_DEG);
    }
    reached=gimbal_is_target_reached(gm.rotor_angle,gm.rotor_speed);
    if(prepare_holding && !reached) { prepare_holding=0U;prepare_settling=0U;prepare_at=now; }
    if(!prepare_holding && (uint32_t)(now-prepare_at)>=CPI_VISUAL_Y_TIMEOUT_MS) {
        prepare_fault=3U;gimbal_stop();return 3U;
    }
    if(reached) {
        if(!prepare_settling) { prepare_settling=1U;prepare_settle_at=now; }
        if((uint32_t)(now-prepare_settle_at)>=200U) prepare_holding=1U;
    } else prepare_settling=0U;
    *voltage=gimbal_update(gm.rotor_angle,gm.rotor_speed);
    return 1U;
}
/* Task06 in chassis-only KEY mode never enters the ID6 command processor. */
uint8_t visual_y_chassis_hold(int16_t *voltage) {
    uint8_t status;
#if CPI_COMPETITION_ENABLE
    /* Task04 monitors transit. Start this hold with its own CAN baseline. */
    if(!prepare_started) {
        gimbal_can_errors=g_6020_tx_drop_count;can_errors=g_chassis_can_tx_drop_count;
    }
#endif
    status=visual_y_align_prepare_hold(voltage);
    if(gimbal_can_errors!=g_6020_tx_drop_count || can_errors!=g_chassis_can_tx_drop_count)
        status=4U;
    g_visual_y.hold_ready=(uint8_t)(status==1U && prepare_holding);
    g_visual_y.service_tick=HAL_GetTick();
    return status;
}
void visual_y_align_release(void) {
    if(owned) { finish(VISUAL_Y_STOPPED); gimbal_stop(); }
    else if(prepare_started) gimbal_stop();
    prepare_started=prepare_fault=prepare_holding=prepare_settling=0U;
    owned=0U;g_visual_y.hold_owned=0U;
    g_visual_y.ack_id=g_visual_y_command.request_id;
}
static uint8_t target_ok(const pi_target_t *t) {
    return (uint8_t)(pi_link_heartbeat_online() && t->valid && t->source_type==7U &&
      (t->task==PI_TASK_BLOCK || t->task==PI_TASK_RING) &&
      t->age_ms<=CPI_PI_LOC_CONTROL_TIMEOUT_MS &&
      (uint32_t)(HAL_GetTick()-t->last_rx_tick)<=CPI_PI_LOC_CONTROL_TIMEOUT_MS-t->age_ms);
}
/* Task06 only. One enable and software zero per XY request. Reacquiring X
 * pauses the visual loop without resetting the travel reference. */
static uint8_t id6_visual_ready(float pos,const speed_sample_t *speed) {
    int status;
    if(!g_visual_y_motion_gate || stopping) return 0U;
    g_visual_y.y_busy=1U;
    if(!motor_enabled) {
        if(fabsf(speed->rpm)>2.0f) { finish(VISUAL_Y_UNSTABLE);return 0U; }
        vTaskSuspendAll();X_V2_En_Control(6U,true,false);(void)xTaskResumeAll();
        motor_enabled=1U;
        id6_relative_begin(&y_ref,pos,HAL_GetTick());
        return 0U;
    }
    status=id6_relative_step(&y_ref,pos,speed->rpm,speed->pos_at,speed->vel_at);
    if(status<0) { finish(VISUAL_Y_UNSTABLE);return 0U; }
    if(!status) return 0U;
    g_visual_y.zero_deg=y_ref.zero;
    g_visual_y.zero_valid=1U;
    g_visual_y.relative_deg=id6_relative_deg(&y_ref,pos);
    return 1U;
}
/* Check measured travel before accepting loss, reversal or arrival. The physical
 * endpoints are unknown. A command-relative check cannot replace end switches. */
static uint8_t check_step_range(float pos) {
    float moved=(pos-step.start)*(g_visual_y.step_deg>0.0f?1.0f:-1.0f);
    if(moved < -1.0f || moved > fabsf(g_visual_y.step_deg)+2.0f) {
        finish(VISUAL_Y_STEP_RANGE);return 0U;
    }
    return 1U;
}
/* Only the supervised KEY request uses FD. One outstanding trajectory, relative
 * to measured position (raf=2), with no retry on missing ACK or stalled travel. */
static void key_position_step(uint32_t now, float pos, const speed_sample_t *s,
                              const pi_target_t *target, float rpm, uint8_t reserved) {
    float delta, limit, projected;
    if(g_visual_y.step_deg!=0.0f) {
        if(rpm*g_visual_y.step_deg<0.0f) { motor_stop();return; }
        if(now-step.issued>=CPI_KEY_ID6_STEP_TIMEOUT_MS) {
            finish(VISUAL_Y_STEP_TIMEOUT);return;
        }
        if((int32_t)(s->pos_at-step.issued)<=0 || (int32_t)(s->vel_at-step.issued)<=0 ||
           fabsf(pos-step.goal)>1.0f || fabsf(s->rpm)>2.0f) {
            step.settling=0U;return;
        }
        if(!step.settling) { step.settling=1U;step.stable_at=now;return; }
        if((int32_t)(s->pos_at-step.stable_at)<60 || (int32_t)(s->vel_at-step.stable_at)<60) return;
        g_visual_y.step_deg=g_visual_y.motor_rpm=0.0f;
        step.wait_frame=1U;step.after=now;step.settling=0U;
        return;
    }
    if(fabsf(s->rpm)>2.0f) return;
    /* A delayed pre-arrival frame cannot launch another relative move. */
    if(step.wait_frame && ((int32_t)(target->last_rx_tick-target->age_ms-step.after)<=0 ||
       (int32_t)(s->pos_at-step.after)<=0 || (int32_t)(s->vel_at-step.after)<=0)) return;
    /* A new sequence number alone is not evidence that the correction helped.
     * Do not replay a cancelled step after a brief loss and recovery. */
    if(step.before_px) {
        uint16_t error=(uint16_t)fabsf((float)target->dy);
        uint8_t improved=(uint8_t)(error+CPI_KEY_ID6_PROGRESS_PX<=step.before_px);
        if(target->seq!=step.seq) {
            step.seq=target->seq;
            step.samples++;
            step.good=improved?(uint8_t)(step.good+1U):0U;
        }
        if(!improved || step.good<2U) {
            if(step.samples>=3U) finish(VISUAL_Y_NO_PROGRESS);
            return;
        }
    }
    delta=fabsf((float)target->dy)*CPI_KEY_ID6_DEG_PER_PX;
    if(delta>CPI_KEY_ID6_STEP_MAX_DEG) delta=CPI_KEY_ID6_STEP_MAX_DEG;
    delta=(float)((uint32_t)(delta+0.5f));
    if(rpm<0.0f) delta=-delta;
    limit=CPI_VISUAL_Y_TRAVEL_DEG-CPI_VISUAL_Y_STOP_MARGIN_DEG;
    projected=pos-origin+delta;
    if((delta>0.0f && projected>limit) || (delta<0.0f && projected<-limit) ||
       g_visual_y.motor_total_deg+fabsf(delta)>=CPI_VISUAL_Y_TOTAL_DEG) {
        finish(VISUAL_Y_TRAVEL_LIMIT);return;
    }
    /* Use the next poll slot for the two FD fragments. Recheck all gates there. */
    if(!reserved) { step.reserve=1U;return; }
    vTaskSuspendAll();
    if(!g_visual_y_motion_gate || !g_visual_y_supervised ||
       g_visual_y_command.request_id!=g_visual_y.ack_id || !target_ok(target)) {
        (void)xTaskResumeAll();return;
    }
    X_V2_Traj_Pos_Control(6U,delta<0.0f?1U:0U,CPI_VISUAL_Y_ACC_RPMPS,CPI_VISUAL_Y_ACC_RPMPS,
                          fabsf(rpm),fabsf(delta),2U,false);
    (void)xTaskResumeAll();
    step.wait_frame=step.settling=step.samples=step.good=0U;
    step.before_px=(uint16_t)fabsf((float)target->dy);step.seq=target->seq;
    step.start=pos;step.goal=pos+delta;
    g_visual_y.step_commands++;
    g_visual_y.step_deg=delta;g_visual_y.motor_rpm=rpm;
    step.issued=HAL_GetTick();
    if(g_chassis_can_tx_drop_count!=can_errors) finish(VISUAL_Y_CAN_ERROR);
}
uint8_t visual_y_align_step(uint32_t now, uint8_t allow_start, int16_t *voltage) {
    pi_target_t target;
    moto_info_t gm;
    float pos;
    speed_sample_t speed;
    uint32_t id, command, epoch, frames, current_gm_epoch;
    uint8_t gm_valid, motor_valid, reached, vision_pause, reserved;
    *voltage=0;g_visual_y.service_tick=now;
    if(!CPI_VISUAL_Y_ALIGN_ENABLE || !CPI_OPS_NAV_ENABLE || !ready) return 0U;
    if(g_visual_y_trigger==1U || g_visual_y_trigger==2U) {
        uint32_t trigger=g_visual_y_trigger; g_visual_y_trigger=0U;
        g_visual_y_request_id=trigger==1U?visual_y_align_start():visual_y_align_stop();
    }
    gm_valid=gm6020_get_feedback(&gm,&current_gm_epoch);
    motor_valid=motor_snapshot(&pos,&epoch,&frames,&speed);
    g_visual_y.feedback_rpm=speed.rpm;
    g_visual_y.feedback_tick=speed.vel_at;
    g_visual_y.feedback_seen=speed.seen;
    if(continuous && owned && active()) {
        motor_valid=(uint8_t)(motor_valid && speed.seen &&
           HAL_GetTick()-speed.vel_at<CPI_VISUAL_Y_MOTOR_TIMEOUT_MS &&
           (int32_t)(speed.vel_at-started)>0 && (int32_t)(speed.pos_at-started)>0);
    }
    g_visual_y.motor_feedback_valid=motor_valid;
    pi_link_get_alignment_target(&target, g_visual_y_supervised && CPI_VISUAL_XY_TASK==PI_TASK_BLOCK);
    id=g_visual_y_command.request_id;
    if(id!=g_visual_y.ack_id) {
        __DMB();command=g_visual_y_command.command;__DMB();
        if(id==g_visual_y_command.request_id) {
            /* A gap between Task04 submission and the first Task06 tick must
             * not bind the wrong block. Keep the startup hold owner until ACK. */
            if(command==3U && allow_start && g_visual_y_supervised &&
               (!target_ok(&target) || target.color!=g_visual_y_expected_color)) return 0U;
            g_visual_y.ack_id=id;
            if(command==2U) finish(VISUAL_Y_STOPPED);
            else if((command!=1U && command!=3U) || !allow_start) finish(VISUAL_Y_BUSY);
            else if(!target_ok(&target)) finish(VISUAL_Y_TARGET_LOST);
            else if(!gm_valid) finish(VISUAL_Y_GIMBAL_LOST);
            else {
                g_visual_y.hold_ready=0U;
                motor_stop(); owned=1U;g_visual_y.hold_owned=1U; need_arm=1U;
                hold_settling=aligned_settling=have_position=motor_enabled=0U;
                stopping=y_ref.valid=g_visual_y.zero_valid=g_visual_y.y_busy=0U;
                g_visual_y.relative_deg=0.0f;
                step.wait_frame=step.reserve=step.settling=0U;
                step.before_px=0U;g_visual_y.step_commands=0U;
                started=poll_at=now;gm_epoch=current_gm_epoch;binding=target;continuous=(uint8_t)(command==3U);
                /* Latch direction for this request. Position/velocity feedback stays in motor coordinates. */
                key_position_mode=(uint8_t)(continuous && g_visual_y_supervised);
                id6_command_sign=key_position_mode ? CPI_KEY_XY_ID6_SIGN : 1;
                gimbal_can_errors=g_6020_tx_drop_count;
                can_errors=g_chassis_can_tx_drop_count;pi_errors=g_pi_rx_errors;drive_errors=motor_error_count;
                g_visual_y.elapsed_ms=0U;g_visual_y.motor_total_deg=0.0f;
                {
                    uint32_t mask=__get_PRIMASK();
                    __disable_irq();
                    rx_base=rx6;pos_base=position_frames;vel_base=vel6;
                    raw35_base=raw35;
                    flags_seen=g_visual_y.flags_seen=0U;
                    flags_query_at=now;g_visual_y.flags_queries=0U;
                    position_replies=g_visual_y.position_replies=0U;
                    enable_replies=velocity_replies=0U;
                    g_visual_y.enable_replies=g_visual_y.velocity_replies=0U;
                    bad_base=g_visual_y.position_errors+motor_error_count;
                    __set_PRIMASK(mask);
                }
                g_visual_y.polls=g_visual_y.rx6=g_visual_y.pos6=g_visual_y.vel6=g_visual_y.bad6=0U;
                poll_velocity=0U;
                g_visual_y.vel_polls=g_visual_y.raw35=0U;
                g_visual_y.state=VISUAL_Y_WAIT_HOLD;
                motor_stop(); /* Do not move while the old gimbal owner retires. */
                return 1U;
            }
        }
    }
    if(!owned) return 0U;
    if(!gm_valid || current_gm_epoch!=gm_epoch) {
        gimbal_stop();finish(VISUAL_Y_GIMBAL_LOST);return 1U;
    }
    if(need_arm) {
        need_arm=0U;gimbal_goto_angle(CPI_GM6020_INITIAL_ANGLE_DEG);
    }
    *voltage=gimbal_update(gm.rotor_angle,gm.rotor_speed);
    if(!active()) { motor_stop();return 1U; } /* Retry STOP; never automatically resume Y. */
    g_visual_y.elapsed_ms=(uint32_t)(now-started);g_visual_y.dy=target.dy;
    if(!allow_start) { finish(VISUAL_Y_BUSY);return 1U; }
    if(g_chassis_can_tx_drop_count!=can_errors || g_6020_tx_drop_count!=gimbal_can_errors ||
       motor_error_count!=drive_errors) {
        finish(VISUAL_Y_CAN_ERROR);return 1U;
    }
    vision_pause=(uint8_t)(!target_ok(&target) || target.color!=binding.color);
    if((vision_pause && !(continuous && g_visual_y_supervised)) ||
       (target.valid && (target.task_generation!=binding.task_generation || target.task!=binding.task)) ||
       !pi_link_heartbeat_online() || g_pi_rx_errors!=pi_errors) {
        finish(VISUAL_Y_TARGET_LOST);return 1U;
    }
    if(!(continuous && g_visual_y_supervised) && g_visual_y.elapsed_ms>=CPI_VISUAL_Y_TIMEOUT_MS) {
        finish(VISUAL_Y_TIMEOUT);return 1U;
    }
    /* Alternate XY queries across Task06 cycles. Never burst to catch up.
     * Standalone Y only reads position. Competition owns its own polling. */
    reserved=step.reserve;step.reserve=0U;
    if(!reserved && !(continuous && CPI_COMPETITION_ENABLE) &&
       (uint32_t)(now-poll_at)>=(continuous ? CPI_VISUAL_Y_POLL_MS/2U : CPI_VISUAL_Y_POLL_MS)) {
        poll_at=now;
        vTaskSuspendAll();
        /* One read per slot. For a stationary KEY drive, interleave a read-only
         * status query without skipping either pending feedback request. */
        if(continuous && g_visual_y_supervised && motor_valid && motor_enabled &&
           g_visual_y.motor_rpm!=0.0f && speed.rpm==0.0f && now-flags_query_at>=500U) {
            flags_query_at=now;g_visual_y.flags_queries++;
            X_V2_Read_Sys_Params(6U,S_FLAG);
        } else {
            if(poll_velocity) {
                g_visual_y.vel_polls++;
                X_V2_Read_Sys_Params(6U,S_VEL);
            } else {
                g_visual_y.polls++;
                X_V2_Read_Sys_Params(6U,S_CPOS);
            }
            if(continuous) poll_velocity^=1U;
        }
        (void)xTaskResumeAll();
    }
    if(motor_valid) {
        if(!have_position) {
            have_position=1U;motor_epoch=epoch;speed_epoch=speed.epoch;last_position=pos;last_position_frame=frames;
            if(!origin_set) { origin=pos;origin_set=1U; }
        } else if(epoch!=motor_epoch || (continuous && speed.epoch!=speed_epoch)) { finish(VISUAL_Y_MOTOR_LOST);return 1U; }
        if(frames!=last_position_frame) {
            g_visual_y.motor_total_deg+=fabsf(pos-last_position);
            last_position=pos;last_position_frame=frames;
        }
        g_visual_y.motor_offset_deg=pos-origin;
        if(continuous && y_ref.valid) g_visual_y.relative_deg=id6_relative_deg(&y_ref,pos);
        if(fabsf(pos-origin)>=CPI_VISUAL_Y_TRAVEL_DEG ||
           g_visual_y.motor_total_deg>=CPI_VISUAL_Y_TOTAL_DEG) {
            finish(VISUAL_Y_TRAVEL_LIMIT);return 1U;
        }
    } else {
        g_visual_y.hold_ready=0U;motor_stop();hold_settling=0U;
        if(have_position || g_visual_y.elapsed_ms>=CPI_VISUAL_Y_FEEDBACK_WAIT_MS) finish(VISUAL_Y_MOTOR_LOST);
        return 1U;
    }
    if(key_position_mode && g_visual_y.step_deg!=0.0f && !check_step_range(pos)) return 1U;
    reached=gimbal_is_target_reached(gm.rotor_angle,gm.rotor_speed);
    if(continuous && (vision_pause || !reached || !g_visual_y_motion_gate || stopping)) {
        aligned_settling=0U;
        if(g_visual_y.y_busy && !stopping) {
            motor_stop();stop_at=HAL_GetTick();stopping=1U;
        }
        if(stopping && (int32_t)(speed.vel_at-stop_at)>0 && fabsf(speed.rpm)<=2.0f) {
            stopping=g_visual_y.y_busy=0U;
            if(!y_ref.valid) motor_enabled=0U;
        }
    }
    if(!reached) {
        g_visual_y.hold_ready=0U;motor_stop();hold_settling=aligned_settling=0U;g_visual_y.state=VISUAL_Y_WAIT_HOLD;
        return 1U;
    }
    if(!hold_settling) { hold_settling=1U;hold_at=now; }
    if((uint32_t)(now-hold_at)<200U) { motor_stop();return 1U; }
    g_visual_y.hold_ready=1U;
    g_visual_y.state=VISUAL_Y_ALIGNING;
    if(vision_pause) return 1U;
    if(continuous && !id6_visual_ready(pos,&speed)) return 1U;
    if(target.dy>-CPI_VISUAL_Y_DEADBAND_PX && target.dy<CPI_VISUAL_Y_DEADBAND_PX) {
        motor_stop();
        if(continuous && fabsf(speed.rpm)>2.0f) { aligned_settling=0U;return 1U; }
        if(!aligned_settling) { aligned_settling=1U;align_at=now;align_frames=target.seq; }
        if((uint32_t)(now-align_at)>=200U && target.seq!=(uint16_t)align_frames) {
            step.before_px=0U;
            if(continuous) g_visual_y.state=VISUAL_Y_REACHED;
            else finish(VISUAL_Y_REACHED);
        }
    } else {
        /* Use the same signed motor command for both the travel guard and CAN. */
        float rpm=id6_command_sign*CPI_VISUAL_Y_KP_RPM_PX*(float)target.dy;
        float offset=pos-origin;
        aligned_settling=0U;
        if((rpm>0 && offset>=CPI_VISUAL_Y_TRAVEL_DEG-CPI_VISUAL_Y_STOP_MARGIN_DEG) ||
           (rpm<0 && offset<=-CPI_VISUAL_Y_TRAVEL_DEG+CPI_VISUAL_Y_STOP_MARGIN_DEG)) {
            finish(VISUAL_Y_TRAVEL_LIMIT);return 1U;
        }
        if(rpm>CPI_VISUAL_Y_MAX_RPM) rpm=CPI_VISUAL_Y_MAX_RPM;
        if(rpm<-CPI_VISUAL_Y_MAX_RPM) rpm=-CPI_VISUAL_Y_MAX_RPM;
        if(key_position_mode) {
            key_position_step(now,pos,&speed,&target,rpm,reserved);
            return 1U;
        }
        /* Vendor X_V2 functions use shared static command buffers. Prevent
         * task preemption during encoding/send, but keep IRQs/ticks running so
         * the existing bounded CAN waits cannot deadlock. */
        vTaskSuspendAll();
        if(!motor_enabled) { X_V2_En_Control(6U,true,false);motor_enabled=1U; }
        X_V2_Vel_Control(6U,rpm>0?0U:1U,CPI_VISUAL_Y_ACC_RPMPS,fabsf(rpm),false);
        (void)xTaskResumeAll();
        g_visual_y.motor_rpm=rpm;
    }
    return 1U;
}
