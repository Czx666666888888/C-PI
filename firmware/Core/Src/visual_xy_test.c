#include "visual_xy_test.h"
#include "visual_y_align.h"
#include "robot_control_config.h"
#include "ops_navigation.h"
#include "pi_link.h"
#include "bsp_can.h"
#include "stm32f4xx_hal.h"
#include <stdio.h>
#include <stdlib.h>

volatile visual_xy_debug_t g_visual_xy;
volatile uint32_t g_visual_xy_stop;
static uint32_t armed_at, started, pose_at, pose_frames, settled_at;
static uint16_t hold_seq;
static uint8_t use_requested_yaw;
static float requested_yaw;
static uint8_t task_requested, pose_settling, settling, raw_pickup;
static pi_target_t binding;
static uint32_t loss_at, last_publication, bound_rx_errors;
static uint8_t enabled,xy_task;
static uint32_t runtime_id;
static uint8_t chassis_xy(void) {
    return g_visual_xy.runtime_request || (CPI_VISUAL_XY_TEST && CPI_KEY_CHASSIS_XY);
}
static uint8_t running(void) {
    return (uint8_t)(g_visual_xy.state==VISUAL_XY_WAIT_HOLD || g_visual_xy.state==VISUAL_XY_RUNNING);
}
static void latch_pi_fault(visual_xy_pi_fault_t fault, const pi_task_info_t *task) {
    if(g_visual_xy.pi_fault!=VISUAL_XY_PI_OK) return;
    g_visual_xy.pi_state=task->state;g_visual_xy.pi_ack_status=task->ack_status;
    g_visual_xy.pi_requested_task=task->requested_task;g_visual_xy.pi_request_seq=task->request_seq;
    g_visual_xy.pi_fault=(uint8_t)fault; /* Publish after the immutable snapshot. */
}
uint8_t visual_xy_test_format_pi_fault(char rows[4][22]) {
    uint8_t fault=g_visual_xy.pi_fault;
    if(!chassis_xy() && g_visual_xy.state==VISUAL_XY_FAULT &&
       (g_visual_xy.reason==100U+VISUAL_Y_MOTOR_LOST || g_visual_xy.reason==100U+VISUAL_Y_CAN_ERROR)) {
        snprintf(rows[0],22,"Q:%lu/%lu %lums",(unsigned long)g_visual_y.polls,
                 (unsigned long)g_visual_y.vel_polls,(unsigned long)g_visual_y.elapsed_ms);
        snprintf(rows[1],22,"RX:%lu BAD:%lu",(unsigned long)g_visual_y.rx6,(unsigned long)g_visual_y.bad6);
        if(g_visual_y.pos6) snprintf(rows[2],22,"POS:%lu AGE:%lu",(unsigned long)g_visual_y.pos6,
                                   (unsigned long)g_visual_y.pos_age_ms);
        else snprintf(rows[2],22,"POS:0 AGE:--");
        if(g_visual_y.vel6) snprintf(rows[3],22,"VEL:%lu AGE:%lu",(unsigned long)g_visual_y.vel6,
                                   (unsigned long)g_visual_y.vel_age_ms);
        else snprintf(rows[3],22,"VEL:0 R35:%lu",(unsigned long)g_visual_y.raw35);
        return 1U;
    }
    if(fault==VISUAL_XY_PI_OK && g_visual_xy.loss) {
        uint8_t loss=g_visual_xy.loss;
        snprintf(rows[0],22,"%s",loss==XY_VISION_TIMEOUT?"VISION TIMEOUT":
                 loss==XY_COLOR_CHANGED?"COLOR CHANGED":loss==XY_TASK_CHANGED?"TASK CHANGED":"TARGET LOST");
        snprintf(rows[1],22,"%s %lu ms",running()?"WAIT":"STOP",(unsigned long)g_visual_xy.loss_ms);
        snprintf(rows[2],22,"GOOD %u/%u",(unsigned)g_visual_xy.recovery_frames,
                 (unsigned)CPI_VISUAL_XY_RECOVERY_FRAMES);
        snprintf(rows[3],22,"LAST dx:%+d dy:%+d",(int)g_visual_xy.dx,(int)g_visual_xy.dy);
        return 1U;
    }
    if(fault==VISUAL_XY_PI_OK) return 0U;
    snprintf(rows[0],22,"%s",fault==VISUAL_XY_PI_REJECTED?"PI REJECTED":
             fault==VISUAL_XY_PI_ACK_TIMEOUT?"ACK TIMEOUT":"COMM LOST");
    snprintf(rows[1],22,"ACK S:%u STATE:%u",(unsigned)g_visual_xy.pi_ack_status,(unsigned)g_visual_xy.pi_state);
    snprintf(rows[2],22,"REQ:%u TASK:%u",(unsigned)g_visual_xy.pi_request_seq,(unsigned)g_visual_xy.pi_requested_task);
    snprintf(rows[3],22,"FAULT LATCHED RESET");
    return 1U;
}
static void finish(visual_xy_state_t state, uint32_t reason) {
    g_visual_xy.aligned=0U;
    g_visual_y_motion_gate=0U;
    g_visual_y_supervised=0U;
    ops_nav_visual_supervise(0U,0U);
    (void)ops_nav_stop();
    if(!chassis_xy()) (void)visual_y_align_stop();
    g_visual_xy.reason=reason;g_visual_xy.state=(uint32_t)state;
}
void visual_xy_test_init(uint32_t now) {
    use_requested_yaw=0;
    enabled=CPI_VISUAL_XY_TEST;xy_task=CPI_VISUAL_XY_TASK;
    g_visual_xy.runtime_request=0;
    g_visual_xy.aligned=0U;
    armed_at=now;task_requested=pose_settling=settling=raw_pickup=0U;
    g_visual_xy.loss=g_visual_xy.recovery_frames=0U;g_visual_xy.loss_ms=0U;
    g_visual_y_supervised=0U;
    ops_nav_visual_supervise(0U,0U);
    g_visual_y_motion_gate=0U;
    g_visual_xy.x_request=g_visual_xy.y_request=0U;g_visual_xy.reason=0U;
    g_visual_xy.wait_flags=0U;g_visual_xy.hold_fault=0U;
    g_visual_xy.pi_fault=VISUAL_XY_PI_OK;g_visual_xy.pi_state=PI_TASK_IDLE;
    g_visual_xy.pi_ack_status=0xFFU;g_visual_xy.pi_requested_task=0U;g_visual_xy.pi_request_seq=0U;
    g_visual_xy.service_tick=now;g_visual_xy.elapsed_ms=0U;
    g_visual_xy.state=CPI_VISUAL_XY_TEST?VISUAL_XY_WAIT_LINK:VISUAL_XY_OFF;
}
uint32_t visual_xy_runtime_start(uint32_t now) {
    pi_task_info_t task;
    if(running() || g_visual_xy.state==VISUAL_XY_WAIT_LINK) return 0U;
    pi_link_get_task_info(&task);
    if(task.state!=PI_TASK_ACTIVE || (task.active_task!=PI_TASK_BLOCK && task.active_task!=PI_TASK_RING)) return 0U;
    visual_xy_test_init(now);xy_task=task.active_task;enabled=1U;task_requested=1U;
    g_visual_xy_stop=0U;g_visual_xy.state=VISUAL_XY_WAIT_LINK;
    if(!++runtime_id) ++runtime_id;
    g_visual_xy.runtime_request=runtime_id;
    return runtime_id;
}
uint32_t visual_xy_runtime_start_yaw(uint32_t now,float ops_yaw_deg) {
    uint32_t id=visual_xy_runtime_start(now);
    if(id) {requested_yaw=ops_yaw_deg;use_requested_yaw=1;}
    return id;
}
void visual_xy_runtime_cancel(void) {
    if(enabled && (running() || g_visual_xy.state==VISUAL_XY_WAIT_LINK)) finish(VISUAL_XY_STOPPED,0U);
    enabled=0U;
}
uint8_t visual_xy_test_y_permitted(uint32_t now) {
    return (uint8_t)(!chassis_xy() && enabled && running() &&
      (uint32_t)(now-g_visual_xy.service_tick)<CPI_VISUAL_XY_SERVICE_TIMEOUT_MS);
}
uint8_t visual_xy_test_drive_permitted(uint32_t now) {
    return (uint8_t)(enabled && g_visual_xy.state==VISUAL_XY_RUNNING &&
      !g_visual_xy.loss && g_visual_y.hold_ready && (chassis_xy() || (!g_visual_y_motion_gate && !g_visual_y.y_busy)) &&
      (uint32_t)(now-g_visual_y.service_tick)<CPI_VISUAL_XY_SERVICE_TIMEOUT_MS &&
      (uint32_t)(now-g_visual_xy.service_tick)<CPI_VISUAL_XY_SERVICE_TIMEOUT_MS);
}
/* Only the boot XY test may wait. Never use the displayed last coordinates
 * for motion. Count new filter publications, not repeated Task04 polls. */
static void update_tracking(uint32_t now, const pi_target_t *target) {
    pi_localization_t loc;
    uint8_t loss=XY_TRACK_OK;
    uint32_t packet_gap;
    uint32_t published=g_pi_filter_info.published;
    pi_link_get_localization(&loc);
    packet_gap=HAL_GetTick()-loc.last_rx_tick;
    if(!loc.received || loc.age_ms>CPI_PI_LOC_CONTROL_TIMEOUT_MS ||
       packet_gap>CPI_PI_LOC_CONTROL_TIMEOUT_MS-loc.age_ms)
        loss=XY_VISION_TIMEOUT;
    else if(binding.task==PI_TASK_BLOCK && loc.block_count && loc.blocks[0].color!=binding.color)
        loss=XY_COLOR_CHANGED;
    else if(!target->valid || target->source_type!=7U)
        loss=XY_TARGET_LOST;
    else if(target->color!=binding.color) loss=XY_COLOR_CHANGED;
    if(loss) {
        if(!g_visual_xy.loss) loss_at=now;
        g_visual_xy.loss=loss;
        g_visual_xy.recovery_frames=0U;
        last_publication=published;
    }
    if(!g_visual_xy.loss) return;
    g_visual_y_motion_gate=0U;settling=0U;g_visual_xy.aligned=0U;
    g_visual_xy.loss_ms=now-loss_at;
    /* Empty detections keep the stream alive. Heartbeats alone cannot. */
    if(packet_gap>=CPI_VISUAL_XY_STREAM_GAP_MS) {
        finish(VISUAL_XY_FAULT,8U);return;
    }
    if(!loss && published!=last_publication) {
        last_publication=published;
        if(++g_visual_xy.recovery_frames>=CPI_VISUAL_XY_RECOVERY_FRAMES) {
            g_visual_xy.loss=XY_TRACK_OK;g_visual_xy.loss_ms=0U;
        }
    }
    ops_nav_visual_supervise(g_visual_xy.x_request,g_visual_xy.loss!=0U);
}
void visual_xy_test_poll(uint32_t now, uint8_t chassis_ready) {
    pi_target_t target;
    pi_task_info_t task;
    uint8_t active=running();
    if(g_visual_xy.state==VISUAL_XY_OFF) return;
    g_visual_xy.service_tick=now;
    if(g_visual_xy_stop) { g_visual_xy_stop=0U;finish(VISUAL_XY_STOPPED,0U);return; }
    if(g_visual_xy.state!=VISUAL_XY_WAIT_LINK && !active) return;
    pi_link_get_alignment_target(&target, g_visual_xy.runtime_request || (CPI_VISUAL_XY_TEST && xy_task==PI_TASK_BLOCK));
    pi_link_get_task_info(&task);
    if(target.valid) { g_visual_xy.dx=target.dx;g_visual_xy.dy=target.dy; }
    g_visual_xy.wait_flags=(pi_link_heartbeat_online()?1U:0U) |
      ((task.state==PI_TASK_ACTIVE && task.active_task==xy_task)?2U:0U) |
      (target.valid?4U:0U) | (chassis_ready?8U:0U) | (g_ops_pose.valid?16U:0U) |
      (gm6020_get_feedback(0,0)?32U:0U) | (visual_y_align_is_ready()?64U:0U);
    if(g_visual_xy.hold_fault) { finish(VISUAL_XY_FAULT,g_visual_xy.hold_fault==4U?111U:g_visual_xy.hold_fault==3U?109U:107U);return; }
    g_visual_xy.elapsed_ms=(uint32_t)(now-(active?started:armed_at));
    if(!active) {
        uint8_t raw_ready=0U;
        if(g_visual_xy.elapsed_ms>=CPI_VISUAL_XY_ARM_TIMEOUT_MS) { finish(VISUAL_XY_TIMEOUT,1U);return; }
        if(!pi_link_heartbeat_online()) {
            if(task_requested) {
                latch_pi_fault(VISUAL_XY_PI_COMM_LOST,&task);
                finish(VISUAL_XY_FAULT,2U);
            }
            return;
        }
        if(!task_requested) {
            /* Automatic QR is disabled in this test. Submit BLOCK/RING exactly once. */
            if(!pi_link_request_task((pi_task_code_t)CPI_VISUAL_XY_TASK)) { finish(VISUAL_XY_FAULT,3U);return; }
            task_requested=1U;return;
        }
        if(task.state==PI_TASK_FAILED || task.state==PI_TASK_TIMEOUT || task.state==PI_TASK_DISCONNECTED) {
            latch_pi_fault(task.state==PI_TASK_FAILED?VISUAL_XY_PI_REJECTED:
                           task.state==PI_TASK_TIMEOUT?VISUAL_XY_PI_ACK_TIMEOUT:VISUAL_XY_PI_COMM_LOST,&task);
            finish(VISUAL_XY_FAULT,4U);return;
        }
        if(task.state!=PI_TASK_ACTIVE || task.active_task!=xy_task ||
           !target.valid || target.source_type!=7U || target.task!=xy_task ||
           target.task_generation!=task.generation) return;
        if(!chassis_ready || !g_ops_pose.valid || !gm6020_get_feedback(0,0)) { pose_settling=0U;return; }
        if(!visual_y_align_is_ready()) return;
        /* Competition already qualified OPS and continuously checks it.
         * Reuse readiness for the selected raw block or verified C ring. */
        if(g_visual_xy.runtime_request && xy_task==PI_TASK_BLOCK) {
            pi_target_t raw;
            pi_link_get_raw_target(&raw);
            if(raw.valid && raw.seq==target.seq && raw.task_generation==target.task_generation &&
               raw.color==target.color) raw_ready=1U;
        }
        if(!raw_ready && !(g_visual_xy.runtime_request && xy_task==PI_TASK_BLOCK && pi_link_stack_locked()) &&
           !(g_visual_xy.runtime_request && xy_task==PI_TASK_RING && pi_link_c_ring_locked())) {
            if(!pose_settling) { pose_settling=1U;pose_at=now;pose_frames=g_ops_pose.frames; }
            if((uint32_t)(now-pose_at)<200U || (uint32_t)(g_ops_pose.frames-pose_frames)<2U) return;
        }
        if(g_ops_goal.request_id!=g_ops_nav.ack_id || g_ops_nav.state==OPS_NAV_RUNNING ||
           g_ops_nav.state==OPS_NAV_ARMING || g_ops_nav.state==OPS_NAV_HOLDING) { finish(VISUAL_XY_FAULT,5U);return; }
        binding=target;started=now;raw_pickup=raw_ready;
        bound_rx_errors=g_pi_rx_errors;
        g_visual_y_expected_color=binding.color;
        g_visual_y_supervised=(uint8_t)(CPI_VISUAL_XY_TEST && !g_visual_xy.runtime_request);
        if(!chassis_xy()) {
            g_visual_xy.y_request=visual_y_align_start_continuous();
            if(!g_visual_xy.y_request) { finish(VISUAL_XY_FAULT,6U);return; }
        }
        g_visual_xy.state=VISUAL_XY_WAIT_HOLD;return;
    }
    if(!chassis_ready || !g_ops_pose.valid) { finish(VISUAL_XY_FAULT,7U);return; }
    if(!pi_link_heartbeat_online() || task.state==PI_TASK_DISCONNECTED || g_pi_rx_errors!=bound_rx_errors) {
        latch_pi_fault(VISUAL_XY_PI_COMM_LOST,&task);
        finish(VISUAL_XY_FAULT,8U);return;
    }
    if(task.state!=PI_TASK_ACTIVE || task.generation!=binding.task_generation || task.active_task!=binding.task ||
       (target.valid && (target.task_generation!=binding.task_generation || target.task!=binding.task))) {
        g_visual_xy.loss=XY_TASK_CHANGED;
        finish(VISUAL_XY_FAULT,8U);return;
    }
    if(g_visual_y_supervised) {
        update_tracking(now,&target);
        if(!running()) return;
    } else if(g_visual_xy.runtime_request && !target.valid &&
              ((binding.task==PI_TASK_RING && pi_link_c_ring_paused()) ||
               (binding.task==PI_TASK_BLOCK && pi_link_block_paused()))) {
        g_visual_xy.loss=XY_TARGET_LOST;g_visual_xy.aligned=0U;settling=0U;
    } else if(!target.valid || target.source_type!=7U || target.color!=binding.color) {
        finish(VISUAL_XY_FAULT,8U);return;
    } else if(g_visual_xy.runtime_request) g_visual_xy.loss=XY_TRACK_OK;
    /* The KEY test stays armed until stop/fault. Runtime jobs
     * retain their original deadline. Preparation is separately bounded. */
    if(g_visual_xy.runtime_request && g_visual_xy.elapsed_ms>=CPI_VISUAL_Y_TIMEOUT_MS) {
        finish(VISUAL_XY_TIMEOUT,9U);return;
    }
    if(!chassis_xy()) {
        if(g_visual_y_command.request_id!=g_visual_xy.y_request) { finish(VISUAL_XY_STOPPED,10U);return; }
        if(g_visual_y.ack_id!=g_visual_xy.y_request) return;
        if(g_visual_y.state!=VISUAL_Y_WAIT_HOLD && g_visual_y.state!=VISUAL_Y_ALIGNING &&
           g_visual_y.state!=VISUAL_Y_REACHED) { finish(VISUAL_XY_FAULT,100U+g_visual_y.state);return; }
    }
    if((uint32_t)(now-g_visual_y.service_tick)>=CPI_VISUAL_XY_SERVICE_TIMEOUT_MS) {
        finish(VISUAL_XY_FAULT,11U);return;
    }
    if(g_visual_xy.state==VISUAL_XY_WAIT_HOLD) {
        if(g_visual_xy.loss || !g_visual_y.hold_ready) return;
        if(!chassis_xy()) g_visual_xy.x_request=ops_nav_align_visual_continuous();
        else if(use_requested_yaw) g_visual_xy.x_request=ops_nav_align_visual_xy_yaw(requested_yaw);
        else g_visual_xy.x_request=ops_nav_align_visual_xy();
        if(!g_visual_xy.x_request) { finish(VISUAL_XY_FAULT,12U);return; }
        if(g_visual_y_supervised) ops_nav_visual_supervise(g_visual_xy.x_request,0U);
        g_visual_xy.state=VISUAL_XY_RUNNING;return;
    }
    if(g_ops_goal.request_id!=g_visual_xy.x_request) { finish(VISUAL_XY_STOPPED,13U);return; }
    if(g_ops_nav.ack_id!=g_visual_xy.x_request) return;
    if(g_ops_nav.state!=OPS_NAV_RUNNING && g_ops_nav.state!=OPS_NAV_HOLDING) {
        finish(VISUAL_XY_FAULT,200U+g_ops_nav.state);return;
    }
    if(chassis_xy()) {
        g_visual_xy.aligned=(uint8_t)(!g_visual_xy.loss && g_visual_y.hold_ready &&
                                      g_ops_nav.state==OPS_NAV_HOLDING);
        /* Raw pickup checks fresh frames after STOP and HOLD.
         * Other match actions keep the extra dwell here. */
        if(g_visual_xy.runtime_request) {
            if(!g_visual_xy.aligned || abs(target.dx)>=NAV_VISUAL_LIMIT_PX ||
               abs(target.dy)>=NAV_VISUAL_LIMIT_PX) settling=0U;
            else if(raw_pickup) finish(VISUAL_XY_REACHED,0U);
            else if(!settling) { settling=1U;settled_at=now;hold_seq=target.seq; }
            else if(now-settled_at>=200U && hold_seq!=target.seq) finish(VISUAL_XY_REACHED,0U);
        }
        return;
    }
    /* Task04 polls again after ops_nav_step, before publishing chassis output.
     * On loss of X hold, Task06 must first stop Y and report standstill. */
    if(g_visual_xy.loss) return;
    g_visual_y_motion_gate=(uint8_t)(g_ops_nav.state==OPS_NAV_HOLDING && g_visual_y.hold_ready);
    if(g_visual_y_motion_gate && g_visual_y.state==VISUAL_Y_REACHED) {
        if(!settling) { settling=1U;settled_at=now; }
        if((uint32_t)(now-settled_at)>=200U) {
            /* Keep both live controllers and their original binding, zero
             * and travel budget. Only the runtime API completes on arrival. */
            if(g_visual_y_supervised) g_visual_xy.aligned=1U;
            else finish(VISUAL_XY_REACHED,0U);
        }
    } else {
        settling=0U;
        g_visual_xy.aligned=0U;
    }
}
