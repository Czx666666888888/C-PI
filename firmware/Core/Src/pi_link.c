/* ===== 实际可调参数区：修改下面的值即可生效；保持现有初值 ===== */
#define RX_SIZE 1024U /* 接收队列容量，槽；须匹配索引类型/回绕 */
#define TARGET_TIMEOUT_MS 500U /* 旧TARGET过期时间，ms */
#define HEARTBEAT_TIMEOUT_MS 1500U /* Pi心跳失联时间，ms */
#define STATUS_INTERVAL_MS 500U /* 状态发送间隔，ms */
#define CONTROL_TIMEOUT_MS 150U /* 旧TARGET控制最大年龄，ms */
#define FILTER_WINDOW_MS 100U /* 旧TARGET滤波窗口，ms */
#define FILTER_SAMPLE_MS 10U /* 滤波采样间隔，ms */
#define FILTER_SIZE 5U /* 滤波样本数；当前子集穷举及uint8_t位图须<=8 */
#define ACK_SIZE 64U /* ACK队列容量，槽 */
#define QR_TIMEOUT_MS 2500U /* QR repeats once per second */
#define TASK_ACK_TIMEOUT_MS 1500U /* 任务ACK等待，ms */
#define KEY_DEBOUNCE_MS 30U /* 按键消抖，ms */
#define KEY_DOUBLE_CLICK_MS 450U /* 双击最大间隔，ms */
#define KEY_SHORT_PRESS_MS 500U /* 短按最大持续时间，ms */
#define PI_OLED_PAGE_MS 1000U /* OLED对象/二维码轮播间隔，ms */
#define PI_FILTER_MIN_SUPPORT 3U /* 最少共识样本数，仍须过半支持 */
/* ===== 参数区结束；以下为接口依赖和实现 ===== */

#include "pi_link.h"
#include "main.h"
#include "robot_control_config.h"
#include "pi_transport.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>
#include <stdio.h>

#define MAX_FRAME_SIZE (9U + 3U + PI_QR_TEXT_MAX)

typedef struct {
    uint32_t tick;
    uint8_t byte;
} rx_byte_t;

/* 单生产者/单消费者缓冲，保存接收时刻，任务延迟不能让旧帧重新变新。 */
static volatile rx_byte_t rx[RX_SIZE];
static volatile uint16_t rx_head, rx_tail;
static volatile uint8_t rx_fault;
static uint8_t frame[MAX_FRAME_SIZE];
static uint16_t used;
static volatile uint8_t disconnect_pending;
static uint8_t auto_qr_enabled, was_connected, task_managed;
static volatile uint8_t task_mailbox = 0xFFU;
static uint32_t task_sent_tick, task_queued_tick;
static uint8_t key_initialized, key_raw, key_stable, key_armed, key_first_click;
static uint32_t key_raw_at, key_pressed_at, key_first_release_at;
static volatile pi_qr_result_t qr_result;
static volatile pi_localization_t localization;
/* Parsing scratch is static to avoid consuming the 1KiB MAIN_Task stack. */
static pi_qr_result_t qr_scratch;
static pi_localization_t loc_scratch;
/* Last structurally valid 0x07, including duplicates/rejected sequences. */
static volatile uint32_t loc_rx_count, loc_rx_tick;
static volatile uint16_t loc_rx_age, loc_rx_seq;
typedef struct { uint16_t seq; uint32_t tick; uint8_t seen; } sequence_gate_t;
static sequence_gate_t qr_gate, loc_gate;
volatile pi_task_info_t g_pi_task_info;
volatile uint8_t g_pi_task_request = 0xFFU, g_pi_task_request_accepted;
static uint32_t frame_tick, heartbeat_tick, status_tick;
static uint8_t heartbeat_seen;
static uint16_t tx_seq;
static uint16_t ack_seq[ACK_SIZE];
static uint8_t ack_head, ack_tail;
static uint8_t status_pending;
static uint8_t status_payload[5];
static uint8_t tx_packet[64];
static uint8_t sequence_seen;
static uint16_t last_target_seq;
static uint32_t last_target_tick;
static pi_filter_config_t filter_config;
static pi_target_t samples[FILTER_SIZE];
static uint8_t sample_count,block_gap;
static uint32_t stack_empty_at;
static uint32_t sample_bucket_tick;
volatile pi_target_t g_pi_target;
volatile pi_rx_info_t g_pi_rx_info;
volatile pi_target_t g_pi_control_target;
volatile pi_filter_info_t g_pi_filter_info;
volatile uint8_t g_pi_online;
volatile uint32_t g_pi_frame_errors, g_pi_rx_errors, g_pi_tx_errors;

static uint8_t fresh(const pi_target_t *target, uint32_t now, uint32_t timeout)
{
    return target->valid == 1U && target->age_ms <= timeout &&
        (uint32_t)(now - target->last_rx_tick) <= timeout - target->age_ms;
}

static uint32_t control_timeout(const pi_target_t *target)
{
    return target->source_type==7U ? CPI_PI_LOC_CONTROL_TIMEOUT_MS : CONTROL_TIMEOUT_MS;
}

static void reset_filter(void)
{
    sample_count = block_gap = 0U;
    taskENTER_CRITICAL();
    g_pi_control_target.valid = 0U;
    g_pi_filter_info.support = 0U;
    taskEXIT_CRITICAL();
}

void pi_link_configure_filter(const pi_filter_config_t *config)
{
    reset_filter();
    g_pi_filter_info.configured = 0U;
    if (config == NULL || config->max_abs_dx == 0U || config->max_abs_dx > 32767U ||
        config->max_abs_dy == 0U || config->max_abs_dy > 32767U ||
        config->cluster_radius == 0U || config->cluster_radius > 32767U) return;
    filter_config = *config;
    g_pi_filter_info.configured = 1U;
}

static uint32_t distance(int16_t a, int16_t b)
{
    int32_t d = (int32_t)a - (int32_t)b;
    return (uint32_t)(d < 0 ? -d : d);
}

static void filter_target(const pi_target_t *target,uint8_t single_frame)
{
    uint8_t i, j, mask, best_mask = 0U, best_count = 0U, selected = 0U;
    uint32_t now = HAL_GetTick(), best_cost = 0xFFFFFFFFU;
    uint32_t timeout=control_timeout(target);
    uint32_t window=target->source_type==7U ? CPI_PI_LOC_FILTER_WINDOW_MS : FILTER_WINDOW_MS;
    uint16_t radius=target->source_type==7U ? CPI_PI_LOC_CLUSTER_RADIUS_PX : filter_config.cluster_radius;
    if (!g_pi_filter_info.configured) return;
    if (!target->valid) { reset_filter(); return; }
    if (!fresh(target, now, timeout)) {
        ++g_pi_filter_info.stale_rejects;
        reset_filter(); /* A stale newest observation must not leave old motion armed. */
        return;
    }
    if (distance(target->dx, 0) > filter_config.max_abs_dx ||
        distance(target->dy, 0) > filter_config.max_abs_dy) {
        ++g_pi_filter_info.range_rejects;
        reset_filter();
        return;
    }
    /* Raw pickup and C ring alignment use the latest accepted frame.
     * Selection, age and coordinate limits still precede publication. */
    if (single_frame) {
        sample_count=block_gap=0U;
        g_pi_filter_info.support=1U;
        g_pi_control_target=*target; /* caller holds the selector critical section */
        ++g_pi_filter_info.published;
        return;
    }
    if (sample_count && (samples[sample_count - 1U].color != target->color ||
        samples[sample_count - 1U].source_type != target->source_type ||
        samples[sample_count - 1U].task != target->task ||
        samples[sample_count - 1U].task_generation != target->task_generation)) reset_filter();
    /* Keep only recent observations, independent of task/USB packet boundaries. */
    for (i = 0U, j = 0U; i < sample_count; ++i) {
        if ((uint32_t)(target->last_rx_tick - samples[i].last_rx_tick) <= window &&
            fresh(&samples[i], samples[i].last_rx_tick, timeout)) samples[j++] = samples[i];
    }
    sample_count = j;
    if (!sample_count || (uint32_t)(target->last_rx_tick - sample_bucket_tick) >= FILTER_SAMPLE_MS) {
        if (sample_count == FILTER_SIZE) {
            memmove(samples, samples + 1, sizeof(samples[0]) * (FILTER_SIZE - 1U));
            --sample_count;
        }
        sample_bucket_tick = target->last_rx_tick;
        samples[sample_count++] = *target;
    } else {
        samples[sample_count - 1U] = *target;
    }
    /* Exhaustively choose the largest mutually consistent subset (at most 31).
     * Pairwise gating avoids joining two separate clusters through a middle point. */
    for (mask = 1U; mask < (1U << sample_count); ++mask) {
        uint8_t count = 0U, ok = 1U;
        for (i = 0U; i < sample_count && ok; ++i) {
            if (!(mask & (1U << i))) continue;
            ++count;
            for (j = 0U; j < i; ++j) {
                if ((mask & (1U << j)) &&
                    (distance(samples[i].dx, samples[j].dx) > radius ||
                     distance(samples[i].dy, samples[j].dy) > radius)) {
                    ok = 0U; break;
                }
            }
        }
        if (ok && count >= best_count) { best_count = count; best_mask = mask; }
    }
    g_pi_filter_info.support = best_count;
    if (best_count < PI_FILTER_MIN_SUPPORT || best_count * 2U <= sample_count) {
        ++g_pi_filter_info.consensus_rejects;
        taskENTER_CRITICAL();
        g_pi_control_target.valid = 0U;
        taskEXIT_CRITICAL();
        return;
    }
    /* An isolated newest outlier must not refresh an old target's lifetime. */
    if (!(best_mask & (1U << (sample_count - 1U)))) {
        ++g_pi_filter_info.consensus_rejects;
        return;
    }
    for (i = 0U; i < sample_count; ++i) {
        uint32_t cost = 0U;
        if (!(best_mask & (1U << i))) continue;
        /* Historical samples may support consensus after ageing out, but only
         * a still-fresh real observation may become the control command. */
        if (!fresh(&samples[i], now, timeout)) continue;
        for (j = 0U; j < sample_count; ++j) {
            if (best_mask & (1U << j)) cost += distance(samples[i].dx, samples[j].dx) +
                                                    distance(samples[i].dy, samples[j].dy);
        }
        if (cost <= best_cost) { best_cost = cost; selected = i; }
    }
    taskENTER_CRITICAL();
    /* Preserve one real observation's coordinate pair AND its original age. */
    /* After an empty frame, older points may support consensus but cannot
     * supply the first position used to restart motion. */
    g_pi_control_target = block_gap ? *target : samples[selected];
    block_gap=0U;
    ++g_pi_filter_info.published;
    taskEXIT_CRITICAL();
}

void pi_link_get_control_target(pi_target_t *target)
{
    uint8_t fault;
    taskENTER_CRITICAL();
    *target = g_pi_control_target;
    fault = rx_fault;
    taskEXIT_CRITICAL();
    if (fault || !pi_link_heartbeat_online() || task_mailbox != 0xFFU || (task_managed &&
        (g_pi_task_info.state != PI_TASK_ACTIVE || !g_pi_task_info.active_known ||
         (g_pi_task_info.active_task != PI_TASK_BLOCK && g_pi_task_info.active_task != PI_TASK_RING) ||
         target->source_type != 7U || target->task != g_pi_task_info.active_task ||
         target->task_generation != g_pi_task_info.generation)) ||
        !fresh(target, HAL_GetTick(), control_timeout(target))) target->valid = 0U;
}

void pi_link_enable_auto_qr(void) { auto_qr_enabled = 1U; }

uint8_t pi_link_request_task(pi_task_code_t task)
{
    uint8_t accepted = 0U;
    if ((unsigned)task > PI_TASK_RING) return 0U;
    taskENTER_CRITICAL();
    if (task == PI_TASK_STOP || (task_mailbox == 0xFFU &&
        g_pi_task_info.state != PI_TASK_QUEUED && g_pi_task_info.state != PI_TASK_WAIT_ACK)) {
        task_mailbox = (uint8_t)task;
        task_managed = 1U;
        accepted = 1U;
    }
    taskEXIT_CRITICAL();
    return accepted;
}

void pi_link_get_task_info(pi_task_info_t *info)
{
    taskENTER_CRITICAL();
    *info = g_pi_task_info;
    /* XY may poll twice before MAIN_Task runs. The pending command owns
       this snapshot, even if the previous session ended disconnected. */
    if (task_mailbox != 0xFFU) {
        info->state = PI_TASK_QUEUED;
        info->requested_task = task_mailbox;
        info->active_known = 0U;
        info->ack_status = 0xFFU;
        info->request_seq = 0U;
    }
    taskEXIT_CRITICAL();
}

void pi_link_key_init(uint8_t pressed, uint32_t now)
{
    key_initialized=1U;
    key_raw=key_stable=pressed?1U:0U;
    key_raw_at=key_pressed_at=key_first_release_at=now;
    key_armed=key_first_click=0U; /* require a debounced release before first click */
}

uint8_t pi_link_key_poll(uint8_t pressed, uint32_t now)
{
    pi_task_info_t info;
    uint8_t base;
    pressed=pressed?1U:0U;
    if (!key_initialized) { pi_link_key_init(pressed,now); return 0U; }
    if (pressed!=key_raw) { key_raw=pressed; key_raw_at=now; }
    pi_link_get_task_info(&info);
    /* Do not defer gestures across reconnects or across a pending task switch. */
    if (!PI_Transport_IsReady() || rx_fault || task_mailbox!=0xFFU ||
        info.state==PI_TASK_QUEUED || info.state==PI_TASK_WAIT_ACK || info.state==PI_TASK_DISCONNECTED) {
        key_stable=key_raw;
        key_armed=key_first_click=0U;
        return 0U;
    }
    if ((uint32_t)(now-key_raw_at)<KEY_DEBOUNCE_MS) return 0U;
    if (!key_armed) {
        key_stable=key_raw;
        if (!key_stable) key_armed=1U;
        return 0U;
    }
    if (key_first_click && (uint32_t)(now-key_first_release_at)>KEY_DOUBLE_CLICK_MS)
        key_first_click=0U;
    if (key_stable==key_raw) return 0U;
    key_stable=key_raw;
    if (key_stable) { key_pressed_at=now; return 0U; }
    if ((uint32_t)(now-key_pressed_at)>KEY_SHORT_PRESS_MS) {
        key_first_click=0U;
        return 0U;
    }
    if (!key_first_click) {
        key_first_click=1U; key_first_release_at=now;
        return 0U;
    }
    key_first_click=0U;
    key_armed=0U;
    /* After failure/timeout, continue from the requested task so a disabled
     * task cannot trap the key cycle. An ACTIVE task uses the confirmed value. */
    base=(info.state==PI_TASK_ACTIVE && info.active_known)?info.active_task:info.requested_task;
    return pi_link_request_task((pi_task_code_t)((base+1U)%4U));
}

static void clear_results(uint8_t clear_qr)
{
    reset_filter();
    taskENTER_CRITICAL();
    memset((void *)&localization, 0, sizeof(localization));
    memset((void *)&g_pi_target, 0, sizeof(g_pi_target));
    if (clear_qr) memset((void *)&qr_result, 0, sizeof(qr_result));
    taskEXIT_CRITICAL();
}

static uint8_t result_allowed(uint8_t type)
{
    if (!task_managed) return 1U; /* passive protocol diagnostics before first command */
    if (task_mailbox != 0xFFU || g_pi_task_info.state != PI_TASK_ACTIVE ||
        !g_pi_task_info.active_known) return 0U;
    if (type == 6U) return g_pi_task_info.active_task == PI_TASK_QR;
    if (type == 2U) return g_pi_task_info.active_task == PI_TASK_BLOCK;
    return g_pi_task_info.active_task == PI_TASK_BLOCK || g_pi_task_info.active_task == PI_TASK_RING;
}

void pi_link_get_qr(pi_qr_result_t *result)
{
    uint8_t fault;
    taskENTER_CRITICAL(); *result = qr_result; fault = rx_fault; taskEXIT_CRITICAL();
    if (fault || (!result->saved && (result->age_ms > QR_TIMEOUT_MS ||
        (uint32_t)(HAL_GetTick() - result->last_rx_tick) > QR_TIMEOUT_MS - result->age_ms))) {
        result->valid = 0U;
    }
    if (!result->valid) { result->length = 0U; memset(result->text, 0, sizeof(result->text)); }
}

void pi_link_get_localization(pi_localization_t *result)
{
    uint8_t fault;
    taskENTER_CRITICAL(); *result = localization; fault = rx_fault; taskEXIT_CRITICAL();
    if (fault || !result_allowed(7U) || result->age_ms > TARGET_TIMEOUT_MS ||
        (uint32_t)(HAL_GetTick() - result->last_rx_tick) > TARGET_TIMEOUT_MS - result->age_ms) {
        result->valid = 0U;
    }
    if (!result->valid) {
        result->block_count = result->ring_count = result->ring_ids = 0U;
        memset(result->blocks, 0, sizeof(result->blocks));
        memset(result->rings, 0, sizeof(result->rings));
    }
}

static uint16_t get16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static void put16(uint8_t *p, uint16_t value)
{
    p[0] = (uint8_t)value;
    p[1] = (uint8_t)(value >> 8);
}

static uint16_t crc16(const uint8_t *data, uint16_t length)
{
    uint16_t crc = 0xFFFFU;
    uint16_t i;
    uint8_t bit;
    for (i = 0U; i < length; ++i) {
        crc ^= (uint16_t)data[i] << 8;
        for (bit = 0U; bit < 8U; ++bit) {
            crc = (uint16_t)((crc << 1) ^ ((crc & 0x8000U) ? 0x1021U : 0U));
        }
    }
    return crc;
}

void pi_link_rx_byte_isr(uint8_t byte)
{
    uint16_t next = (uint16_t)((rx_head + 1U) % RX_SIZE);
    if (next == rx_tail) {
        pi_link_rx_error_isr();
        return;
    }
    rx[rx_head].byte = byte;
    rx[rx_head].tick = HAL_GetTick();
    __DMB();
    rx_head = next;
}

void pi_link_rx_error_isr(void)
{
    rx_fault = 1U;
    ++g_pi_rx_errors;
}

void pi_link_disconnect_isr(void)
{
    disconnect_pending = 1U;
    pi_link_rx_error_isr();
}

static uint8_t pop_byte(rx_byte_t *item)
{
    uint8_t ok = 0U;
    taskENTER_CRITICAL();
    if (rx_fault) {
        /* 丢字节/串口错误后清掉残帧，不用错误前的旧目标继续抓取。 */
        rx_tail = rx_head;
        rx_fault = 0U;
        used = 0U;
        g_pi_target.valid = 0U;
        g_pi_control_target.valid = 0U;
        g_pi_filter_info.support = 0U;
        sample_count = 0U;
        sequence_seen = 0U;
        ack_tail = ack_head;
        status_pending = 0U;
        memset((void *)&localization, 0, sizeof(localization));
        memset((void *)&qr_result, 0, sizeof(qr_result));
        qr_gate.seen = loc_gate.seen = 0U;
        if (disconnect_pending) {
            disconnect_pending = 0U;
            task_mailbox = 0xFFU;
            g_pi_task_request = 0xFFU;
            g_pi_task_info.state = PI_TASK_DISCONNECTED;
            g_pi_task_info.active_known = 0U;
            was_connected = 0U;
        }
    }
    if (rx_tail != rx_head) {
        item->byte = rx[rx_tail].byte;
        item->tick = rx[rx_tail].tick;
        rx_tail = (uint16_t)((rx_tail + 1U) % RX_SIZE);
        ok = 1U;
    }
    taskEXIT_CRITICAL();
    return ok;
}

void pi_link_get_target(pi_target_t *target)
{
    uint32_t now;
    uint8_t fault;
    taskENTER_CRITICAL();
    *target = g_pi_target;
    fault = rx_fault;
    taskEXIT_CRITICAL();
    now = HAL_GetTick();
    if (fault || target->valid != 1U || target->age_ms > TARGET_TIMEOUT_MS ||
        (uint32_t)(now - target->last_rx_tick) > TARGET_TIMEOUT_MS - target->age_ms) {
        target->valid = 0U;
    }
}

void pi_link_get_rx_info(pi_rx_info_t *info)
{
    taskENTER_CRITICAL();
    *info = g_pi_rx_info;
    taskEXIT_CRITICAL();
}

uint32_t pi_link_heartbeat_age_ms(void)
{
    return heartbeat_seen ? HAL_GetTick()-heartbeat_tick : UINT32_MAX;
}
uint8_t pi_link_heartbeat_online(void)
{
    return heartbeat_seen && (uint32_t)(HAL_GetTick() - heartbeat_tick) < HEARTBEAT_TIMEOUT_MS;
}

static uint8_t build_frame(uint8_t *data, uint8_t type, const uint8_t *payload,
                           uint8_t length, uint16_t seq)
{
    data[0] = 0xA5U; data[1] = 0x5AU; data[2] = 1U; data[3] = type;
    put16(&data[4], seq);
    data[6] = length;
    memcpy(&data[7], payload, length);
    put16(&data[7U + length], crc16(data, (uint8_t)(7U + length)));
    return (uint8_t)(9U + length);
}

static void queue_ack(uint16_t seq)
{
    uint8_t next = (uint8_t)((ack_head + 1U) % ACK_SIZE);
    if (next == ack_tail) { ++g_pi_filter_info.ack_drops; ++g_pi_tx_errors; return; }
    ack_seq[ack_head] = seq;
    ack_head = next;
}

static void flush_tx(void)
{
    uint8_t tail = ack_tail, length = 0U, ack[3];
    uint16_t seq = tx_seq;
    int result;
    uint8_t send_task = g_pi_task_info.state == PI_TASK_QUEUED;
    uint8_t task_code = g_pi_task_info.requested_task;
    if (send_task) length = build_frame(tx_packet, 5U, &task_code, 1U, seq++);
    if (status_pending) length += build_frame(tx_packet + length, 4U, status_payload, 5U, seq++);
    while (tail != ack_head && length + 12U <= sizeof(tx_packet)) {
        put16(ack, ack_seq[tail]); ack[2] = 0U; /* receipt ACK, not motion approval */
        length += build_frame(tx_packet + length, 3U, ack, 3U, seq++);
        tail = (uint8_t)((tail + 1U) % ACK_SIZE);
    }
    if (!length) return;
    result = PI_Transport_TrySend(tx_packet, length);
    if (result == 0) {
        if (send_task) {
            g_pi_task_info.request_seq = tx_seq; /* task is the first frame in this packet */
            task_sent_tick = HAL_GetTick();
            g_pi_task_info.state = PI_TASK_WAIT_ACK;
        }
        ack_tail = tail; tx_seq = seq; status_pending = 0U;
    }
    else if (result != 2) {
        ++g_pi_tx_errors;
        g_pi_filter_info.ack_drops += (uint8_t)((ack_head + ACK_SIZE - ack_tail) % ACK_SIZE);
        ack_tail = ack_head;
        status_pending = 0U;
    }
}

static void service_tasks(void)
{
    uint8_t connected = PI_Transport_IsReady() && pi_link_heartbeat_online(), requested;
    uint32_t now = HAL_GetTick();
    if (!connected) {
        if (was_connected) {
            clear_results(1U);
            g_pi_task_info.state = PI_TASK_DISCONNECTED;
            g_pi_task_info.active_known = 0U;
            task_mailbox = 0xFFU;
        }
        was_connected = 0U;
        return;
    }
    if (!was_connected) {
        was_connected = 1U;
        if (auto_qr_enabled && task_mailbox == 0xFFU) (void)pi_link_request_task(PI_TASK_QR);
    }
    if (g_pi_task_request != 0xFFU) {
        requested = g_pi_task_request;
        g_pi_task_request = 0xFFU;
        g_pi_task_request_accepted = pi_link_request_task((pi_task_code_t)requested);
    }
    /* Atomically replace the mailbox with its queued task before readers
       can observe an empty mailbox and the previous task's terminal state. */
    taskENTER_CRITICAL();
    requested = task_mailbox;
    if (requested != 0xFFU) {
        task_mailbox = 0xFFU;
        g_pi_task_info.request_seq = 0U;
        g_pi_task_info.requested_task = requested;
        g_pi_task_info.active_known = 0U;
        g_pi_task_info.ack_status = 0xFFU;
        g_pi_task_info.state = PI_TASK_QUEUED;
        ++g_pi_task_info.generation;
        if (!g_pi_task_info.generation) ++g_pi_task_info.generation;
        task_queued_tick = now;
    }
    taskEXIT_CRITICAL();
    if (requested != 0xFFU) clear_results(requested == PI_TASK_QR);
    if ((g_pi_task_info.state == PI_TASK_WAIT_ACK && (uint32_t)(now - task_sent_tick) >= TASK_ACK_TIMEOUT_MS) ||
        (g_pi_task_info.state == PI_TASK_QUEUED && (uint32_t)(now - task_queued_tick) >= TASK_ACK_TIMEOUT_MS)) {
        g_pi_task_info.state = PI_TASK_TIMEOUT;
        g_pi_task_info.active_known = 0U;
        clear_results(1U);
    }
}

static void mark_rx(uint8_t type, uint16_t seq)
{
    taskENTER_CRITICAL();
    g_pi_rx_info.last_type = type; g_pi_rx_info.last_seq = seq; ++g_pi_rx_info.frame_count;
    taskEXIT_CRITICAL();
}

static uint8_t sequence_ok(sequence_gate_t *gate, uint16_t seq)
{
    uint16_t delta = (uint16_t)(seq - gate->seq);
    if (gate->seen && (uint32_t)(frame_tick - gate->tick) < HEARTBEAT_TIMEOUT_MS &&
        (delta == 0U || delta >= 0x8000U)) {
        gate->tick = frame_tick; ++g_pi_filter_info.sequence_rejects; return 0U;
    }
    gate->seq = seq; gate->tick = frame_tick; gate->seen = 1U;
    return 1U;
}

/* Validate complete UTF-8, including overlong encodings/surrogates. */
static uint8_t utf8_next(const uint8_t *text, uint16_t length, uint16_t *at, uint32_t *cp)
{
    uint8_t first, n, i;
    uint32_t minimum;
    if (*at >= length) return 0U;
    first = text[(*at)++];
    if (first < 0x80U) { *cp = first; return 1U; }
    if (first >= 0xC2U && first <= 0xDFU) { n=1U; *cp=first & 0x1FU; minimum=0x80U; }
    else if (first >= 0xE0U && first <= 0xEFU) { n=2U; *cp=first & 0x0FU; minimum=0x800U; }
    else if (first >= 0xF0U && first <= 0xF4U) { n=3U; *cp=first & 7U; minimum=0x10000U; }
    else return 0U;
    if ((uint16_t)(*at+n) > length) return 0U;
    for (i=0U; i<n; ++i) {
        uint8_t byte=text[(*at)++];
        if ((byte & 0xC0U) != 0x80U) return 0U;
        *cp=(*cp << 6) | (byte & 0x3FU);
    }
    return *cp>=minimum && *cp<=0x10FFFFU && !(*cp>=0xD800U && *cp<=0xDFFFU);
}

static pi_selection_t competition_selection,competition_hand;
static pi_target_t raw_latest;
void pi_link_get_raw_target(pi_target_t *target) {
    uint8_t fault;
    taskENTER_CRITICAL();
    *target=raw_latest;
    fault=rx_fault || competition_selection.enabled!=PI_SELECT_RAW ||
          task_mailbox!=0xFFU || g_pi_task_info.state!=PI_TASK_ACTIVE ||
          g_pi_task_info.active_task!=PI_TASK_BLOCK ||
          target->task_generation!=g_pi_task_info.generation;
    taskEXIT_CRITICAL();
    if(fault || !pi_link_heartbeat_online() ||
       !fresh(target,HAL_GetTick(),CPI_PI_LOC_CONTROL_TIMEOUT_MS)) target->valid=0;
}
static uint8_t competition_locked, competition_lost;
/* Retain the last C observation across a mission stop for the fault page. */
static pi_c_ring_debug_t c_view;
/* Called inside the selector critical section. Empty frames clear the drive
 * target immediately. Only the previous centre survives for reacquisition. */
static void c_ring_lost(const char *reason) {
    competition_lost=c_view.lost=1U;
    c_view.empty=c_view.locked=c_view.has_point=0U;
    c_view.last_loss=c_view.reason=reason;
}
static void expire_ring_gap(void) {
    if(competition_selection.enabled==PI_SELECT_C_RING && c_view.empty &&
       HAL_GetTick()-c_view.empty_at>PI_C_RING_EMPTY_MS) c_ring_lost("EMPTY TIMEOUT");
}
uint8_t pi_link_c_ring_paused(void) {
    uint8_t paused;
    taskENTER_CRITICAL();
    expire_ring_gap();
    paused=(uint8_t)(competition_selection.enabled==PI_SELECT_C_RING && competition_locked &&
                     !competition_lost && c_view.empty);
    taskEXIT_CRITICAL();
    return paused;
}
void pi_link_get_c_ring_debug(pi_c_ring_debug_t *out) {
    taskENTER_CRITICAL();
    expire_ring_gap();
    *out=c_view;
    taskEXIT_CRITICAL();
}
uint8_t pi_link_c_ring_locked(void) {
    uint8_t locked;
    taskENTER_CRITICAL();
    expire_ring_gap();
    locked=(uint8_t)(competition_selection.enabled==PI_SELECT_C_RING && competition_locked && !competition_lost);
    taskEXIT_CRITICAL();
    return locked;
}
uint8_t pi_link_raw_lock_lost(void) {
    uint8_t lost;
    taskENTER_CRITICAL();
    lost=(uint8_t)(competition_selection.enabled==PI_SELECT_RAW && competition_lost);
    taskEXIT_CRITICAL();
    return lost;
}
uint8_t pi_link_rearm_empty_raw(const pi_target_t *sample) {
    uint8_t ok;
    if(!pi_link_heartbeat_online()) return 0;
    taskENTER_CRITICAL();
    /* Do not clear a newer lock, a colour mismatch or an ambiguous selection. */
    ok=(uint8_t)(!rx_fault && task_mailbox==0xFFU && competition_selection.enabled==PI_SELECT_RAW &&
        g_pi_task_info.state==PI_TASK_ACTIVE && g_pi_task_info.active_task==PI_TASK_BLOCK &&
        sample->task_generation==g_pi_task_info.generation && !raw_latest.valid &&
        sample->seq==raw_latest.seq && sample->last_rx_tick==raw_latest.last_rx_tick &&
        localization.valid && !localization.block_count && !localization.ring_count &&
        localization.seq==sample->seq && localization.last_rx_tick==sample->last_rx_tick &&
        HAL_GetTick()-sample->last_rx_tick+sample->age_ms<=CPI_PI_LOC_CONTROL_TIMEOUT_MS);
    if(ok) competition_locked=competition_lost=0U;
    taskEXIT_CRITICAL();
    return ok;
}
static int16_t competition_dx, competition_dy;
static uint8_t ring_slot,ring_empty;
static uint8_t reverse_ring_order;
static uint16_t ring_radius;
static uint8_t within_ring_lock(const pi_ring_t *r) {
    int32_t dx=r->dx-competition_dx,dy=r->dy-competition_dy;
    return (uint8_t)(dx*dx+dy*dy<=(int64_t)ring_radius*ring_radius);
}
void pi_link_select_block(const pi_selection_t *selection) {
    pi_link_select_station(selection,NULL);
}
void pi_link_select_station(const pi_selection_t *selection,const pi_selection_t *hand) {
    taskENTER_CRITICAL();
    ring_empty=0;raw_latest.valid=0;
    if(hand) competition_hand=*hand;else competition_hand.enabled=0U;
    competition_selection=*selection;competition_locked=competition_lost=0U;
    reset_filter();
    taskEXIT_CRITICAL();
}
void pi_link_select_ring(const pi_selection_t *selection,uint8_t slot,uint8_t empty_mask) {
    taskENTER_CRITICAL();
    competition_selection=*selection;
    competition_selection.color=0;
    competition_hand.enabled=competition_locked=competition_lost=0;
    /* Share the numbered-ring tracker. Keep IDs and inventory in map order. */
    reverse_ring_order=selection->enabled==PI_SELECT_T_RING;
    if(reverse_ring_order) competition_selection.enabled=PI_SELECT_C_RING;
    if(competition_selection.enabled==PI_SELECT_C_RING) {
        const char *last=c_view.slot==slot?c_view.last_loss:NULL;
        memset(&c_view,0,sizeof(c_view));c_view.last_loss=last;
        c_view.slot=slot;c_view.reason="WAIT FRAME";
    }
    ring_slot=slot;ring_empty=empty_mask;ring_radius=selection->continuity_px;
    reset_filter();
    taskEXIT_CRITICAL();
}
static uint8_t inside_selection(const pi_selection_t *s,int16_t x,int16_t y) {
    return (uint8_t)(x>=s->min_dx && x<=s->max_dx && y>=s->min_dy && y<=s->max_dy);
}
uint8_t pi_link_order_row(pi_ring_t row[3]) {
    uint8_t i,j;
    for(i=1;i<3;i++) {
        pi_ring_t p=row[i];
        for(j=i;j && row[j-1].dx>p.dx;j--) row[j]=row[j-1];
        row[j]=p;
    }
    if(row[0].dx==row[1].dx || row[1].dx==row[2].dx) return 0;
    {
        /* Reject spurious triples using the legacy row geometry test. */
        int32_t x=row[2].dx-row[0].dx,y=row[2].dy-row[0].dy;
        int32_t u=row[1].dx-row[0].dx,v=row[1].dy-row[0].dy;
        int32_t span=x*x+y*y,along=u*x+v*y,cross=x*v-y*u;
        if(along<=span/8 || along>=7*span/8 || (int64_t)cross*cross>(int64_t)span*span/25) return 0;
    }
    return 1;
}
/* With no pitch measurement a lone point cannot identify a distant
 * station. Allow two existing localization consensus radii around the
 * gripper for acquisition only. No taught image rectangles are used. */
static uint8_t close_single(uint32_t d2) {
    const uint32_t r=2U*CPI_PI_LOC_CLUSTER_RADIUS_PX;
    return (uint8_t)(d2<=r*r);
}
uint8_t pi_link_partial_ring(const pi_ring_t *row,uint8_t n) {
    uint32_t a,b;
    int32_t pitch;
    if(n!=1U && n!=2U) return n;
    a=pi_grip_distance_sq(row[0].dx,row[0].dy);
    if(n==1U) return close_single(a)?0U:n;
    b=pi_grip_distance_sq(row[1].dx,row[1].dy);
    pitch=row[1].dx-row[0].dx;
    /* Never infer a missing centre from an equally plausible pair. */
    if(a==b || 4U*(a<b?a:b)>=(uint32_t)(pitch*pitch) ||
       !close_single(a<b?a:b)) return n;
    return a<b?0U:1U;
}
/* The Pi orders observations by distance, not physical slot. Sort the whole
 * row BEFORE cropping. Never renumber a partial row. The OPS station gate
 * has already been checked by Task04 before starting this selection. */
static uint8_t station_ring(pi_target_t *t) {
    const pi_selection_t *s=&competition_selection;
    pi_ring_t row[3];
    uint8_t n=loc_scratch.ring_count,i,empty_count=0,before=0,match=3;
    uint16_t radius=ring_radius;
    uint8_t candidate=3U;
    if(!loc_scratch.valid || !n || n>3 || ring_slot>=3 || !(ring_empty&(1U<<ring_slot))) return 0;
    for(i=0;i<3;i++) if(ring_empty&(1U<<i)) {
        ++empty_count;
        if(i<ring_slot) ++before;
    }
    /* Follow the already selected centre in wire order. A neighbour appearing
     * or disappearing must not change the row index or shrink the lock gate. */
    if(s->enabled==PI_SELECT_C_RING && competition_locked) {
        for(i=0;i<n;i++) {
            const pi_ring_t *r=&loc_scratch.rings[i];
            if(!within_ring_lock(r)) continue;
            if(match!=3U) {c_view.reason="AMBIGUOUS";return 0;}
            match=i;
        }
        if(match==3U) {c_view.reason="CENTER JUMP";return 0;}
        t->dx=loc_scratch.rings[match].dx;t->dy=loc_scratch.rings[match].dy;
        return 1;
    }
    for(i=0;i<n;i++) row[i]=loc_scratch.rings[i];
    if(n==3 && !pi_link_order_row(row)) return 0;
    if(n==2) {
        if(row[0].dx==row[1].dx) return 0;
        if(row[0].dx>row[1].dx) {pi_ring_t p=row[0];row[0]=row[1];row[1]=p;}
    }
    if(s->enabled==PI_SELECT_C_RING) {
        uint8_t wanted=ring_slot+1U;
        if(reverse_ring_order && n>1U) {
            pi_ring_t swap=row[0];row[0]=row[n-1U];row[n-1U]=swap;
        }
        c_view.reason="SLOT ORDER";
        if(n==3U) candidate=ring_slot; /* sorted physical order overrides distance */
        else if(n==2U) {
            uint8_t left=loc_scratch.ring_ids&3U,right=loc_scratch.ring_ids>>2;
            if(row[0].dx!=loc_scratch.rings[0].dx) {uint8_t swap=left;left=right;right=swap;}
            if(left==3U || right==1U || (left && right && left>=right)) return 0;
            if(left==2U) right=3U;
            if(right==2U) left=1U;
            if(left==wanted) candidate=0;
            else if(right==wanted) candidate=1;
            else {c_view.reason="PAIR UNKNOWN";return 0;}
        } else {
            if(c_view.single_id!=wanted) {
                c_view.reason=c_view.single_id?"WRONG ID":"ID UNKNOWN";
                return 0;
            }
            candidate=0U;
        }
    } else if(s->enabled==PI_SELECT_AUTO && n<3U && !competition_locked) {
        candidate=pi_link_partial_ring(row,n);
        if(candidate>=n) return 0;
    }
    for(i=0;i<n;i++) {
        int32_t dx=row[i].dx-competition_dx,dy=row[i].dy-competition_dy;
        if(candidate!=3U && i!=candidate) continue;
        if(s->enabled==PI_SELECT_RECT && !inside_selection(s,row[i].dx,row[i].dy)) continue;
        if(competition_locked && dx*dx+dy*dy>(int64_t)radius*radius) continue;
        if(n==3 && i!=ring_slot) continue;
        if(match!=3) return 0; /* two plausible partial observations */
        match=i;
    }
    if(match==3 || match>ring_slot || n-1-match>2-ring_slot) return 0;
    /* If all remaining empty rings appear visible, their order must also
     * agree. Inventory alone never identifies an occluded slot. */
    if(s->enabled!=PI_SELECT_C_RING && n<3 && n==empty_count && match!=before) return 0;
    for(i=0;i<n;i++) if(i!=match) {
        uint16_t half=(uint16_t)((distance(row[i].dx,row[match].dx)-1U)/2U);
        if(half<radius) radius=half;
    }
    if(!radius) return 0;
    ring_radius=radius;
    t->dx=row[match].dx;t->dy=row[match].dy;
    return 1;
}
/* Non-raw stations rank only when acquiring. On later frames only one continuous match
 * may extend this lock. A second plausible match invalidates the request. */
static uint8_t automatic_block(pi_target_t *t,const pi_selection_t *s) {
    uint8_t i,n=loc_scratch.block_count,match=n,tie=0;
    uint32_t best=0xFFFFFFFFU;
    if(!loc_scratch.valid || !s->color || s->color>6U) return 0;
    for(i=0;i<n;i++) {
        const pi_block_t *b=&loc_scratch.blocks[i];
        if(b->color!=s->color) continue;
        if(s->enabled!=PI_SELECT_RAW && competition_locked) {
            int32_t dx=b->dx-competition_dx,dy=b->dy-competition_dy;
            if(dx*dx+dy*dy>(int64_t)s->continuity_px*s->continuity_px) continue;
            if(match!=n) return 0;
            match=i;
        } else {
            uint32_t d=pi_grip_distance_sq(b->dx,b->dy);
            if(d<best) {best=d;match=i;tie=0;}
            else if(d==best) tie=1;
        }
    }
    if(match==n || tie) return 0;
    t->dx=loc_scratch.blocks[match].dx;t->dy=loc_scratch.blocks[match].dy;
    return 1;
}
/* Selector and filter publish together. Lost locks require explicit reset. */
static void select_station_target(pi_target_t *t) {
    const pi_selection_t *s=&competition_selection;
    uint8_t i,count=0,held=0,ring=(uint8_t)(t->task==PI_TASK_RING);
    if(competition_lost || ring!=(s->color==0U)) return;
    if(ring) {
        if(s->enabled==PI_SELECT_C_RING) {
            expire_ring_gap();
            if(competition_lost) return;
            c_view.count=loc_scratch.ring_count;
            c_view.valid=(uint8_t)(loc_scratch.valid && ring_slot<3U && (ring_empty&(1U<<ring_slot)));
            c_view.single_id=c_view.count==1U?loc_scratch.ring_ids:0U;
            c_view.tick=loc_scratch.last_rx_tick-loc_scratch.age_ms;
            c_view.has_point=c_view.locked=0;
            if(competition_locked && (!c_view.valid ||
               HAL_GetTick()-c_view.tick>CPI_PI_LOC_CONTROL_TIMEOUT_MS)) {
                c_ring_lost("STALE FRAME");return;
            }
            /* Seeing only a numbered neighbour outside the tracking gate is
             * a missing target, never a reason to follow that neighbour. */
            if(competition_locked && (!c_view.count ||
               (c_view.single_id && c_view.single_id!=ring_slot+1U &&
                !within_ring_lock(&loc_scratch.rings[0])))) {
                if(!c_view.empty) c_view.empty_at=c_view.tick;
                c_view.empty=c_view.locked=1U;
                c_view.reason=c_view.count?"NEIGHBOR ONLY":"EMPTY FRAME";
                expire_ring_gap();
                return;
            }
            if(c_view.empty && (int32_t)(c_view.tick-c_view.empty_at)<=0) {
                c_view.locked=1U;return;
            }
            c_view.empty=0U;
            c_view.reason=!loc_scratch.valid || !c_view.count?"NO RING":
                ring_slot>=3U || !(ring_empty&(1U<<ring_slot))?"NOT EMPTY":"GEOMETRY";
        }
        count=station_ring(t);
        if(s->enabled==PI_SELECT_C_RING && count) {
            c_view.reason=competition_locked && c_view.count==1U && c_view.single_id!=ring_slot+1U?
                "CENTER ONLY":"OK";
            c_view.locked=c_view.has_point=1;
            c_view.dx=t->dx-PI_GRIP_DX;c_view.dy=t->dy-PI_GRIP_DY;
        } else if(s->enabled==PI_SELECT_C_RING && competition_locked) {
            c_ring_lost(c_view.reason);
        }
    }
    else if(s->enabled==PI_SELECT_AUTO || s->enabled==PI_SELECT_RAW || s->enabled==PI_SELECT_STACK) count=automatic_block(t,s);
    else for(i=0;loc_scratch.valid && i<loc_scratch.block_count;i++) {
        const pi_block_t *b=&loc_scratch.blocks[i];
        int32_t dx=b->dx-competition_dx,dy=b->dy-competition_dy;
        if(competition_hand.enabled && inside_selection(&competition_hand,b->dx,b->dy)) {
            if(b->color!=s->color) {count=2;break;}
            ++held;continue;
        }
        if(b->color!=s->color || !inside_selection(s,b->dx,b->dy)) continue;
        if(competition_locked && dx*dx+dy*dy>(int64_t)s->continuity_px*s->continuity_px) continue;
        t->dx=b->dx;t->dy=b->dy;++count;
    }
    if(count==1U && (!competition_hand.enabled || held==1U)) {
        competition_dx=t->dx;competition_dy=t->dy;competition_locked=1U;
        t->color=s->color;t->valid=1U;
    } else if(competition_locked) competition_lost=1U;
}
/* A fresh empty station frame stops motion but cannot extend the last
 * actual observation's lifetime. Caller holds the selector critical section. */
uint8_t pi_link_stack_locked(void) {
    uint8_t ok;
    taskENTER_CRITICAL();
    ok=competition_selection.enabled==PI_SELECT_STACK && competition_locked &&
        !competition_lost && !block_gap && g_pi_control_target.valid;
    taskEXIT_CRITICAL();
    return ok;
}
static uint8_t block_history_live(uint32_t now) {
    if(competition_selection.enabled==PI_SELECT_STACK) {
        const pi_target_t *last=&samples[0];
        return sample_count && competition_locked && !competition_lost &&
            (!block_gap || now-stack_empty_at<=PI_STACK_EMPTY_MS) &&
            !rx_fault && task_mailbox==0xFFU && g_pi_task_info.state==PI_TASK_ACTIVE &&
            g_pi_task_info.active_task==PI_TASK_BLOCK && last->task==PI_TASK_BLOCK &&
            last->task_generation==g_pi_task_info.generation &&
            last->color==competition_selection.color && fresh(last,now,CPI_PI_LOC_CONTROL_TIMEOUT_MS);
    }
    if(!sample_count || !competition_locked || competition_lost ||
       competition_selection.enabled!=PI_SELECT_AUTO || !competition_selection.color ||
       rx_fault || task_mailbox!=0xFFU || g_pi_task_info.state!=PI_TASK_ACTIVE ||
       g_pi_task_info.active_task!=PI_TASK_BLOCK) return 0;
    const pi_target_t *last=&samples[sample_count-1U];
    return last->source_type==7U && last->task==PI_TASK_BLOCK &&
           last->task_generation==g_pi_task_info.generation &&
           last->color==competition_selection.color &&
           now-last->last_rx_tick<=CPI_PI_LOC_FILTER_WINDOW_MS &&
           fresh(last,now,CPI_PI_LOC_CONTROL_TIMEOUT_MS);
}
uint8_t pi_link_block_paused(void) {
    uint8_t paused;
    taskENTER_CRITICAL();
    paused=block_gap && block_history_live(HAL_GetTick());
    taskEXIT_CRITICAL();
    return paused;
}
static void select_localization_target(void)
{
    pi_target_t target;
    uint8_t i, task=g_pi_task_info.active_task;
    if (!task_managed || !result_allowed(7U) || !g_pi_filter_info.configured) return;
    taskENTER_CRITICAL(); /* selector + filter are one publication */
    memset(&target,0,sizeof(target));
    target.received=1U; target.source_type=7U; target.task=task;
    target.task_generation=g_pi_task_info.generation;
    target.seq=loc_scratch.seq; target.age_ms=loc_scratch.age_ms; target.last_rx_tick=loc_scratch.last_rx_tick;
    if(task==PI_TASK_BLOCK && !loc_scratch.block_count && !loc_scratch.ring_count &&
       loc_scratch.valid && block_history_live(HAL_GetTick()) &&
       loc_scratch.age_ms<=CPI_PI_LOC_CONTROL_TIMEOUT_MS &&
       HAL_GetTick()-loc_scratch.last_rx_tick<=CPI_PI_LOC_CONTROL_TIMEOUT_MS-loc_scratch.age_ms) {
        if(!block_gap) stack_empty_at=loc_scratch.last_rx_tick-loc_scratch.age_ms;
        block_gap=1U;
        g_pi_control_target.valid=0U;
        taskEXIT_CRITICAL();
        return;
    }
    if(block_gap && !block_history_live(HAL_GetTick())) {
        reset_filter();
        competition_locked=0U;
    }
    if(competition_selection.enabled) {
        select_station_target(&target);
        /* The consensus point can lag a departing turntable by several frames. */
        if(competition_selection.enabled==PI_SELECT_RAW) raw_latest=target;
    } else if (task==PI_TASK_BLOCK) {
        if (loc_scratch.valid && loc_scratch.block_count) {
            const pi_block_t *block=&loc_scratch.blocks[0];
            if (block->color>=1U && block->color<=6U) {
                target.valid=1U; target.color=block->color;
                target.dx=block->dx; target.dy=block->dy;
            }
        }
    } else if (loc_scratch.valid && loc_scratch.ring_count==3U) {
        /* The transmitted order is distance to the camera center. The ring
         * outside the farthest pair is the middle ring of the row. */
        uint32_t longest=0U;
        uint8_t middle=0U;
        for (i=0U; i<3U; ++i) {
            const pi_ring_t *a=&loc_scratch.rings[(i+1U)%3U];
            const pi_ring_t *b=&loc_scratch.rings[(i+2U)%3U];
            int32_t dx=(int32_t)a->dx-b->dx, dy=(int32_t)a->dy-b->dy;
            uint32_t span=(uint32_t)(dx*dx+dy*dy);
            if (span>longest) { longest=span; middle=i; }
        }
        {
            const pi_ring_t *a=&loc_scratch.rings[(middle+1U)%3U];
            const pi_ring_t *b=&loc_scratch.rings[(middle+2U)%3U];
            const pi_ring_t *m=&loc_scratch.rings[middle];
            int32_t dx=(int32_t)b->dx-a->dx, dy=(int32_t)b->dy-a->dy;
            int32_t mx=(int32_t)m->dx-a->dx, my=(int32_t)m->dy-a->dy;
            int32_t along=dx*mx+dy*my, cross=dx*my-dy*mx;
            if (along>(int32_t)(longest/8U) && along<(int32_t)(7U*longest/8U) &&
                (int64_t)cross*cross<=(int64_t)longest*longest/25) {
                target.valid=1U;
                target.dx=m->dx;
                target.dy=m->dy;
            }
        }
    }
    if(competition_selection.enabled==PI_SELECT_STACK && task==PI_TASK_BLOCK) {
        /* Publish one fresh, unambiguous match. Retain only its identity across
         * a short empty gap; never drive from samples[0] during the gap. */
        filter_target(&target,1U);
        if(g_pi_control_target.valid) {samples[0]=target;sample_count=1U;}
        else if(competition_locked) competition_lost=1U;
    } else filter_target(&target,(competition_selection.enabled==PI_SELECT_RAW && task==PI_TASK_BLOCK) ||
                          (competition_selection.enabled==PI_SELECT_C_RING && task==PI_TASK_RING));
    taskEXIT_CRITICAL();
}

static void accept_extended(uint16_t seq)
{
    uint8_t type=frame[3], length=frame[6], i;
    const uint8_t *payload=frame+7;
    if (type==8U) {
        uint16_t request=get16(payload);
        if (payload[3]>3U || payload[4]>2U || (payload[4]==0U &&
            (payload[2]>3U || payload[3]!=payload[2]))) { ++g_pi_frame_errors; return; }
        mark_rx(type,seq);
        if (g_pi_task_info.state!=PI_TASK_WAIT_ACK || request!=g_pi_task_info.request_seq ||
            payload[2]!=g_pi_task_info.requested_task || task_mailbox!=0xFFU ||
            (uint32_t)(frame_tick-task_sent_tick)>=TASK_ACK_TIMEOUT_MS ||
            (uint32_t)(HAL_GetTick()-task_sent_tick)>=TASK_ACK_TIMEOUT_MS) {
            ++g_pi_task_info.mismatched_acks; return;
        }
        g_pi_task_info.ack_status=payload[4];
        g_pi_task_info.active_task=payload[3];
        g_pi_task_info.active_known=1U;
        g_pi_task_info.state=payload[4]==0U ? PI_TASK_ACTIVE : PI_TASK_FAILED;
        if (payload[4]==0U && payload[3]!=PI_TASK_QR && qr_result.valid) qr_result.saved=1U;
        return;
    }
    if (type==6U) {
        uint16_t at=0U;
        uint32_t cp;
        if (payload[0]>1U || (payload[0]==0U && length!=3U) ||
            (payload[0]==1U && length<4U)) { ++g_pi_frame_errors; return; }
        while (at<(uint16_t)(length-3U)) {
            if (!utf8_next(payload+3,(uint16_t)(length-3U),&at,&cp)) { ++g_pi_frame_errors; return; }
        }
        mark_rx(type,seq);
        if (!sequence_ok(&qr_gate,seq) || !result_allowed(type)) return;
        memset(&qr_scratch,0,sizeof(qr_scratch));
        qr_scratch.received=1U; qr_scratch.valid=payload[0]; qr_scratch.age_ms=get16(payload+1);
        qr_scratch.seq=seq; qr_scratch.last_rx_tick=frame_tick;
        if (qr_scratch.valid && qr_scratch.age_ms<=QR_TIMEOUT_MS &&
            (uint32_t)(HAL_GetTick()-frame_tick)<=QR_TIMEOUT_MS-qr_scratch.age_ms) {
            qr_scratch.length=(uint8_t)(length-3U);
            memcpy(qr_scratch.text,payload+3,qr_scratch.length);
        } else qr_scratch.valid=0U;
        taskENTER_CRITICAL(); qr_result=qr_scratch; taskEXIT_CRITICAL();
        return;
    }
    if (type==7U) {
        uint16_t offset=4U;
        uint8_t blocks=payload[2], rings=payload[3]&0x7FU, ids=payload[3]>>7;
        if (blocks>PI_OBJECT_MAX || rings>PI_OBJECT_MAX || length!=4U+5U*blocks+4U*rings+ids ||
            (ids && (blocks || !rings || rings>2U || !payload[length-1] ||
                     payload[length-1]>=(1U<<(2U*rings))))) {
            ++g_pi_frame_errors; return;
        }
        memset(&loc_scratch,0,sizeof(loc_scratch));
        loc_scratch.received=loc_scratch.valid=1U;
        loc_scratch.age_ms=get16(payload); loc_scratch.seq=seq; loc_scratch.last_rx_tick=frame_tick;
        loc_scratch.block_count=blocks; loc_scratch.ring_count=rings;
        if(ids) loc_scratch.ring_ids=payload[length-1];
        for (i=0U; i<blocks; ++i,offset+=5U) {
            pi_block_t *b=&loc_scratch.blocks[i];
            b->color=payload[offset]; b->dx=(int16_t)get16(payload+offset+1U); b->dy=(int16_t)get16(payload+offset+3U);
            if (b->color>7U || distance(b->dx,0)>320U || distance(b->dy,0)>240U) {
                ++g_pi_frame_errors; return;
            }
        }
        for (i=0U; i<rings; ++i,offset+=4U) {
            pi_ring_t *r=&loc_scratch.rings[i];
            r->dx=(int16_t)get16(payload+offset); r->dy=(int16_t)get16(payload+offset+2U);
            if (distance(r->dx,0)>320U || distance(r->dy,0)>240U) { ++g_pi_frame_errors; return; }
        }
        mark_rx(type,seq);
        taskENTER_CRITICAL();
        ++loc_rx_count; loc_rx_tick=frame_tick; loc_rx_age=loc_scratch.age_ms; loc_rx_seq=seq;
        taskEXIT_CRITICAL();
        if (!sequence_ok(&loc_gate,seq) || !result_allowed(type)) return;
        if (task_managed && ((g_pi_task_info.active_task==PI_TASK_BLOCK && rings!=0U) ||
                             (g_pi_task_info.active_task==PI_TASK_RING && blocks!=0U))) return;
        if (loc_scratch.age_ms>TARGET_TIMEOUT_MS ||
            (uint32_t)(HAL_GetTick()-frame_tick)>TARGET_TIMEOUT_MS-loc_scratch.age_ms) {
            loc_scratch.valid=0U; loc_scratch.block_count=loc_scratch.ring_count=0U;
            memset(loc_scratch.blocks,0,sizeof(loc_scratch.blocks));
            memset(loc_scratch.rings,0,sizeof(loc_scratch.rings));
        }
        taskENTER_CRITICAL(); localization=loc_scratch; taskEXIT_CRITICAL();
        select_localization_target();
        if (task_managed && g_pi_task_info.active_task==PI_TASK_BLOCK && !blocks) {
            /* The managed 0x07 selector owns filter history, including gaps. */
            g_pi_target.valid=0U;
        }
    }
}

static void accept_frame(void)
{
    uint16_t seq = get16(&frame[4]);
    if (frame[3]>=6U) { accept_extended(seq); return; }
    if (frame[3] == 1U) {
        heartbeat_tick = frame_tick;
        heartbeat_seen = 1U;
        taskENTER_CRITICAL();
        g_pi_rx_info.last_type = 1U;
        g_pi_rx_info.last_seq = seq;
        ++g_pi_rx_info.frame_count;
        taskEXIT_CRITICAL();
    } else {
        pi_target_t target;
        memset(&target,0,sizeof(target));
        target.source_type=2U; target.task=PI_TASK_BLOCK;
        target.task_generation=g_pi_task_info.generation;
        /* valid只能0/1，有效目标必须使用约定颜色；畸形帧不更新目标或ACK。 */
        if (frame[8] > 1U || (frame[8] == 1U && (frame[7] < 1U || frame[7] > 6U))) {
            ++g_pi_frame_errors;
            return;
        }
        target.color = frame[7];
        target.valid = frame[8];
        target.dx = (int16_t)get16(&frame[9]);
        target.dy = (int16_t)get16(&frame[11]);
        target.age_ms = get16(&frame[13]);
        target.seq = seq;
        target.last_rx_tick = frame_tick;
        target.received = 1U;
        taskENTER_CRITICAL();
        g_pi_rx_info.last_type = 2U;
        g_pi_rx_info.last_seq = seq;
        ++g_pi_rx_info.frame_count;
        ++g_pi_rx_info.target_count;
        taskEXIT_CRITICAL();
        queue_ack(seq);
        if (!result_allowed(2U)) return;
        /* Half-range comparison handles 65535->0; repeated/old TARGETs cannot
         * refresh the control target. Restart needs disconnect or 1.5s silence. */
        if (sequence_seen && (uint32_t)(frame_tick - last_target_tick) < HEARTBEAT_TIMEOUT_MS) {
            uint16_t delta = (uint16_t)(seq - last_target_seq);
            last_target_tick = frame_tick;
            if (delta == 0U || delta >= 0x8000U) {
                ++g_pi_filter_info.sequence_rejects;
                return;
            }
        } else {
            reset_filter();
        }
        sequence_seen = 1U;
        last_target_seq = seq;
        last_target_tick = frame_tick;
        if (target.age_ms > TARGET_TIMEOUT_MS ||
            (uint32_t)(HAL_GetTick() - frame_tick) > TARGET_TIMEOUT_MS - target.age_ms) {
            ++g_pi_filter_info.stale_rejects;
            return;
        }
        taskENTER_CRITICAL();
        g_pi_target = target;
        taskEXIT_CRITICAL();
        if (!task_managed) filter_target(&target,0U); /* managed control comes only from 0x07 */
    }
}

static void parse_byte(rx_byte_t item)
{
    uint16_t size;
    /* 半帧长时间中断后重同步，防止残帧吞掉新的帧头。 */
    if (used && (uint32_t)(item.tick - frame_tick) > 100U) used = 0U;
    frame_tick = item.tick;
    frame[used++] = item.byte;
    for (;;) {
        if (!used) return;
        if (frame[0] != 0xA5U) goto discard;
        if (used < 2U) return;
        if (frame[1] != 0x5AU) goto discard;
        if (used < 7U) return;
        /* Validate type-specific length before accepting a variable-sized frame. */
        if (frame[2] != 1U || !((frame[3] == 1U && frame[6] == 4U) ||
            (frame[3] == 2U && frame[6] == 8U) ||
            (frame[3] == 6U && frame[6] >= 3U && frame[6] <= 243U) ||
            (frame[3] == 7U && frame[6] >= 4U && frame[6] <= 76U) ||
            (frame[3] == 8U && frame[6] == 5U))) {
            ++g_pi_frame_errors;
            goto discard;
        }
        size = (uint16_t)(9U + frame[6]);
        if (used < size) return;
        if (crc16(frame, (uint16_t)(size - 2U)) != get16(&frame[size - 2U])) {
            ++g_pi_frame_errors;
            goto discard;
        }
        accept_frame();
        used = (uint16_t)(used - size);
        memmove(frame, &frame[size], used);
        continue;
    discard:
        --used;
        memmove(frame, &frame[1], used);
    }
}

void pi_link_process(void)
{
    rx_byte_t item;
    pi_target_t target;
    uint16_t flags;
    uint16_t budget = RX_SIZE; /* 每拍有界，噪声洪泛也不占满任务。 */
    uint32_t now;
    /* Retire a timed-out session before parsing a reconnect heartbeat. */
    if (was_connected && !pi_link_heartbeat_online()) service_tasks();
    while (budget-- && pop_byte(&item)) parse_byte(item);
    service_tasks();
    pi_link_get_target(&target);
    if (!target.valid) {
        taskENTER_CRITICAL();
        g_pi_target.valid = 0U;
        taskEXIT_CRITICAL();
    }
    g_pi_online = pi_link_heartbeat_online();
    now = HAL_GetTick();
    if ((uint32_t)(now - status_tick) >= STATUS_INTERVAL_MS) {
        status_tick = now;
        flags = (uint16_t)((g_pi_online ? 1U : 0U) |
                          (target.valid ? 2U : 0U) | (g_auto_red_grab_done ? 4U : 0U));
        status_payload[0] = (uint8_t)g_control_mode;
        put16(&status_payload[1], flags);
        put16(&status_payload[3], 0U);
        status_pending = 1U;
    }
    pi_link_get_control_target(&target);
    if (!target.valid) {
        taskENTER_CRITICAL();
        g_pi_control_target.valid = 0U;
        taskEXIT_CRITICAL();
    }
    flush_tx();
}

void pi_link_format_oled(char rows[8][22], uint32_t now)
{
    /* Single OLED task owns these snapshots; no large automatic stack objects. */
    static pi_qr_result_t qr;
    static pi_localization_t loc;
    static char escaped[PI_QR_TEXT_MAX*6U+1U];
    pi_task_info_t task;
    pi_rx_info_t info;
    pi_target_t legacy;
    const char *task_name, *state, *last;
    uint16_t at=0U, out=0U, pages=1U, page=0U, start, n;
    uint32_t cp;
    uint8_t i, row;
    pi_link_get_task_info(&task); pi_link_get_rx_info(&info);
    pi_link_get_qr(&qr); pi_link_get_localization(&loc); pi_link_get_target(&legacy);
    memset(rows,0,8U*22U);
    task_name=task.requested_task==1U?"QR":task.requested_task==2U?"BLOCK":task.requested_task==3U?"RING":"STOP";
    state=task.state==PI_TASK_QUEUED?"QUEUED":task.state==PI_TASK_WAIT_ACK?"WAIT":
          task.state==PI_TASK_ACTIVE?"OK":task.state==PI_TASK_FAILED?"FAIL":
          task.state==PI_TASK_TIMEOUT?"TIMEOUT":task.state==PI_TASK_DISCONNECTED?"DOWN":"IDLE";
    snprintf(rows[0],22,PI_TRANSPORT_NAME ":%s %s:%s",PI_Transport_IsReady()?"ON":"OFF",task_name,state);
    last=info.last_type==1U?"HB":info.last_type==2U?"TGT":info.last_type==6U?"QR":
         info.last_type==7U?"LOC":info.last_type==8U?"ACK":"---";
    if (task.state==PI_TASK_FAILED)
        snprintf(rows[1],22,"ACK ERR:%u REQ:%u",(unsigned)task.ack_status,(unsigned)task.request_seq);
    else
        snprintf(rows[1],22,"L:%s S:%u E:%03lu",last,(unsigned)info.last_seq,
                 (unsigned long)(g_pi_frame_errors%1000U));
    if (loc.valid && loc.block_count) {
        i=(uint8_t)((now/PI_OLED_PAGE_MS)%loc.block_count);
        snprintf(rows[2],22,"BLOCK %u/%u C:%u",(unsigned)(i+1U),(unsigned)loc.block_count,(unsigned)loc.blocks[i].color);
        snprintf(rows[3],22,"dx:%+04d dy:%+04d",(int)loc.blocks[i].dx,(int)loc.blocks[i].dy);
    } else if (!loc.received && legacy.valid && result_allowed(2U)) {
        snprintf(rows[2],22,"BLOCK TGT C:%u",(unsigned)legacy.color);
        snprintf(rows[3],22,"dx:%+04d dy:%+04d",(int)legacy.dx,(int)legacy.dy);
    } else {
        snprintf(rows[2],22,"BLOCK:%s",loc.received&&!loc.valid?"STALE":"NONE");
        snprintf(rows[3],22,"dx:---- dy:----");
    }
    if (loc.valid && loc.ring_count) {
        i=(uint8_t)((now/PI_OLED_PAGE_MS)%loc.ring_count);
        snprintf(rows[4],22,"RING %u/%u",(unsigned)(i+1U),(unsigned)loc.ring_count);
        snprintf(rows[5],22,"dx:%+04d dy:%+04d",(int)loc.rings[i].dx,(int)loc.rings[i].dy);
    } else {
        snprintf(rows[4],22,"RING:%s",loc.received&&!loc.valid?"STALE":"NONE");
        snprintf(rows[5],22,"dx:---- dy:----");
    }
    if (loc.received && !loc.valid) {
        uint32_t count, rx_age;
        uint16_t source_age, seq;
        taskENTER_CRITICAL();
        count=loc_rx_count; rx_age=(uint32_t)(now-loc_rx_tick); source_age=loc_rx_age; seq=loc_rx_seq;
        taskEXIT_CRITICAL();
        if (rx_age>99999U) rx_age=99999U;
        snprintf(rows[3],22,"A:%u R:%lums",(unsigned)source_age,(unsigned long)rx_age);
        snprintf(rows[5],22,"L:%lu S:%u",(unsigned long)(count%100000U),(unsigned)seq);
    }
    if (qr.valid) {
        while (at<qr.length && out<sizeof(escaped)-11U) {
            if (!utf8_next((const uint8_t *)qr.text,qr.length,&at,&cp)) break;
            if (cp>=32U && cp<=126U) escaped[out++]=(char)cp;
            else {
                int count;
                if (cp<32U || cp==127U) count=snprintf(escaped+out,sizeof(escaped)-out,"\\x%02lX",(unsigned long)cp);
                else if (cp<=0xFFFFU) count=snprintf(escaped+out,sizeof(escaped)-out,"\\u%04lX",(unsigned long)cp);
                else count=snprintf(escaped+out,sizeof(escaped)-out,"\\U%08lX",(unsigned long)cp);
                if (count<0) break;
                out=(uint16_t)(out+(uint16_t)count);
            }
        }
        escaped[out]='\0';
        pages=(uint16_t)((out+20U)/21U); if (!pages) pages=1U;
        page=(uint16_t)((now/PI_OLED_PAGE_MS)%pages); start=(uint16_t)(page*21U);
        n=(uint16_t)(out-start); if (n>21U) n=21U;
        memcpy(rows[7],escaped+start,n);
        snprintf(rows[6],22,"QR:%s %uB P:%u/%u",qr.saved?"SAVED":"OK",(unsigned)qr.length,
                 (unsigned)(page+1U),(unsigned)pages);
    } else {
        snprintf(rows[6],22,"QR:NONE"); snprintf(rows[7],22,"--");
    }
    for (row=0U; row<8U; ++row) {
        for (i=(uint8_t)strlen(rows[row]); i<21U; ++i) rows[row][i]=' ';
        rows[row][21]='\0';
    }
}
