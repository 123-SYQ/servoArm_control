#include "motor_bus_ctrl.h"

#include "sniff_rs485.h"
#include "app_config_store.h"
#include "GO-M8010-6.h"
#include "lk_motor.h"
#include "rs485_bus_tx.h"
#include "usart.h"
#include "stm32f1xx_hal.h"

#define RS485_SWITCH_TIMEOUT_MS 5u

typedef enum {
    BUS_PROTO_GO = 0,
    BUS_PROTO_LK = 1
} BusProto_t;

typedef struct {
    uint8_t    id;
    BusProto_t proto;
    uint32_t   baud;
    uint32_t   reply_timeout_ms;
    uint8_t    max_retry;
    uint32_t   min_gap_ms;
} BusMotorCfg_t;

static const BusMotorCfg_t kBusMotors[6] = {
    {4u, BUS_PROTO_GO, 4000000u, 6u, 10u, 1u},
    {5u, BUS_PROTO_GO, 4000000u, 6u, 10u, 1u},
	  {6u, BUS_PROTO_LK, 1000000u, 8u, 10u, 1u},
    {1u, BUS_PROTO_LK, 115200u,  8u, 10u, 1u},
    {2u, BUS_PROTO_LK, 1000000u, 8u, 10u, 1u},
    {3u, BUS_PROTO_LK, 1000000u, 8u, 10u, 1u},
};

/* mode_idx:
 * 0 = single-turn closed-loop default (recommended)
 * 1 = faster response
 * 2 = softer response
 * 3 = home slow mode
 */
static const MotorModeProfile_t kDefaultModeProfiles[MOTOR_MODE_PROFILE_COUNT] = {
    {0.07f, 0.0f, 0.05f, 0.01f, 6000u},
    {0.10f, 0.0f, 0.05f, 0.02f, 12000u},
    {0.05f, 0.0f, 0.02f, 0.008f, 4000u},
    {0.03f, 0.0f, 0.015f, 0.01f, 2000u},
};
static MotorModeProfile_t s_mode_profiles[MOTOR_MODE_PROFILE_COUNT] = {
    {0.07f, 0.0f, 0.05f, 0.01f, 6000u},
    {0.10f, 0.0f, 0.05f, 0.02f, 12000u},
    {0.05f, 0.0f, 0.02f, 0.008f, 4000u},
    {0.03f, 0.0f, 0.015f, 0.01f, 2000u},
};

static uint8_t  s_seq_idx            = 0u;
static uint8_t  s_seq_wait_reply     = 0u;
static uint8_t  s_seq_retry          = 0u;
static uint8_t  s_seq_lk_query_sent  = 0u;  /* 1=已发 READ_STATUS2 等回包，收到后不发 pos 只重试发 pos */
static uint8_t  s_seq_lk_status1_sent = 0u; /* 1=已发 READ_STATUS1，收到后继续本电机正常命令 */
static uint8_t  s_seq_cycle_active   = 0u;
static uint32_t s_seq_pre_tick_ms    = 0u;
static uint32_t s_seq_wait_start_ms  = 0u;
static uint32_t s_seq_next_send_ms   = 0u;
static uint32_t s_seq_cycle_id       = 0u;
static uint32_t s_seq_ok_cycles      = 0u;
static uint32_t s_seq_abort_cycles   = 0u;
static float    s_seq_angle_deg[6]      = {0};
static uint8_t  s_seq_angle_valid[6]    = {0};
static uint32_t s_seq_angle_tick_ms[6]  = {0};
static uint32_t s_seq_motor_ok[6]      = {0};
static uint32_t s_seq_motor_fail[6]    = {0};
static uint32_t s_seq_motor_retries[6] = {0};

static uint32_t s_t_last_diag = 0u;
static uint32_t s_switch_ok   = 0u;
static uint32_t s_switch_fail = 0u;
static float    s_target_deg[6] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
static uint8_t  s_mode_idx[6]   = {0u, 0u, 0u, 0u, 0u, 0u};
static uint8_t  s_hold_enabled[6] = {1u, 1u, 1u, 1u, 1u, 1u};
/* LK hold/release：Stop 仅发一次；hold 恢复或 set 后需无视死区发 0xA6 重建力矩 */
static uint8_t  s_lk_release_stop_pending[6] = {0u, 0u, 0u, 0u, 0u, 0u};
static uint8_t  s_lk_reengage_pending[6]     = {0u, 0u, 0u, 0u, 0u, 0u};
/* 纯 hold 1 恢复时把目标锁到当前反馈；若 hold 0 期间已有 set 则不清目标 */
static uint8_t  s_lk_hold_latch_pending[6]   = {0u, 0u, 0u, 0u, 0u, 0u};

#ifndef MOTION_SPEED_DEADZONE_DPS
#define MOTION_SPEED_DEADZONE_DPS  5.0f
#endif
#ifndef MOTION_POS_DEADZONE_DEG
#define MOTION_POS_DEADZONE_DEG    0.05f
#endif
#ifndef MOTION_STALL_CONFIRM_MS
#define MOTION_STALL_CONFIRM_MS    200u
#endif
#ifndef MOTION_INTENT_TTL_MS
#define MOTION_INTENT_TTL_MS       400u
#endif

static int8_t   s_cmd_intent_dir[6];
static uint32_t s_cmd_intent_ms[6];
static int8_t   s_obs_dir[6];
static float    s_obs_pos_prev[6];
static uint8_t  s_obs_pos_inited[6];
static uint32_t s_obs_last_motion_ms[6];

typedef struct {
    float ref_deg;
    float vel_dps;
    uint32_t last_tick_ms;
    uint8_t inited;
} MotorTrajState_t;

static MotorTrajState_t s_motor_traj[6];

static float wrap_deg_0_360(float deg)
{
    while (deg >= 360.0f) deg -= 360.0f;
    while (deg < 0.0f)    deg += 360.0f;
    return deg;
}

static float absf(float v)
{
    return (v >= 0.0f) ? v : -v;
}

static float clampf(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static float deg_to_rad(float deg)
{
    return deg * (3.1415926f / 180.0f);
}

static uint16_t deg_to_x100(float deg)
{
    float d = wrap_deg_0_360(deg);
    uint32_t x = (uint32_t)(d * 100.0f + 0.5f);
    if (x > 35999u) x = 35999u;
    return (uint16_t)x;
}

static uint8_t motor_index_from_id(uint8_t id)
{
    for (uint8_t i = 0u; i < 6u; ++i) {
        if (kBusMotors[i].id == id) return i;
    }
    return 0xFFu;
}

static const MotorModeProfile_t* profile_by_mode(uint8_t mode_idx)
{
    if (mode_idx >= MOTOR_MODE_PROFILE_COUNT) {
        return &s_mode_profiles[0];
    }
    return &s_mode_profiles[mode_idx];
}

static float go_pos_rad_to_deg(float rotor_rad)
{
    return wrap_deg_0_360(rotor_rad * (180.0f / 3.1415926f));
}

/* LK Status2 encoder：16bit 单圈计数，CPR 见 LK_EncoderCountsPerRev(id) */
static float lk_encoder_to_deg(uint8_t id, uint16_t enc)
{
    return wrap_deg_0_360(LK_EncoderToDeg(id, enc));
}

/* 将角度差规整到 (-180, 180] 度，用于最短路径方向判断 */
static float wrap_diff_deg(float diff_deg)
{
    while (diff_deg > 180.0f)  diff_deg -= 360.0f;
    while (diff_deg <= -180.0f) diff_deg += 360.0f;
    return diff_deg;
}

#define GO_RATIO 6.33f
#define LK_DEADZONE_DEG 1.5f   /* |diff|<此值时视为已到位，不发位置命令，避免转一整圈 */
#define LK_TRAJ_SPEED_MIN_DPS  1.0f  /* 0xA6 最低速度 (dps) */
/* 1=LK 使用外层轨迹插值；0=LK 直达目标角（最短路径方向） */
#ifndef LK_TRAJ_ENABLE
#define LK_TRAJ_ENABLE 0
#endif

/* ===== 电机轨迹跟踪（GO/LK 共用，按 mode0..3）=====
 * 每周期输出前瞻 cmd_deg，避免一次跳到终点。 */
#define GO_FB_STALE_MS           500u
#define MOTOR_TRAJ_DT_MIN_S      0.001f
#define MOTOR_TRAJ_DT_MAX_S      0.100f
#define MOTOR_TRACK_POS_EPS_DEG  1.50f
#define MOTOR_TRACK_VEL_EPS_DPS  30.0f

static const float kMotorTrackMaxVelDps[MOTOR_MODE_PROFILE_COUNT] = {180.0f, 320.0f, 120.0f, 60.0f};
static const float kMotorTrackMaxAccDps2[MOTOR_MODE_PROFILE_COUNT] = {720.0f, 1400.0f, 480.0f, 180.0f};
static const float kMotorTrackPreviewS[MOTOR_MODE_PROFILE_COUNT] = {0.1f, 0.09f, 0.15f, 0.18f};
static const float kMotorTrackLeadMinDeg[MOTOR_MODE_PROFILE_COUNT] = {5.0f, 4.0f, 2.0f, 1.5f};
static const float kMotorTrackLeadMaxDeg[MOTOR_MODE_PROFILE_COUNT] = {15.0f, 22.0f, 12.0f, 6.0f};

#if MOTOR_GO_TRAJ_TRACE

#ifndef MOTOR_GO_TRAJ_TRACE_RING_SIZE
#define MOTOR_GO_TRAJ_TRACE_RING_SIZE  32u
#endif

typedef struct {
    Nz001GoTrajTraceItem items[MOTOR_GO_TRAJ_TRACE_RING_SIZE];
    uint16_t head;
    uint16_t tail;
    uint16_t count;
    uint8_t  armed;
    uint8_t  dropped;
} MotorTrajTraceRing_t;

static MotorTrajTraceRing_t s_motor_traj_trace[6];

static void motor_traj_trace_clear_ring(uint8_t idx)
{
    if (idx >= 6u) {
        return;
    }
    s_motor_traj_trace[idx].head = 0u;
    s_motor_traj_trace[idx].tail = 0u;
    s_motor_traj_trace[idx].count = 0u;
    s_motor_traj_trace[idx].dropped = 0u;
}

static void motor_traj_trace_push(uint8_t idx,
                               uint8_t mode_idx,
                               uint32_t tick_ms,
                               uint16_t dt_ms,
                               uint8_t flags,
                               float target_deg,
                               float fb_deg,
                               float cmd_deg,
                               float remain_deg,
                               float lead_deg,
                               float vel_dps)
{
    MotorTrajTraceRing_t *ring;
    Nz001GoTrajTraceItem *item;

    if (idx >= 6u || s_motor_traj_trace[idx].armed == 0u) {
        return;
    }

    ring = &s_motor_traj_trace[idx];
    if (ring->count >= MOTOR_GO_TRAJ_TRACE_RING_SIZE) {
        ring->dropped++;
        ring->head = (uint16_t)((ring->head + 1u) % MOTOR_GO_TRAJ_TRACE_RING_SIZE);
        ring->count--;
    }

    item = &ring->items[ring->tail];
    item->tick_ms = tick_ms;
    item->dt_ms = dt_ms;
    item->joint = idx;
    item->motor_id = kBusMotors[idx].id;
    item->mode = mode_idx;
    item->flags = flags;
    item->target_deg = target_deg;
    item->fb_deg = fb_deg;
    item->cmd_deg = cmd_deg;
    item->remain_deg = remain_deg;
    item->lead_deg = lead_deg;
    item->vel_dps = vel_dps;
    item->pd_err_deg = wrap_diff_deg(cmd_deg - fb_deg);

    ring->tail = (uint16_t)((ring->tail + 1u) % MOTOR_GO_TRAJ_TRACE_RING_SIZE);
    ring->count++;
}

void MotorBusCtrl_TraceSetJoint(uint8_t joint, uint8_t enable, uint8_t clear)
{
    if (joint >= 6u) {
        return;
    }
    if (clear != 0u) {
        motor_traj_trace_clear_ring(joint);
    }
    if (enable <= 1u) {
        s_motor_traj_trace[joint].armed = (enable != 0u) ? 1u : 0u;
    }
}

uint8_t MotorBusCtrl_TraceIsArmed(uint8_t joint)
{
    if (joint >= 6u) {
        return 0u;
    }
    return s_motor_traj_trace[joint].armed;
}

uint8_t MotorBusCtrl_TracePull(uint8_t joint,
                               uint8_t max_items,
                               Nz001MotorGoTrajTraceReportPayload *hdr,
                               Nz001GoTrajTraceItem *items)
{
    MotorTrajTraceRing_t *ring;
    uint8_t n;
    uint8_t i;

    if (joint >= 6u || hdr == NULL || items == NULL) {
        return 0u;
    }
    if (max_items == 0u) {
        max_items = NZ001_GO_TRAJ_TRACE_MAX_ITEMS_PER_REPORT;
    }
    if (max_items > NZ001_GO_TRAJ_TRACE_MAX_ITEMS_PER_REPORT) {
        max_items = NZ001_GO_TRAJ_TRACE_MAX_ITEMS_PER_REPORT;
    }

    ring = &s_motor_traj_trace[joint];
    hdr->joint = joint;
    hdr->dropped = ring->dropped;
    hdr->pending = (uint8_t)((ring->count > 255u) ? 255u : ring->count);

    n = 0u;
    while (n < max_items && ring->count > 0u) {
        items[n] = ring->items[ring->head];
        ring->head = (uint16_t)((ring->head + 1u) % MOTOR_GO_TRAJ_TRACE_RING_SIZE);
        ring->count--;
        n++;
    }

    hdr->count = n;
    hdr->pending = (uint8_t)((ring->count > 255u) ? 255u : ring->count);
    return 1u;
}

#endif /* MOTOR_GO_TRAJ_TRACE */

static void motor_traj_reset(uint8_t idx)
{
    if (idx >= 6u) {
        return;
    }
    s_motor_traj[idx].ref_deg = 0.0f;
    s_motor_traj[idx].vel_dps = 0.0f;
    s_motor_traj[idx].last_tick_ms = 0u;
    s_motor_traj[idx].inited = 0u;
}

static float motor_traj_step_deg(uint8_t idx,
                              uint8_t mode_idx,
                              float target_deg,
                              uint8_t fb_valid,
                              float fb_deg,
                              uint32_t now_ms,
                              uint8_t trace_extra_flags,
                              float v_max_override_dps)
{
    MotorTrajState_t *st;
    float dt_s;
    float fb_wrap_deg;
    float remain_deg;
    float remain_abs_deg;
    float v_des_dps;
    float v_max_dps;
    float a_max_dps2;
    float dv_max;
    float stop_dist_deg;
    float preview_s;
    float lead_min_deg;
    float lead_max_deg;
    float lead_deg;
    float cmd_deg;
    float vel_abs_dps;
    uint16_t dt_ms;
    uint8_t trace_flags;

    if (idx >= 6u) {
        return wrap_deg_0_360(target_deg);
    }
    if (mode_idx >= MOTOR_MODE_PROFILE_COUNT) {
        mode_idx = 0u;
    }

    st = &s_motor_traj[idx];
    target_deg = wrap_deg_0_360(target_deg);
    fb_wrap_deg = wrap_deg_0_360(fb_deg);
    trace_flags = trace_extra_flags;
    dt_ms = 0u;
    lead_deg = 0.0f;
    remain_deg = wrap_diff_deg(target_deg - fb_wrap_deg);

    if (st->inited == 0u) {
        st->ref_deg = (fb_valid != 0u) ? fb_wrap_deg : target_deg;
        st->vel_dps = 0.0f;
        st->last_tick_ms = now_ms;
        st->inited = 1u;
        cmd_deg = st->ref_deg;
        trace_flags |= NZ001_GO_TRAJ_FLAG_INIT;
        if (fb_valid != 0u) {
            trace_flags |= NZ001_GO_TRAJ_FLAG_FB_FRESH;
        }
#if MOTOR_GO_TRAJ_TRACE
        motor_traj_trace_push(idx, mode_idx, now_ms, 0u, trace_flags,
                           target_deg, fb_wrap_deg, cmd_deg, remain_deg,
                           0.0f, 0.0f);
#endif
        return cmd_deg;
    }

    if (now_ms > st->last_tick_ms) {
        dt_s = (float)(now_ms - st->last_tick_ms) * 0.001f;
    } else {
        dt_s = MOTOR_TRAJ_DT_MIN_S;
    }
    dt_s = clampf(dt_s, MOTOR_TRAJ_DT_MIN_S, MOTOR_TRAJ_DT_MAX_S);
    dt_ms = (uint16_t)(dt_s * 1000.0f + 0.5f);
    st->last_tick_ms = now_ms;

    if (fb_valid == 0u) {
        st->vel_dps = 0.0f;
        cmd_deg = st->ref_deg;
        trace_flags |= NZ001_GO_TRAJ_FLAG_FROZEN;
#if MOTOR_GO_TRAJ_TRACE
        motor_traj_trace_push(idx, mode_idx, now_ms, dt_ms, trace_flags,
                           target_deg, fb_wrap_deg, cmd_deg, remain_deg,
                           0.0f, st->vel_dps);
#endif
        return cmd_deg;
    }

    trace_flags |= NZ001_GO_TRAJ_FLAG_FB_FRESH;
    remain_deg = wrap_diff_deg(target_deg - fb_wrap_deg);
    remain_abs_deg = absf(remain_deg);
    v_max_dps = (v_max_override_dps > 0.0f)
                ? v_max_override_dps
                : kMotorTrackMaxVelDps[mode_idx];
    a_max_dps2 = kMotorTrackMaxAccDps2[mode_idx];
    preview_s = kMotorTrackPreviewS[mode_idx];
    lead_min_deg = kMotorTrackLeadMinDeg[mode_idx];
    lead_max_deg = kMotorTrackLeadMaxDeg[mode_idx];

    if (remain_abs_deg <= MOTOR_TRACK_POS_EPS_DEG && absf(st->vel_dps) <= MOTOR_TRACK_VEL_EPS_DPS) {
        st->vel_dps = 0.0f;
        st->ref_deg = target_deg;
        cmd_deg = target_deg;
        trace_flags |= NZ001_GO_TRAJ_FLAG_ARRIVED;
#if MOTOR_GO_TRAJ_TRACE
        motor_traj_trace_push(idx, mode_idx, now_ms, dt_ms, trace_flags,
                           target_deg, fb_wrap_deg, cmd_deg, remain_deg,
                           0.0f, 0.0f);
#endif
        return cmd_deg;
    }

    stop_dist_deg = (st->vel_dps * st->vel_dps) / (2.0f * a_max_dps2 + 1e-6f);
    if (remain_abs_deg > stop_dist_deg + MOTOR_TRACK_POS_EPS_DEG) {
        v_des_dps = (remain_deg >= 0.0f) ? v_max_dps : -v_max_dps;
    } else {
        v_des_dps = 0.0f;
    }

    dv_max = a_max_dps2 * dt_s;
    if (v_des_dps > st->vel_dps + dv_max) {
        st->vel_dps += dv_max;
    } else if (v_des_dps < st->vel_dps - dv_max) {
        st->vel_dps -= dv_max;
    } else {
        st->vel_dps = v_des_dps;
    }

    vel_abs_dps = absf(st->vel_dps);
    lead_deg = vel_abs_dps * preview_s;
    if (vel_abs_dps > MOTOR_TRACK_VEL_EPS_DPS) {
        if (lead_deg < lead_min_deg) {
            lead_deg = lead_min_deg;
        }
    } else {
        lead_deg = 0.0f;
    }
    lead_deg = clampf(lead_deg, 0.0f, lead_max_deg);

    if (remain_abs_deg <= lead_deg) {
        cmd_deg = target_deg;
        trace_flags |= NZ001_GO_TRAJ_FLAG_CAPTURE;
    } else {
        cmd_deg = wrap_deg_0_360(fb_wrap_deg + ((remain_deg >= 0.0f) ? lead_deg : -lead_deg));
    }

    st->ref_deg = cmd_deg;
#if MOTOR_GO_TRAJ_TRACE
    motor_traj_trace_push(idx, mode_idx, now_ms, dt_ms, trace_flags,
                       target_deg, fb_wrap_deg, cmd_deg, remain_deg,
                       lead_deg, st->vel_dps);
#endif
    return cmd_deg;
}

static float motor_traj_vel_dps(uint8_t idx)
{
    if (idx >= 6u) {
        return 0.0f;
    }
    return s_motor_traj[idx].vel_dps;
}

static uint32_t lk_traj_speed_x100(const MotorModeProfile_t *p, float vel_dps)
{
    float v_max;
    float speed_dps;

    if (p == NULL) {
        return 100u;
    }
    v_max = (float)p->lk_max_speed_dps_x100 / 100.0f;
    speed_dps = absf(vel_dps);
    if (speed_dps < LK_TRAJ_SPEED_MIN_DPS) {
        speed_dps = LK_TRAJ_SPEED_MIN_DPS;
    }
    if (speed_dps > v_max) {
        speed_dps = v_max;
    }
    return (uint32_t)(speed_dps * 100.0f + 0.5f);
}

static void print_pos_snapshot(uint32_t cycle_id)
{
    (void)cycle_id;
}

void MotorBusCtrl_Init(void)
{
    (void)AppConfig_LoadMotorProfiles(s_mode_profiles);
    for (uint8_t i = 0u; i < 6u; ++i) {
        motor_traj_reset(i);
#if MOTOR_GO_TRAJ_TRACE
        motor_traj_trace_clear_ring(i);
        s_motor_traj_trace[i].armed = 0u;
#endif
    }
    __HAL_UART_ENABLE_IT(&huart1, UART_IT_IDLE);
    RS485_Sniff_DMAStart();
    RS485_BusTx_SetEnable(1u);
}

uint8_t MotorBusCtrl_SetTargetDegById(uint8_t id, float target_deg)
{
    uint8_t idx = motor_index_from_id(id);
    if (idx == 0xFFu) return 0u;
    s_target_deg[idx] = target_deg;
    return 1u;
}

uint8_t MotorBusCtrl_SetModeById(uint8_t id, uint8_t mode_idx)
{
    uint8_t idx = motor_index_from_id(id);
    if (idx == 0xFFu || mode_idx >= MOTOR_MODE_PROFILE_COUNT) return 0u;
    s_mode_idx[idx] = mode_idx;
    return 1u;
}

uint8_t MotorBusCtrl_SetCommandById(uint8_t id, float target_deg, uint8_t mode_idx)
{
    uint8_t idx = motor_index_from_id(id);
    if (idx == 0xFFu || mode_idx >= MOTOR_MODE_PROFILE_COUNT) return 0u;
    s_target_deg[idx] = target_deg;
    s_mode_idx[idx] = mode_idx;
    if (kBusMotors[idx].proto == BUS_PROTO_LK) {
        s_lk_reengage_pending[idx] = 1u;
        s_lk_hold_latch_pending[idx] = 0u;
    }
    return 1u;
}

uint8_t MotorBusCtrl_GetTargetDegById(uint8_t id, float *target_deg)
{
    uint8_t idx = motor_index_from_id(id);
    if (idx == 0xFFu || target_deg == NULL) return 0u;
    *target_deg = s_target_deg[idx];
    return 1u;
}

uint8_t MotorBusCtrl_GetModeById(uint8_t id, uint8_t *mode_idx)
{
    uint8_t idx = motor_index_from_id(id);
    if (idx == 0xFFu || mode_idx == NULL) return 0u;
    *mode_idx = s_mode_idx[idx];
    return 1u;
}

uint8_t MotorBusCtrl_SetHoldEnabledById(uint8_t id, uint8_t enabled)
{
    uint8_t idx = motor_index_from_id(id);
    uint8_t was_enabled;

    if (idx == 0xFFu) {
        return 0u;
    }
    was_enabled = s_hold_enabled[idx];
    s_hold_enabled[idx] = (enabled != 0u) ? 1u : 0u;
    if (enabled == 0u) {
        motor_traj_reset(idx);
        MotorBusCtrl_ClearMotionIntent(idx);
        if (kBusMotors[idx].proto == BUS_PROTO_LK) {
            s_lk_release_stop_pending[idx] = 1u;
            s_lk_reengage_pending[idx] = 0u;
            s_lk_hold_latch_pending[idx] = 0u;
        }
    } else if (was_enabled == 0u && kBusMotors[idx].proto == BUS_PROTO_LK) {
        if (s_lk_reengage_pending[idx] == 0u) {
            s_lk_hold_latch_pending[idx] = 1u;
        }
        s_lk_reengage_pending[idx] = 1u;
    }
    return 1u;
}

uint8_t MotorBusCtrl_GetHoldEnabledById(uint8_t id, uint8_t *enabled)
{
    uint8_t idx = motor_index_from_id(id);
    if (idx == 0xFFu || enabled == NULL) return 0u;
    *enabled = s_hold_enabled[idx];
    return 1u;
}

static uint8_t profile_is_valid(const MotorModeProfile_t *p)
{
    if (p == NULL) return 0u;
    if (p->go_torque_nm < -10.0f || p->go_torque_nm > 10.0f) return 0u;
    if (p->go_w_rad_s < -30.0f || p->go_w_rad_s > 30.0f) return 0u;
    if (p->go_kp < 0.0f || p->go_kp > 10.0f) return 0u;
    if (p->go_kw < 0.0f || p->go_kw > 10.0f) return 0u;
    if (p->lk_max_speed_dps_x100 < 100u || p->lk_max_speed_dps_x100 > 200000u) return 0u;
    return 1u;
}

uint8_t MotorBusCtrl_GetModeProfile(uint8_t mode_idx, MotorModeProfile_t *out)
{
    if (mode_idx >= MOTOR_MODE_PROFILE_COUNT || out == NULL) return 0u;
    *out = s_mode_profiles[mode_idx];
    return 1u;
}

uint8_t MotorBusCtrl_SetModeProfile(uint8_t mode_idx, const MotorModeProfile_t *profile)
{
    if (mode_idx >= MOTOR_MODE_PROFILE_COUNT || !profile_is_valid(profile)) return 0u;
    s_mode_profiles[mode_idx] = *profile;
    return 1u;
}

uint8_t MotorBusCtrl_SaveModeProfiles(void)
{
    return AppConfig_SaveMotorProfiles(s_mode_profiles);
}

uint8_t MotorBusCtrl_SaveModeProfile(uint8_t mode_idx)
{
    MotorModeProfile_t merged[MOTOR_MODE_PROFILE_COUNT];

    if (mode_idx >= MOTOR_MODE_PROFILE_COUNT) {
        return 0u;
    }

    /* Preserve other modes from flash when available. */
    if (AppConfig_LoadMotorProfiles(merged) == 0u) {
        memcpy(merged, s_mode_profiles, sizeof(merged));
    }
    merged[mode_idx] = s_mode_profiles[mode_idx];
    return AppConfig_SaveMotorProfiles(merged);
}

void MotorBusCtrl_ResetModeProfilesDefault(void)
{
    for (uint8_t i = 0u; i < MOTOR_MODE_PROFILE_COUNT; ++i) {
        s_mode_profiles[i] = kDefaultModeProfiles[i];
    }
}

void MotorBusCtrl_SetGlobalMode(uint8_t mode_idx)
{
    if (mode_idx >= MOTOR_MODE_PROFILE_COUNT) {
        mode_idx = 0u;
    }
    for (uint8_t i = 0u; i < 6u; ++i) {
        s_mode_idx[i] = mode_idx;
    }
}

static void seq_store_angle(uint8_t idx, float deg, uint32_t tick_ms)
{
    if (idx >= 6u) {
        return;
    }
    s_seq_angle_deg[idx] = deg;
    s_seq_angle_valid[idx] = 1u;
    s_seq_angle_tick_ms[idx] = tick_ms;
}

uint8_t MotorBusCtrl_GetFeedbackDegByJoint(uint8_t joint,
                                           float *pos_deg,
                                           uint8_t *valid,
                                           uint32_t *age_ms)
{
    uint32_t now_ms = HAL_GetTick();

    if (joint >= 6u) {
        return 0u;
    }
    if (pos_deg != NULL) {
        *pos_deg = s_seq_angle_deg[joint];
    }
    if (valid != NULL) {
        *valid = s_seq_angle_valid[joint];
    }
    if (age_ms != NULL) {
        if (s_seq_angle_valid[joint] != 0u && s_seq_angle_tick_ms[joint] <= now_ms) {
            *age_ms = now_ms - s_seq_angle_tick_ms[joint];
        } else {
            *age_ms = 0xFFFFFFFFu;
        }
    }
    return 1u;
}

void MotorBusCtrl_NotifyMotionCmd(uint8_t joint, int8_t dir)
{
    if (joint >= 6u) {
        return;
    }
    if (dir > 0) {
        s_cmd_intent_dir[joint] = MOTOR_MOTION_DIR_POS;
    } else if (dir < 0) {
        s_cmd_intent_dir[joint] = MOTOR_MOTION_DIR_NEG;
    } else {
        s_cmd_intent_dir[joint] = MOTOR_MOTION_DIR_UNKNOWN;
    }
    s_cmd_intent_ms[joint] = HAL_GetTick();
}

void MotorBusCtrl_ClearMotionIntent(uint8_t joint)
{
    if (joint >= 6u) {
        return;
    }
    s_cmd_intent_dir[joint] = MOTOR_MOTION_DIR_UNKNOWN;
    s_cmd_intent_ms[joint] = 0u;
}

static uint8_t motion_cmd_intent_valid(uint8_t joint, uint32_t now_ms)
{
    if (joint >= 6u || s_hold_enabled[joint] == 0u) {
        return 0u;
    }
    if (s_cmd_intent_dir[joint] == MOTOR_MOTION_DIR_UNKNOWN) {
        return 0u;
    }
    if (s_cmd_intent_ms[joint] == 0u) {
        return 0u;
    }
    if (now_ms < s_cmd_intent_ms[joint]) {
        return 0u;
    }
    return ((now_ms - s_cmd_intent_ms[joint]) <= (uint32_t)MOTION_INTENT_TTL_MS) ? 1u : 0u;
}

void MotorBusCtrl_MotionObsUpdate(uint8_t joint,
                                  float pos_deg,
                                  uint8_t pos_valid,
                                  float speed_dps,
                                  uint8_t speed_fresh)
{
    uint32_t now_ms = HAL_GetTick();
    int8_t obs_dir = MOTOR_MOTION_DIR_UNKNOWN;

    if (joint >= 6u) {
        return;
    }

    if (speed_fresh != 0u && absf(speed_dps) >= MOTION_SPEED_DEADZONE_DPS) {
        obs_dir = (speed_dps > 0.0f) ? MOTOR_MOTION_DIR_POS : MOTOR_MOTION_DIR_NEG;
    } else if (pos_valid != 0u) {
        if (s_obs_pos_inited[joint] != 0u) {
            float delta = wrap_diff_deg(pos_deg - s_obs_pos_prev[joint]);
            if (absf(delta) >= MOTION_POS_DEADZONE_DEG) {
                obs_dir = (delta > 0.0f) ? MOTOR_MOTION_DIR_POS : MOTOR_MOTION_DIR_NEG;
            }
        }
        s_obs_pos_prev[joint] = pos_deg;
        s_obs_pos_inited[joint] = 1u;
    }

    if (obs_dir != MOTOR_MOTION_DIR_UNKNOWN) {
        s_obs_dir[joint] = obs_dir;
        s_obs_last_motion_ms[joint] = now_ms;
    } else if (s_obs_last_motion_ms[joint] != 0u &&
               now_ms >= s_obs_last_motion_ms[joint] &&
               (now_ms - s_obs_last_motion_ms[joint]) > (uint32_t)MOTION_STALL_CONFIRM_MS) {
        s_obs_dir[joint] = MOTOR_MOTION_DIR_UNKNOWN;
    }
}

int8_t MotorBusCtrl_MotionEffectiveDir(uint8_t joint)
{
    uint32_t now_ms = HAL_GetTick();

    if (joint >= 6u) {
        return MOTOR_MOTION_DIR_UNKNOWN;
    }
    if (s_obs_dir[joint] != MOTOR_MOTION_DIR_UNKNOWN) {
        return s_obs_dir[joint];
    }
    if (motion_cmd_intent_valid(joint, now_ms) != 0u) {
        return s_cmd_intent_dir[joint];
    }
    return MOTOR_MOTION_DIR_UNKNOWN;
}

uint8_t MotorBusCtrl_MotionShouldUnloadOnEffort(uint8_t joint)
{
    return (MotorBusCtrl_MotionEffectiveDir(joint) == MOTOR_MOTION_DIR_UNKNOWN) ? 1u : 0u;
}

static uint8_t motor_lk_status1_fresh(const LK_Status_t *st, uint32_t now_ms)
{
    if (st == NULL || st->status1_valid == 0u) {
        return 0u;
    }
    if (st->status1_tick_ms > now_ms) {
        return 0u;
    }
    return ((now_ms - st->status1_tick_ms) <= (uint32_t)NZ001_MOTOR_FEEDBACK_STALE_MS) ? 1u : 0u;
}

static uint8_t motor_lk_status2_fresh(const LK_Status_t *st, uint32_t now_ms)
{
    if (st == NULL || st->valid == 0u) {
        return 0u;
    }
    if (st->tick_ms > now_ms) {
        return 0u;
    }
    return ((now_ms - st->tick_ms) <= (uint32_t)NZ001_MOTOR_FEEDBACK_STALE_MS) ? 1u : 0u;
}

float MotorEffort_ReadSigned(uint8_t joint,
                             MotorEffortKind_t *kind_out,
                             uint8_t *fresh_out)
{
    uint8_t id;
    uint32_t now_ms = HAL_GetTick();

    if (kind_out != NULL) {
        *kind_out = MOTOR_EFFORT_TAU_NM;
    }
    if (fresh_out != NULL) {
        *fresh_out = 0u;
    }
    if (joint >= NZ001_JOINT_COUNT) {
        return 0.0f;
    }

    id = Nz001_JointToMotorId(joint);
    if (joint <= 1u) {
        M8010_Status_t st;
        if (M8010_GetLastStatus(id, &st) != 0u && st.valid != 0u &&
            st.tick_ms <= now_ms &&
            (now_ms - st.tick_ms) <= (uint32_t)NZ001_MOTOR_FEEDBACK_STALE_MS) {
            if (fresh_out != NULL) {
                *fresh_out = 1u;
            }
            return (float)st.torque_q8 / 256.0f;
        }
        return 0.0f;
    }

    {
        LK_Status_t st;
        if (LK_GetLastStatus(id, &st) == 0u) {
            return 0.0f;
        }
        if (LK_ModelForBusId(id) == LK_MODEL_MS) {
            if (kind_out != NULL) {
                *kind_out = MOTOR_EFFORT_IBUS_A;
            }
            if (motor_lk_status1_fresh(&st, now_ms) != 0u) {
                if (fresh_out != NULL) {
                    *fresh_out = 1u;
                }
                return LK_BusCurrentA(&st);
            }
        } else {
            if (kind_out != NULL) {
                *kind_out = MOTOR_EFFORT_IQ_A;
            }
            if (motor_lk_status2_fresh(&st, now_ms) != 0u) {
                if (fresh_out != NULL) {
                    *fresh_out = 1u;
                }
                return LK_IqAmps(id, st.power_or_torque);
            }
        }
    }
    return 0.0f;
}

void MotorBusCtrl_Process(uint32_t now_ms)
{
    RS485_Sniff_Drain();

    if (s_seq_cycle_active == 0u) {
        /* Keep last-known feedback between cycles.
         * Clearing here creates a brief invalid window where readers see flags=0x00.
         */
        s_seq_idx = 0u;
        s_seq_retry = 0u;
        s_seq_wait_reply = 0u;
        s_seq_lk_query_sent = 0u;
        s_seq_lk_status1_sent = 0u;
        s_seq_next_send_ms = now_ms;
        s_seq_cycle_active = 1u;
        s_seq_cycle_id++;
    }

    if (s_seq_wait_reply != 0u) {
        const BusMotorCfg_t *m = &kBusMotors[s_seq_idx];
        uint8_t got_reply = 0u;

        if (m->proto == BUS_PROTO_GO) {
            uint32_t tk = 0u;
            float pos = 0.0f;
            if (MotorRx_GetLastTickMs(m->id, &tk) && tk != s_seq_pre_tick_ms &&
                MotorRx_GetLastPosRad(m->id, &pos)) {
                seq_store_angle(s_seq_idx,
                                go_pos_rad_to_deg(pos / GO_RATIO),
                                tk);
                got_reply = 1u;
            }
        } else {
            LK_Status_t st;
            if (LK_GetLastStatus(m->id, &st)) {
                if (s_seq_lk_status1_sent != 0u) {
                    if (st.status1_valid != 0u && st.status1_tick_ms != s_seq_pre_tick_ms) {
                        got_reply = 1u;
                    }
                } else if (st.valid != 0u && st.tick_ms != s_seq_pre_tick_ms) {
                    seq_store_angle(s_seq_idx,
                                    lk_encoder_to_deg(m->id, st.encoder),
                                    st.tick_ms);
                    got_reply = 1u;
                }
            }
        }

        if (got_reply) {
            if (s_seq_lk_status1_sent != 0u) {
                s_seq_lk_status1_sent = 0u;
                s_seq_wait_reply = 0u;
                s_seq_next_send_ms = now_ms;
            } else if (s_seq_lk_query_sent != 0u) {
                /* READ_STATUS2 回包：hold=1 时仅轮询，继续扫描下一电机；hold=0 卸力时同 slot 再读 */
                s_seq_lk_query_sent = 0u;
                s_seq_wait_reply = 0u;
                if (s_hold_enabled[s_seq_idx] != 0u) {
                    s_seq_motor_ok[s_seq_idx]++;
                    s_seq_idx++;
                    s_seq_next_send_ms = now_ms + m->min_gap_ms;
                    if (s_seq_idx >= 6u) {
                        s_seq_ok_cycles++;
                        print_pos_snapshot(s_seq_cycle_id);
                        s_seq_cycle_active = 0u;
                    }
                } else {
                    s_seq_next_send_ms = now_ms;
                }
            } else {
                if (m->proto == BUS_PROTO_LK) {
                    s_lk_reengage_pending[s_seq_idx] = 0u;
                }
                s_seq_motor_ok[s_seq_idx]++;
                s_seq_wait_reply = 0u;
                s_seq_retry = 0u;
                s_seq_idx++;

                if (s_seq_idx >= 6u) {
                    s_seq_ok_cycles++;
                    print_pos_snapshot(s_seq_cycle_id);
                    s_seq_cycle_active = 0u;
                }
            }
        } else if ((now_ms - s_seq_wait_start_ms) >= m->reply_timeout_ms) {
            s_seq_wait_reply = 0u;
            s_seq_retry++;
            s_seq_motor_retries[s_seq_idx]++;
            if (s_seq_retry >= m->max_retry) {
                s_seq_motor_fail[s_seq_idx]++;
                s_seq_retry = 0u;
                s_seq_lk_query_sent = 0u;
                s_seq_lk_status1_sent = 0u;
                s_seq_idx++;
                s_seq_next_send_ms = now_ms + m->min_gap_ms;
                if (s_seq_idx >= 6u) {
                    print_pos_snapshot(s_seq_cycle_id);
                    s_seq_cycle_active = 0u;
                }
            } else {
                s_seq_next_send_ms = now_ms + m->min_gap_ms;
            }
        }
    }

    if (s_seq_cycle_active != 0u &&
        s_seq_wait_reply == 0u &&
        s_seq_idx < 6u &&
        now_ms >= s_seq_next_send_ms) {
        const BusMotorCfg_t *m = &kBusMotors[s_seq_idx];
        if (RS485_Bus_BeginTxRxWindow(m->baud, RS485_SWITCH_TIMEOUT_MS) == HAL_OK) {
            s_switch_ok++;

            if (m->proto == BUS_PROTO_GO) {
                uint8_t fb_fresh = 0u;
                uint32_t old_tick = 0u;
                uint32_t fb_tick_ms = 0u;
                float here_rotor_rad = 0.0f;
                float cmd_output_deg = 0.0f;
                uint8_t mode = s_mode_idx[s_seq_idx];
                (void)MotorRx_GetLastTickMs(m->id, &old_tick);
                s_seq_pre_tick_ms = old_tick;

                if (MotorRx_GetLastTickMs(m->id, &fb_tick_ms) &&
                    MotorRx_GetLastPosRad(m->id, &here_rotor_rad) &&
                    now_ms >= fb_tick_ms &&
                    (now_ms - fb_tick_ms) <= GO_FB_STALE_MS) {
                    fb_fresh = 1u;
                }

                if (s_hold_enabled[s_seq_idx] == 0u) {
                    motor_traj_reset(s_seq_idx);
                    motor_safe_idle(m->id);
                } else {
                    const MotorModeProfile_t *p = profile_by_mode(s_mode_idx[s_seq_idx]);
                    float goal_rotor_rad;

                    if (mode >= MOTOR_MODE_PROFILE_COUNT) {
                        mode = 0u;
                    }
                    {
                        uint8_t trace_flags = 0u;
#if MOTOR_GO_TRAJ_TRACE
                        if (s_hold_enabled[s_seq_idx] != 0u) {
                            trace_flags |= NZ001_GO_TRAJ_FLAG_HOLD;
                        }
#endif
                        cmd_output_deg = motor_traj_step_deg(s_seq_idx,
                                                         mode,
                                                         s_target_deg[s_seq_idx],
                                                         fb_fresh,
                                                         go_pos_rad_to_deg(here_rotor_rad / GO_RATIO),
                                                         now_ms,
                                                         trace_flags,
                                                         0.0f);
                    }
                    goal_rotor_rad = deg_to_rad(cmd_output_deg) * GO_RATIO;

                    if (fb_fresh != 0u) {
                        /* 选与当前转子位置最接近的目标，避免小偏差导致转一整圈 */
                        const float rev_rotor_rad = 2.0f * 3.1415926f * GO_RATIO;
                        float n_float = (here_rotor_rad - goal_rotor_rad) / rev_rotor_rad;
                        int n = (int)(n_float >= 0.0f ? n_float + 0.5f : n_float - 0.5f);
                        goal_rotor_rad += (float)n * rev_rotor_rad;
                    }
                    if (fb_fresh != 0u) {
                        float fb_deg = go_pos_rad_to_deg(here_rotor_rad / GO_RATIO);
                        float diff = wrap_diff_deg(cmd_output_deg - fb_deg);
                        if (absf(diff) >= MOTION_POS_DEADZONE_DEG) {
                            MotorBusCtrl_NotifyMotionCmd(s_seq_idx,
                                (diff > 0.0f) ? MOTOR_MOTION_DIR_POS : MOTOR_MOTION_DIR_NEG);
                        } else {
                            MotorBusCtrl_ClearMotionIntent(s_seq_idx);
                        }
                    }
                    MotorCmd_PackAndMaybeSend(m->id, /*status*/1u,
                                              /*T*/ p->go_torque_nm,
                                              /*W*/ p->go_w_rad_s,
                                              /*Pos*/ goal_rotor_rad,
                                              /*Kp*/ p->go_kp,
                                              /*Kw*/ p->go_kw);
                }
                s_seq_wait_reply = 1u;
                s_seq_wait_start_ms = now_ms;
            } else {
                const MotorModeProfile_t *p = profile_by_mode(s_mode_idx[s_seq_idx]);
                LK_Status_t st;
                uint8_t spinDir = 0u;

                if (LK_Status1NeedsPoll(m->id, now_ms) != 0u) {
                    if (LK_GetLastStatus(m->id, &st)) {
                        s_seq_pre_tick_ms = st.status1_tick_ms;
                    } else {
                        s_seq_pre_tick_ms = 0u;
                    }
                    s_seq_lk_status1_sent = 1u;
                    LK_SendReadStatus1(m->id);
                    s_seq_wait_reply = 1u;
                    s_seq_wait_start_ms = now_ms;
                    RS485_Bus_EndWindow();
                    return;
                }

                if (s_hold_enabled[s_seq_idx] == 0u) {
                    motor_traj_reset(s_seq_idx);
                    if (LK_GetLastStatus(m->id, &st)) {
                        s_seq_pre_tick_ms = st.tick_ms;
                    } else {
                        s_seq_pre_tick_ms = 0u;
                    }
                    if (s_lk_release_stop_pending[s_seq_idx] != 0u) {
                        /* 释放：Stop 仅发一次，不等待回包（0x81 不刷新 Status2） */
                        LK_SendStop(m->id);
                        s_lk_release_stop_pending[s_seq_idx] = 0u;
                        s_seq_wait_reply = 0u;
                        s_seq_retry = 0u;
                        s_seq_motor_ok[s_seq_idx]++;
                        s_seq_idx++;
                        s_seq_next_send_ms = now_ms + m->min_gap_ms;
                        if (s_seq_idx >= 6u) {
                            print_pos_snapshot(s_seq_cycle_id);
                            s_seq_cycle_active = 0u;
                        }
                    } else {
                        s_seq_lk_query_sent = 1u;
                        LK_SendReadStatus2(m->id);
                        s_seq_wait_reply = 1u;
                        s_seq_wait_start_ms = now_ms;
                    }
                } else if (LK_GetLastStatus(m->id, &st)) {
                    uint8_t fb_fresh = motor_lk_status2_fresh(&st, now_ms);
                    float curr_deg = lk_encoder_to_deg(m->id, st.encoder);
                    float tgt_deg;
                    float remain_tgt;
                    float cmd_deg;
                    float diff_cmd;
                    uint8_t need_pos;
                    uint16_t angle_x100;
                    uint32_t lk_speed_x100;

                    if (fb_fresh != 0u) {
                        seq_store_angle(s_seq_idx, curr_deg, st.tick_ms);
                    }
                    s_seq_pre_tick_ms = st.tick_ms;

                    if (s_lk_hold_latch_pending[s_seq_idx] != 0u) {
                        s_target_deg[s_seq_idx] = curr_deg;
                        s_lk_hold_latch_pending[s_seq_idx] = 0u;
                    }
                    tgt_deg = wrap_deg_0_360(s_target_deg[s_seq_idx]);
                    remain_tgt = wrap_diff_deg(tgt_deg - curr_deg);
#if LK_TRAJ_ENABLE
                    {
                        float v_max_lk;
                        uint8_t mode = s_mode_idx[s_seq_idx];
                        if (mode >= MOTOR_MODE_PROFILE_COUNT) {
                            mode = 0u;
                        }
                        v_max_lk = (float)p->lk_max_speed_dps_x100 / 100.0f;
                        cmd_deg = motor_traj_step_deg(s_seq_idx,
                                                      mode,
                                                      tgt_deg,
                                                      fb_fresh,
                                                      curr_deg,
                                                      now_ms,
                                                      0u,
                                                      v_max_lk);
                        diff_cmd = wrap_diff_deg(cmd_deg - curr_deg);
                        lk_speed_x100 = lk_traj_speed_x100(p, motor_traj_vel_dps(s_seq_idx));
                    }
#else
                    /* LK 插值关闭：直接发目标角，方向由最短路径误差决定。 */
                    (void)fb_fresh;
                    motor_traj_reset(s_seq_idx);
                    cmd_deg = tgt_deg;
                    diff_cmd = remain_tgt;
                    lk_speed_x100 = p->lk_max_speed_dps_x100;
#endif
                    need_pos =
                        (s_lk_reengage_pending[s_seq_idx] != 0u) ? 1u :
                        ((remain_tgt <= -LK_DEADZONE_DEG || remain_tgt >= LK_DEADZONE_DEG) ? 1u : 0u);

                    if (need_pos == 0u) {
                        /* 死区内不发 0xA6，但仍 ReadStatus2 保持 encoder/iq 新鲜 */
                        MotorBusCtrl_ClearMotionIntent(s_seq_idx);
                        s_seq_lk_query_sent = 1u;
                        LK_SendReadStatus2(m->id);
                        s_seq_wait_reply = 1u;
                        s_seq_wait_start_ms = now_ms;
                    } else {
                        angle_x100 = deg_to_x100(cmd_deg);
                        spinDir = LK_SpinDirForWrappedDiff(diff_cmd);
                        MotorBusCtrl_NotifyMotionCmd(s_seq_idx,
                            (remain_tgt >= 0.0f) ? MOTOR_MOTION_DIR_POS : MOTOR_MOTION_DIR_NEG);
                        LK_SendSingleTurnPos2(m->id, spinDir, angle_x100, lk_speed_x100);
                        s_seq_wait_reply = 1u;
                        s_seq_wait_start_ms = now_ms;
                    }
                } else {
                    s_seq_pre_tick_ms = 0u;
                    s_seq_lk_query_sent = 1u;
                    LK_SendReadStatus2(m->id);
                    s_seq_wait_reply = 1u;
                    s_seq_wait_start_ms = now_ms;
                }
            }

            RS485_Bus_EndWindow();
        } else {
            s_switch_fail++;
            s_seq_next_send_ms = now_ms + 1u;
        }
    }

    if (now_ms - s_t_last_diag >= 1000u) {
        s_t_last_diag = now_ms;
    }
}
