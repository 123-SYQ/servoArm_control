/**
 * @file knob_bridge.c
 * @brief 旋钮 STS 与远程电机 slot 的双向桥接（owner 状态机）
 * @note 编译开关 NZ001_KNOB_BRIDGE_ENABLE 见 knob_bridge.h；=0 时仅保留空桩 API。
 */
#include "knob_bridge.h"
#include "dbg_cli.h"
#include "debug_softuart.h"
#include "proto_motor_master.h"
#include "nz001_proto.h"
#include "stm32f1xx_hal.h"
#include <string.h>

#if NZ001_KNOB_BRIDGE_ENABLE

#ifndef KNOB_BRIDGE_PERIOD_MS
#define KNOB_BRIDGE_PERIOD_MS  100u
#endif

#ifndef KNOB_BRIDGE_MOVE_THR_DEG
#define KNOB_BRIDGE_MOVE_THR_DEG  1.0f
#endif
 
#ifndef KNOB_BRIDGE_CMD_ARM_MS
#define KNOB_BRIDGE_CMD_ARM_MS  180u
#endif

#ifndef KNOB_BRIDGE_SEND_DEADZONE_DEG
#define KNOB_BRIDGE_SEND_DEADZONE_DEG  0.5f
#endif

#ifndef KNOB_BRIDGE_KNOB_INPUT_THR_DEG
#define KNOB_BRIDGE_KNOB_INPUT_THR_DEG  1.0f
#endif

#ifndef KNOB_BRIDGE_MOTOR_FEEDBACK_THR_DEG
#define KNOB_BRIDGE_MOTOR_FEEDBACK_THR_DEG  0.6f
#endif

#ifndef KNOB_BRIDGE_OWNER_MOTOR_HOLD_MS
#define KNOB_BRIDGE_OWNER_MOTOR_HOLD_MS  380u
#endif

#ifndef KNOB_BRIDGE_OWNER_KNOB_HOLD_MS
#define KNOB_BRIDGE_OWNER_KNOB_HOLD_MS  240u
#endif

#ifndef KNOB_BRIDGE_OWNER_FEEDBACK_HOLD_MS
#define KNOB_BRIDGE_OWNER_FEEDBACK_HOLD_MS  320u
#endif

#ifndef KNOB_BRIDGE_SETTLE_THR_DEG
#define KNOB_BRIDGE_SETTLE_THR_DEG  1.2f
#endif

#ifndef KNOB_BRIDGE_SETTLE_KNOB_THR_DEG
#define KNOB_BRIDGE_SETTLE_KNOB_THR_DEG  2.0f
#endif

#ifndef KNOB_BRIDGE_SETTLE_STABLE_MS
#define KNOB_BRIDGE_SETTLE_STABLE_MS  120u
#endif

#ifndef KNOB_BRIDGE_DEBUG_REFRESH_MS
#define KNOB_BRIDGE_DEBUG_REFRESH_MS  300u
#endif

#ifndef KNOB_BRIDGE_FOLLOW_SPEED
#define KNOB_BRIDGE_FOLLOW_SPEED  1000u
#endif

#ifndef KNOB_BRIDGE_MOTOR_MODE
#define KNOB_BRIDGE_MOTOR_MODE  1u
#endif

#ifndef KNOB_BRIDGE_MOTOR_STATE_MAX_AGE_MS
#define KNOB_BRIDGE_MOTOR_STATE_MAX_AGE_MS  500u
#endif

typedef enum {
    KNOB_BRIDGE_OWNER_OFF = 0,
    KNOB_BRIDGE_OWNER_IDLE,
    KNOB_BRIDGE_OWNER_MOTOR,
    KNOB_BRIDGE_OWNER_KNOB,
    KNOB_BRIDGE_OWNER_BLOCKED,
} knob_bridge_owner_t;

typedef enum {
    KNOB_BRIDGE_MOTOR_SRC_NONE = 0,
    KNOB_BRIDGE_MOTOR_SRC_CMD,
    KNOB_BRIDGE_MOTOR_SRC_FEEDBACK,
} knob_bridge_motor_src_t;

/** knob 通道 i (STS ID i+1) -> motor slot（slotN 对应第 N+1 号旋钮） */
static const uint8_t s_knob_ch_to_slot[KNOB_SERVO_N] = { 0u, 1u, 2u, 3u, 4u, 5u };

static knob_servo_t *s_ks;
static uint8_t        s_armed_slots;
static uint8_t        s_owner[KNOB_SERVO_N];
static float          s_prev_knob_deg[KNOB_SERVO_N];
static float          s_prev_motor_rel[KNOB_SERVO_N];
static float          s_goal_rel_deg[KNOB_SERVO_N];
static float          s_last_sent_knob_deg[KNOB_SERVO_N];
static uint32_t       s_last_knob_cmd_ms[KNOB_SERVO_N];
static uint32_t       s_last_ext_cmd_ms[KNOB_SERVO_N];
static uint32_t       s_last_feedback_move_ms[KNOB_SERVO_N];
static uint32_t       s_settle_since_ms[KNOB_SERVO_N];
static uint8_t        s_motor_src[KNOB_SERVO_N];
static uint8_t        s_prev_valid[KNOB_SERVO_N];
static uint32_t       s_last_service_ms;
static uint8_t        s_poll_slot;
static uint32_t       s_last_poll_ms;
static uint8_t        s_debug_log;
static uint32_t       s_last_debug_dump_ms;
static uint8_t        s_sm_event_pending;
static const char    *s_sm_event;
static uint32_t       s_cli_knob_hold_until_ms;

static float bridge_absf(float x)
{
    return (x >= 0.0f) ? x : -x;
}

static float bridge_wrap_diff_deg(float diff_deg)
{
    while (diff_deg > 180.0f) {
        diff_deg -= 360.0f;
    }
    while (diff_deg <= -180.0f) {
        diff_deg += 360.0f;
    }
    return diff_deg;
}

static float bridge_wrap_deg_0_360(float deg)
{
    while (deg >= 360.0f) {
        deg -= 360.0f;
    }
    while (deg < 0.0f) {
        deg += 360.0f;
    }
    return deg;
}

static float bridge_deg_x100_to_f(int32_t deg_x100)
{
    return (float)deg_x100 / 100.0f;
}

static int32_t bridge_deg_f_to_x100(float deg)
{
    if (deg >= 0.0f) {
        return (int32_t)(deg * 100.0f + 0.5f);
    }
    return (int32_t)(deg * 100.0f - 0.5f);
}

static char bridge_owner_char(uint8_t owner)
{
    switch (owner) {
    case KNOB_BRIDGE_OWNER_IDLE: return 'I';
    case KNOB_BRIDGE_OWNER_MOTOR: return 'M';
    case KNOB_BRIDGE_OWNER_KNOB: return 'K';
    case KNOB_BRIDGE_OWNER_BLOCKED: return 'B';
    default: return '-';
    }
}

static char bridge_src_char(uint8_t ch)
{
    if (ch >= KNOB_SERVO_N) {
        return '-';
    }
    if (s_owner[ch] != KNOB_BRIDGE_OWNER_MOTOR) {
        return '-';
    }
    if (s_motor_src[ch] == KNOB_BRIDGE_MOTOR_SRC_CMD) {
        return 'c';
    }
    if (s_motor_src[ch] == KNOB_BRIDGE_MOTOR_SRC_FEEDBACK) {
        return 'f';
    }
    return '?';
}

static void bridge_debug_print_err_list(const float err[KNOB_SERVO_N], uint8_t err_valid_mask)
{
    uint8_t ch;

    for (ch = 0u; ch < KNOB_SERVO_N; ch++) {
        if (ch > 0u) {
            DBG_UART_PutString(",");
        }
        if ((err_valid_mask & (uint8_t)(1u << ch)) == 0u) {
            DBG_UART_PutString("-");
        } else {
            DBG_UART_Printf("%.1f", (double)err[ch]);
        }
    }
}

static uint8_t bridge_slot_to_ch(uint8_t slot, uint8_t *ch_out)
{
    uint8_t ch;
    if (ch_out == NULL || slot >= KNOB_SERVO_N) {
        return 0u;
    }
    for (ch = 0u; ch < KNOB_SERVO_N; ch++) {
        if (s_knob_ch_to_slot[ch] == slot) {
            *ch_out = ch;
            return 1u;
        }
    }
    return 0u;
}

static uint8_t bridge_robot_force_follow(void)
{
    Nz001RobotStatePayload robot;

    if (ProtoMotor_MasterGetRobotState(&robot) == 0u) {
        return 0u;
    }
    if ((robot.status & NZ001_ROBOT_ST_ESTOP) != 0u) {
        return 1u;
    }
    if ((robot.status & NZ001_ROBOT_ST_DANGER) != 0u) {
        return 1u;
    }
    return 0u;
}

static uint8_t bridge_slot_armed(uint8_t slot)
{
    if (slot >= KNOB_SERVO_N) {
        return 0u;
    }
    if ((s_armed_slots & (uint8_t)(1u << slot)) == 0u) {
        return 0u;
    }
    return DbgCli_MotorZeroValid(slot);
}

static uint8_t bridge_read_motor_rel(uint8_t slot, float *motor_rel_out)
{
    Nz001MotorStateItem st;
    float zero;

    if (motor_rel_out == NULL || slot >= KNOB_SERVO_N) {
        return 0u;
    }
    if (!DbgCli_MotorZeroValid(slot)) {
        return 0u;
    }
    if (ProtoMotor_MasterGetMotorStateIfFresh(slot,
                                              &st,
                                              KNOB_BRIDGE_MOTOR_STATE_MAX_AGE_MS) == 0u) {
        return 0u;
    }
    if ((st.flags & NZ001_MOTOR_ST_VALID) == 0u) {
        return 0u;
    }
    if ((st.flags & NZ001_MOTOR_ST_STALE) != 0u) {
        return 0u;
    }

    zero = DbgCli_MotorZeroDeg(slot);
    *motor_rel_out = bridge_wrap_diff_deg(st.pos_deg - zero);
    return 1u;
}

static uint8_t bridge_force_follow(uint8_t slot, const Nz001MotorStateItem *st)
{
    if (st != NULL && (st->flags & NZ001_MOTOR_ST_DANGER) != 0u) {
        return 1u;
    }
    if (bridge_robot_force_follow() != 0u) {
        return 1u;
    }
    if (DbgCli_IsSlotKnobMasterBlocked(slot) != 0u) {
        return 1u;
    }
    return 0u;
}

static void bridge_set_owner(uint8_t ch, uint8_t owner, uint32_t now_ms, const char *reason)
{
    (void)now_ms;
    if (ch >= KNOB_SERVO_N) {
        return;
    }
    if (s_owner[ch] == owner) {
        return;
    }
    if (s_debug_log != 0u) {
        s_sm_event_pending = 1u;
        s_sm_event = (reason != NULL) ? reason : "-";
    }
    s_owner[ch] = owner;
    s_settle_since_ms[ch] = 0u;
}

static uint8_t bridge_settled(uint8_t ch, uint32_t now_ms, float motor_rel, float goal_rel, float knob_rel)
{
    float e_motor;
    float e_knob;
    if (ch >= KNOB_SERVO_N) {
        return 0u;
    }
    e_motor = bridge_absf(bridge_wrap_diff_deg(motor_rel - goal_rel));
    e_knob = bridge_absf(bridge_wrap_diff_deg(knob_rel - goal_rel));
    if (e_motor <= KNOB_BRIDGE_SETTLE_THR_DEG &&
        e_knob <= KNOB_BRIDGE_SETTLE_KNOB_THR_DEG) {
        if (s_settle_since_ms[ch] == 0u) {
            s_settle_since_ms[ch] = now_ms;
            return 0u;
        }
        if ((uint32_t)(now_ms - s_settle_since_ms[ch]) >= (uint32_t)KNOB_BRIDGE_SETTLE_STABLE_MS) {
            return 1u;
        }
        return 0u;
    }
    s_settle_since_ms[ch] = 0u;
    return 0u;
}

static uint8_t bridge_ext_cmd_active(uint8_t ch, uint32_t now_ms, float motor_rel)
{
    uint8_t active;
    if (ch >= KNOB_SERVO_N) {
        return 0u;
    }
    active = ((uint32_t)(now_ms - s_last_ext_cmd_ms[ch]) <= (uint32_t)KNOB_BRIDGE_OWNER_MOTOR_HOLD_MS) ? 1u : 0u;
    if (active != 0u) {
        return 1u;
    }
    if (s_owner[ch] == KNOB_BRIDGE_OWNER_MOTOR &&
        s_motor_src[ch] == KNOB_BRIDGE_MOTOR_SRC_CMD) {
        /* 显式外部命令路径：未接近目标前维持 CMD 主导，避免仅靠时间窗提前退出。 */
        float e_cmd = bridge_absf(bridge_wrap_diff_deg(motor_rel - s_goal_rel_deg[ch]));
        if (e_cmd > KNOB_BRIDGE_SETTLE_THR_DEG) {
            return 1u;
        }
    }
    return 0u;
}

static uint8_t bridge_debug_sm(uint32_t now_ms,
                               uint8_t valid_mask,
                               const char *event,
                               const float dbg_em[KNOB_SERVO_N],
                               const float dbg_ek[KNOB_SERVO_N],
                               uint8_t dbg_err_valid_mask)
{
#if DBG_CLI_KNOB_BRIDGE_LOG
    if (s_debug_log == 0u || event == NULL) {
        return 0u;
    }
    if ((uint32_t)(now_ms - s_last_debug_dump_ms) < (uint32_t)KNOB_BRIDGE_DEBUG_REFRESH_MS) {
        return 0u;
    }
    s_last_debug_dump_ms = now_ms;
    DBG_UART_Printf("[KBR][SM] o=%c%c%c%c%c%c s=%c%c%c%c%c%c vm=0x%02X ev=%s em=",
                    bridge_owner_char(s_owner[0]),
                    bridge_owner_char(s_owner[1]),
                    bridge_owner_char(s_owner[2]),
                    bridge_owner_char(s_owner[3]),
                    bridge_owner_char(s_owner[4]),
                    bridge_owner_char(s_owner[5]),
                    bridge_src_char(0u),
                    bridge_src_char(1u),
                    bridge_src_char(2u),
                    bridge_src_char(3u),
                    bridge_src_char(4u),
                    bridge_src_char(5u),
                    (unsigned)valid_mask,
                    event);
    bridge_debug_print_err_list(dbg_em, dbg_err_valid_mask);
    DBG_UART_PutString(" ek=");
    bridge_debug_print_err_list(dbg_ek, dbg_err_valid_mask);
    DBG_UART_PutString("\r\n");
    return 1u;
#else
    (void)now_ms;
    (void)valid_mask;
    (void)event;
    (void)dbg_em;
    (void)dbg_ek;
    (void)dbg_err_valid_mask;
    return 0u;
#endif
}

static void bridge_poll_motor_states(uint32_t now_ms)
{
    if ((uint32_t)(now_ms - s_last_poll_ms) < (uint32_t)KNOB_BRIDGE_PERIOD_MS) {
        return;
    }
    s_last_poll_ms = now_ms;
    (void)ProtoMotor_MasterRequestMotorState(s_poll_slot);
    s_poll_slot = (uint8_t)((s_poll_slot + 1u) % KNOB_SERVO_N);
}

static void bridge_apply_knob_outputs(const uint16_t rel_cmd[KNOB_SERVO_N],
                                      uint8_t need_locked,
                                      uint32_t now_ms)
{
    if (s_ks == NULL) {
        return;
    }

    if (need_locked != 0u) {
        if (s_ks->mode != KNOB_MODE_LOCKED) {
            knob_set_mode(s_ks, KNOB_MODE_LOCKED);
        }
        (void)knob_locked_write_rel(s_ks,
                                    rel_cmd,
                                    0u,
                                    (uint16_t)KNOB_BRIDGE_FOLLOW_SPEED);
    } else if (s_ks->mode != KNOB_MODE_MANUAL) {
        if (s_cli_knob_hold_until_ms != 0u &&
            (int32_t)(now_ms - s_cli_knob_hold_until_ms) < 0) {
            return;
        }
        knob_set_mode(s_ks, KNOB_MODE_MANUAL);
    }
}

void KnobBridge_Init(knob_servo_t *ks)
{
    s_ks = ks;
    s_armed_slots = 0u;
    s_last_service_ms = 0u;
    s_poll_slot = 0u;
    s_last_poll_ms = 0u;
    s_debug_log = 0u;
    s_last_debug_dump_ms = 0u;
    s_sm_event_pending = 0u;
    s_sm_event = NULL;
    s_cli_knob_hold_until_ms = 0u;
    memset(s_owner, 0, sizeof(s_owner));
    memset(s_prev_knob_deg, 0, sizeof(s_prev_knob_deg));
    memset(s_prev_motor_rel, 0, sizeof(s_prev_motor_rel));
    memset(s_goal_rel_deg, 0, sizeof(s_goal_rel_deg));
    memset(s_last_sent_knob_deg, 0, sizeof(s_last_sent_knob_deg));
    memset(s_last_knob_cmd_ms, 0, sizeof(s_last_knob_cmd_ms));
    memset(s_last_ext_cmd_ms, 0, sizeof(s_last_ext_cmd_ms));
    memset(s_last_feedback_move_ms, 0, sizeof(s_last_feedback_move_ms));
    memset(s_settle_since_ms, 0, sizeof(s_settle_since_ms));
    memset(s_motor_src, 0, sizeof(s_motor_src));
    memset(s_prev_valid, 0, sizeof(s_prev_valid));
}

void KnobBridge_OnSlotHomed(uint8_t slot)
{
    uint8_t ch;
    if (slot >= KNOB_SERVO_N) {
        return;
    }
    s_armed_slots |= (uint8_t)(1u << slot);
    if (bridge_slot_to_ch(slot, &ch) != 0u) {
        s_owner[ch] = KNOB_BRIDGE_OWNER_IDLE;
    }
}

void KnobBridge_DisarmSlot(uint8_t slot)
{
    uint8_t ch;

    if (slot >= KNOB_SERVO_N) {
        return;
    }
    s_armed_slots &= (uint8_t)~(uint8_t)(1u << slot);
    for (ch = 0u; ch < KNOB_SERVO_N; ch++) {
        if (s_knob_ch_to_slot[ch] == slot) {
            s_owner[ch] = KNOB_BRIDGE_OWNER_OFF;
            s_prev_valid[ch] = 0u;
            s_settle_since_ms[ch] = 0u;
            s_motor_src[ch] = KNOB_BRIDGE_MOTOR_SRC_NONE;
        }
    }
}

void KnobBridge_OnMotorTarget(uint8_t slot, float target_raw_deg)
{
    uint8_t ch;
    float goal;
    if (slot >= KNOB_SERVO_N || !DbgCli_MotorZeroValid(slot)) {
        return;
    }
    if (bridge_slot_to_ch(slot, &ch) == 0u) {
        return;
    }
    goal = bridge_wrap_diff_deg(target_raw_deg - DbgCli_MotorZeroDeg(slot));
    s_goal_rel_deg[ch] = goal;
    s_last_ext_cmd_ms[ch] = HAL_GetTick();
    s_motor_src[ch] = KNOB_BRIDGE_MOTOR_SRC_CMD;
}

void KnobBridge_SetDebugLog(uint8_t enable)
{
    s_debug_log = (enable != 0u) ? 1u : 0u;
#if DBG_CLI_KNOB_BRIDGE_LOG
    if (s_debug_log != 0u) {
        s_last_debug_dump_ms = 0u;
        DBG_UART_Printf("[KBR] log on\r\n");
    } else {
        DBG_UART_Printf("[KBR] log off\r\n");
    }
#endif
}

uint8_t KnobBridge_GetDebugLog(void)
{
    return s_debug_log;
}

static uint8_t bridge_owner_by_slot(uint8_t slot)
{
    uint8_t ch;

    if (slot >= KNOB_SERVO_N) {
        return KNOB_BRIDGE_OWNER_OFF;
    }
    if (bridge_slot_to_ch(slot, &ch) == 0u) {
        return KNOB_BRIDGE_OWNER_OFF;
    }
    return s_owner[ch];
}

char KnobBridge_GetOwnerChar(uint8_t slot)
{
    return bridge_owner_char(bridge_owner_by_slot(slot));
}

uint8_t KnobBridge_IsKnobCliWriteAllowed(uint8_t slot)
{
    uint8_t owner = bridge_owner_by_slot(slot);

    if (owner == KNOB_BRIDGE_OWNER_IDLE || owner == KNOB_BRIDGE_OWNER_KNOB) {
        return 1u;
    }
    return 0u;
}

void KnobBridge_NotifyCliKnobWrite(uint32_t hold_ms)
{
    uint32_t now_ms = HAL_GetTick();

    if (hold_ms == 0u) {
        s_cli_knob_hold_until_ms = 0u;
        return;
    }
    s_cli_knob_hold_until_ms = now_ms + hold_ms;
}

void KnobBridge_Service(uint32_t now_ms)
{
    int32_t  knob_deg_x100[KNOB_SERVO_N];
    uint8_t  motor_ok[KNOB_SERVO_N];
    uint16_t rel_cmd[KNOB_SERVO_N];
    float    dbg_em[KNOB_SERVO_N];
    float    dbg_ek[KNOB_SERVO_N];
    uint8_t  need_locked = 0u;
    uint8_t  ch;
    uint8_t  any_armed = 0u;
    uint8_t  valid_mask = 0u;
    uint8_t  dbg_err_valid_mask = 0u;

    if (s_ks == NULL || s_armed_slots == 0u) {
        return;
    }
    if ((uint32_t)(now_ms - s_last_service_ms) < (uint32_t)KNOB_BRIDGE_PERIOD_MS) {
        return;
    }
    s_last_service_ms = now_ms;

    bridge_poll_motor_states(now_ms);

    if (!knob_manual_read_rel_deg_signed_x100(s_ks, knob_deg_x100)) {
        return;
    }

    memset(motor_ok, 0, sizeof(motor_ok));

    for (ch = 0u; ch < KNOB_SERVO_N; ch++) {
        const uint8_t slot = s_knob_ch_to_slot[ch];
        float knob_now = 0.0f;
        float motor_now = 0.0f;
        float dk = 0.0f;
        float dm = 0.0f;
        Nz001MotorStateItem st;
        uint8_t force_follow = 0u;
        uint8_t ext_active = 0u;
        uint8_t fb_active = 0u;
        uint8_t knob_active = 0u;
        uint8_t owner_now = 0u;

        rel_cmd[ch] = KNOB_REL_SKIP;

        if (!bridge_slot_armed(slot)) {
            s_owner[ch] = KNOB_BRIDGE_OWNER_OFF;
            s_prev_valid[ch] = 0u;
            continue;
        }

        any_armed = 1u;

        if (knob_deg_x100[ch] == KNOB_DEG_SKIP) {
            continue;
        }

        knob_now = bridge_deg_x100_to_f(knob_deg_x100[ch]);
        valid_mask |= (uint8_t)(1u << ch);

        if (ProtoMotor_MasterGetMotorStateIfFresh(slot,
                                                  &st,
                                                  KNOB_BRIDGE_MOTOR_STATE_MAX_AGE_MS) != 0u) {
            motor_ok[ch] = bridge_read_motor_rel(slot, &motor_now);
            force_follow = bridge_force_follow(slot, &st);
        }
        if (motor_ok[ch] == 0u) {
            if (s_owner[ch] == KNOB_BRIDGE_OWNER_OFF) {
                s_owner[ch] = KNOB_BRIDGE_OWNER_IDLE;
            }
            continue;
        }

        if (s_prev_valid[ch] == 0u) {
            s_prev_knob_deg[ch] = knob_now;
            s_prev_motor_rel[ch] = motor_now;
            s_goal_rel_deg[ch] = motor_now;
            s_last_sent_knob_deg[ch] = knob_now;
            s_prev_valid[ch] = 1u;
            s_owner[ch] = KNOB_BRIDGE_OWNER_IDLE;
            s_motor_src[ch] = KNOB_BRIDGE_MOTOR_SRC_NONE;
            continue;
        }

        dk = bridge_absf(bridge_wrap_diff_deg(knob_now - s_prev_knob_deg[ch]));
        dm = bridge_absf(bridge_wrap_diff_deg(motor_now - s_prev_motor_rel[ch]));
        ext_active = bridge_ext_cmd_active(ch, now_ms, motor_now);
        knob_active = (dk > KNOB_BRIDGE_KNOB_INPUT_THR_DEG) ? 1u : 0u;
        owner_now = s_owner[ch];
        if (dm > KNOB_BRIDGE_MOTOR_FEEDBACK_THR_DEG &&
            owner_now != KNOB_BRIDGE_OWNER_KNOB &&
            ext_active == 0u) {
            s_last_feedback_move_ms[ch] = now_ms;
        }
        fb_active = ((uint32_t)(now_ms - s_last_feedback_move_ms[ch]) <= (uint32_t)KNOB_BRIDGE_OWNER_FEEDBACK_HOLD_MS) ? 1u : 0u;

        if (force_follow != 0u) {
            bridge_set_owner(ch, KNOB_BRIDGE_OWNER_BLOCKED, now_ms, "blocked");
            owner_now = s_owner[ch];
            s_motor_src[ch] = KNOB_BRIDGE_MOTOR_SRC_NONE;
        } else if (ext_active != 0u) {
            bridge_set_owner(ch, KNOB_BRIDGE_OWNER_MOTOR, now_ms, "ext_cmd");
            owner_now = s_owner[ch];
            s_motor_src[ch] = KNOB_BRIDGE_MOTOR_SRC_CMD;
        } else if (fb_active != 0u &&
                   owner_now != KNOB_BRIDGE_OWNER_KNOB &&
                   knob_active == 0u) {
            bridge_set_owner(ch, KNOB_BRIDGE_OWNER_MOTOR, now_ms, "motor_move");
            owner_now = s_owner[ch];
            s_motor_src[ch] = KNOB_BRIDGE_MOTOR_SRC_FEEDBACK;
            s_goal_rel_deg[ch] = motor_now;
        } else if (owner_now == KNOB_BRIDGE_OWNER_BLOCKED) {
            bridge_set_owner(ch, KNOB_BRIDGE_OWNER_IDLE, now_ms, "unblock");
            owner_now = s_owner[ch];
            s_motor_src[ch] = KNOB_BRIDGE_MOTOR_SRC_NONE;
        } else if (owner_now == KNOB_BRIDGE_OWNER_OFF) {
            bridge_set_owner(ch, KNOB_BRIDGE_OWNER_IDLE, now_ms, "arm");
            owner_now = s_owner[ch];
            s_motor_src[ch] = KNOB_BRIDGE_MOTOR_SRC_NONE;
        } else if (owner_now == KNOB_BRIDGE_OWNER_IDLE && knob_active != 0u) {
            bridge_set_owner(ch, KNOB_BRIDGE_OWNER_KNOB, now_ms, "knob_move");
            owner_now = s_owner[ch];
            s_motor_src[ch] = KNOB_BRIDGE_MOTOR_SRC_NONE;
        } else if (owner_now == KNOB_BRIDGE_OWNER_MOTOR) {
            float settle_goal = s_goal_rel_deg[ch];
            if (s_motor_src[ch] == KNOB_BRIDGE_MOTOR_SRC_FEEDBACK) {
                settle_goal = motor_now;
                s_goal_rel_deg[ch] = motor_now;
            }
            if (bridge_settled(ch, now_ms, motor_now, settle_goal, knob_now) != 0u) {
                if (knob_active != 0u) {
                    bridge_set_owner(ch, KNOB_BRIDGE_OWNER_KNOB, now_ms, "motor_settled_knob");
                    s_motor_src[ch] = KNOB_BRIDGE_MOTOR_SRC_NONE;
                } else {
                    bridge_set_owner(ch, KNOB_BRIDGE_OWNER_IDLE, now_ms, "motor_settled");
                    s_motor_src[ch] = KNOB_BRIDGE_MOTOR_SRC_NONE;
                }
                owner_now = s_owner[ch];
            }
        } else if (owner_now == KNOB_BRIDGE_OWNER_KNOB) {
            uint8_t knob_hold = ((uint32_t)(now_ms - s_last_knob_cmd_ms[ch]) <= (uint32_t)KNOB_BRIDGE_OWNER_KNOB_HOLD_MS) ? 1u : 0u;
            if (knob_active != 0u) {
                s_settle_since_ms[ch] = 0u;
            } else if (knob_hold == 0u &&
                       bridge_settled(ch, now_ms, motor_now, s_goal_rel_deg[ch], knob_now) != 0u) {
                bridge_set_owner(ch, KNOB_BRIDGE_OWNER_IDLE, now_ms, "knob_settled");
                owner_now = s_owner[ch];
                s_motor_src[ch] = KNOB_BRIDGE_MOTOR_SRC_NONE;
            }
        }

        if (owner_now == KNOB_BRIDGE_OWNER_KNOB) {
            float send_delta = bridge_absf(bridge_wrap_diff_deg(knob_now - s_last_sent_knob_deg[ch]));
            if (send_delta > KNOB_BRIDGE_SEND_DEADZONE_DEG) {
                float target_raw = bridge_wrap_deg_0_360(DbgCli_MotorZeroDeg(slot) + knob_now);
                if (ProtoMotor_MasterSetOne(slot,
                                            target_raw,
                                            (uint8_t)KNOB_BRIDGE_MOTOR_MODE,
                                            1u) != 0u) {
                    s_last_sent_knob_deg[ch] = knob_now;
                    s_last_knob_cmd_ms[ch] = now_ms;
                    s_goal_rel_deg[ch] = knob_now;
                }
            }
        }

        {
            float settle_goal = s_goal_rel_deg[ch];
            uint8_t owner_dbg = s_owner[ch];

            if (owner_dbg == KNOB_BRIDGE_OWNER_MOTOR &&
                s_motor_src[ch] == KNOB_BRIDGE_MOTOR_SRC_FEEDBACK) {
                settle_goal = motor_now;
            } else if (owner_dbg == KNOB_BRIDGE_OWNER_BLOCKED) {
                settle_goal = motor_now;
            }
            if (owner_dbg == KNOB_BRIDGE_OWNER_MOTOR ||
                owner_dbg == KNOB_BRIDGE_OWNER_KNOB ||
                owner_dbg == KNOB_BRIDGE_OWNER_BLOCKED) {
                dbg_em[ch] = bridge_absf(bridge_wrap_diff_deg(motor_now - settle_goal));
                dbg_ek[ch] = bridge_absf(bridge_wrap_diff_deg(knob_now - settle_goal));
                dbg_err_valid_mask |= (uint8_t)(1u << ch);
            }
        }

        s_prev_knob_deg[ch] = knob_now;
        s_prev_motor_rel[ch] = motor_now;
    }

    if (any_armed == 0u) {
        return;
    }

    if (s_debug_log != 0u) {
        if (s_sm_event_pending != 0u) {
            if (bridge_debug_sm(now_ms,
                                valid_mask,
                                s_sm_event,
                                dbg_em,
                                dbg_ek,
                                dbg_err_valid_mask) != 0u) {
                s_sm_event_pending = 0u;
            }
        } else {
            (void)bridge_debug_sm(now_ms,
                                  valid_mask,
                                  "ref",
                                  dbg_em,
                                  dbg_ek,
                                  dbg_err_valid_mask);
        }
    }

    for (ch = 0u; ch < KNOB_SERVO_N; ch++) {
        if (s_owner[ch] == KNOB_BRIDGE_OWNER_MOTOR ||
            s_owner[ch] == KNOB_BRIDGE_OWNER_BLOCKED) {
            need_locked = 1u;
            break;
        }
    }

    for (ch = 0u; ch < KNOB_SERVO_N; ch++) {
        const uint8_t slot = s_knob_ch_to_slot[ch];
        float goal_deg = 0.0f;

        if (!bridge_slot_armed(slot) || knob_deg_x100[ch] == KNOB_DEG_SKIP) {
            rel_cmd[ch] = KNOB_REL_SKIP;
            continue;
        }

        if (s_owner[ch] == KNOB_BRIDGE_OWNER_MOTOR ||
            s_owner[ch] == KNOB_BRIDGE_OWNER_BLOCKED) {
            if (bridge_read_motor_rel(slot, &goal_deg) == 0u) {
                rel_cmd[ch] = KNOB_REL_SKIP;
                continue;
            }
            rel_cmd[ch] = knob_deg_x100_to_rel_signed(bridge_deg_f_to_x100(goal_deg));
        } else if (need_locked != 0u) {
            rel_cmd[ch] = knob_deg_x100_to_rel_signed(knob_deg_x100[ch]);
        } else {
            rel_cmd[ch] = KNOB_REL_SKIP;
        }
    }

    bridge_apply_knob_outputs(rel_cmd, need_locked, now_ms);
}

#else /* !NZ001_KNOB_BRIDGE_ENABLE */

void KnobBridge_Init(knob_servo_t *ks)
{
    (void)ks;
}

void KnobBridge_OnSlotHomed(uint8_t slot)
{
    (void)slot;
}

void KnobBridge_DisarmSlot(uint8_t slot)
{
    (void)slot;
}

void KnobBridge_OnMotorTarget(uint8_t slot, float target_raw_deg)
{
    (void)slot;
    (void)target_raw_deg;
}

void KnobBridge_SetDebugLog(uint8_t enable)
{
    (void)enable;
}

uint8_t KnobBridge_GetDebugLog(void)
{
    return 0u;
}

char KnobBridge_GetOwnerChar(uint8_t slot)
{
    (void)slot;
    return '-';
}

uint8_t KnobBridge_IsKnobCliWriteAllowed(uint8_t slot)
{
    (void)slot;
    return 1u;
}

void KnobBridge_NotifyCliKnobWrite(uint32_t hold_ms)
{
    (void)hold_ms;
}

void KnobBridge_Service(uint32_t now_ms)
{
    (void)now_ms;
}

#endif /* NZ001_KNOB_BRIDGE_ENABLE */
