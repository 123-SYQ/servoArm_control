/**
 * @file dbg_cli.c
 * @brief 软串口命令行：> 前缀；>R / >C 区分信息类与控制类；>log 控制打印掩码；>knob / >log knob 查询总线旋钮舵机
 * @note 软串口 log 编译开关见本文件头、dbg_cli.h（DBG_CLI_DANGER_LOG / DBG_CLI_KNOB_*）、
 *       imu_bus.h、knob_bridge.h（NZ001_KNOB_BRIDGE_ENABLE）。
 */
#ifndef NZ001_HAS_MOTOR
#define NZ001_HAS_MOTOR 0
#endif

/* =============================================================================
 * 软串口 log 编译开关（0=不编入固件，默认省 ROM）
 * DBG_CLI_DANGER_LOG / DBG_CLI_KNOB_LOG / DBG_CLI_KNOB_BRIDGE_LOG 见 dbg_cli.h
 * NZ001_KNOB_BRIDGE_ENABLE 见 knob_bridge.h（旋钮↔电机桥接总开关）
 * -----------------------------------------------------------------------------
 * DBG_CLI_DUMP_RAW_LINE
 *   激活：编译期 =1（无 CLI）；每收到一行命令前 dump。
 *   格式：[CLI rx] len=%u hex: %02X ... ；[CLI rx] txt:...
 * -----------------------------------------------------------------------------
 * DBG_CLI_DEV_SENSOR_STREAM
 *   激活：>dev on → >dev sensor select sN → >dev sensor on → >dev stream 1
 *         → >dev sensor log 1；>log imu_view quat|acc|gyro|angle [acc 0|1]；
 *         >dev sensor cal quat 1（标定期间）；传感器一致性/新鲜度告警（自动）。
 *   格式：[DEV][SENSOR] s%u motor_raw= joint= pair= [p_age c_age skew pa ca]；
 *         [WARN][DEV_SENSOR] stale|sensor_static|ratio_mismatch ...；
 *         >OK imu_view=...；>OK cal quat=%u
 * -----------------------------------------------------------------------------
 * DBG_CLI_DEV_MOTOR_STREAM_LOG
 *   激活：>dev on → >dev sensor select sN → >dev stream 1
 *         → >dev motor log raw 1 | >dev motor log cmd 1 | >dev motor log 1
 *   格式：[DEV][MOTOR][RAW] s%u id%u raw= rel= speed= tau|iq|ibus= mode= flags= age=%lu
 *         [DEV][MOTOR][CMD] s%u id%u rel= target= hold= mode= flags= [LK: raw= tgt_raw= diff= spin= pred=]
 * -----------------------------------------------------------------------------
 * MOTOR_GO_TRAJ_TRACE（见 nz001_proto.h 顶部，默认 0）
 *   激活：主从 nz001_proto.h 改 1，或 Keil Define MOTOR_GO_TRAJ_TRACE=1，整包重编。
 *         >dev on → >dev sensor select sN → >dev motor trace on|off|clear|status|dump
 *   格式：[GO_TR] t= dt= j= id= m= f=0x.. tf= th= cmd= e= L= v= pd=
 * -----------------------------------------------------------------------------
 * DBG_CLI_DEV_GZERO
 *   激活：>dev on → >dev sensor zero set（及 gzero 子命令）。
 *   格式：[DEV][GZERO] joint%u parent= child= zero= off= axis= sign= scale= parent_ax= child_ax=
 *         [DEV][GZERO][ERR] s%u mask= reason= pch= cch= stale= raw= ...（诊断扩展行）
 * -----------------------------------------------------------------------------
 * DBG_CLI_DEV_EXTRA
 *   激活：>dev sensor pair/flash/defaults 等扩展子命令；>dev sensor axis/sign/scale/rawgain；
 *         >log status。
 *   格式：>OK dev sensor axis parent_ax=...；>OK dev sensor sign|scale|rawgain ...；
 *         各子命令 >OK/>ERR 与 [DEV] 状态行（见 cmd_dev_sensor / cmd_log）。
 * -----------------------------------------------------------------------------
 * DBG_CLI_DEV_LIMIT_CLI
 *   激活：>dev sensor limit sample|set|status（输入设定/采样/查询）。
 *   格式：>OK dev sensor limit sample|set|status ...
 *   注：limit on/off/save 与软限位自动触发/保护逻辑始终编入（见 dev_maybe_trigger_fallback_danger）。
 * ============================================================================= */
#ifndef DBG_CLI_DUMP_RAW_LINE
#define DBG_CLI_DUMP_RAW_LINE  0
#endif
#ifndef DBG_CLI_DEV_SENSOR_STREAM
#define DBG_CLI_DEV_SENSOR_STREAM  1
#endif
#ifndef DBG_CLI_DEV_MOTOR_STREAM_LOG
#define DBG_CLI_DEV_MOTOR_STREAM_LOG  0
#endif
#ifndef DBG_CLI_DEV_GZERO
#define DBG_CLI_DEV_GZERO  1
#endif
#ifndef DBG_CLI_DEV_EXTRA
#define DBG_CLI_DEV_EXTRA  1
#endif
#ifndef DBG_CLI_DEV_LIMIT_CLI
#define DBG_CLI_DEV_LIMIT_CLI  0
#endif

#include "dbg_cli.h"
#include "dbg_log.h"
#include "debug_softuart.h"
#include "app_config_store.h"
#include "knob_bridge.h"
#include "imu_bus.h"

#if !NZ001_HAS_MOTOR
#include "link_motor_cli.h"
#include "proto_motor_master.h"
typedef struct {
    float go_torque_nm;
    float go_w_rad_s;
    float go_kp;
    float go_kw;
    uint32_t lk_max_speed_dps_x100;
} MotorModeProfile_t;
#endif

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define DBG_CLI_LINE_MAX  120

#ifndef DBG_CLI_IDLE_GAP_MS
/** 无 CR/LF 时：最后一字节后空闲满该时间（ms）即提交一行 */
#define DBG_CLI_IDLE_GAP_MS  400u
#endif

#ifndef DBG_CLI_KNOB_STREAM_MS
/** >log knob 1 时 [KNOB] 行打印间隔（ms） */
#define DBG_CLI_KNOB_STREAM_MS  250u
#endif

#ifndef DBG_CLI_DEV_MOTOR_STREAM_MS
/** 开发者单电机角度/状态打印间隔（ms） */
#define DBG_CLI_DEV_MOTOR_STREAM_MS  300u
#endif

#ifndef DBG_CLI_DEV_SENSOR_CHECK_MS
/** 开发者传感器一致性检查间隔（ms） */
#define DBG_CLI_DEV_SENSOR_CHECK_MS  400u
#endif

#ifndef DBG_CLI_DEV_SENSOR_WARN_REPEAT_MS
/** 传感器疑似松动告警重复打印最小间隔（ms） */
#define DBG_CLI_DEV_SENSOR_WARN_REPEAT_MS  1000u
#endif

#ifndef DBG_CLI_DEV_SENSOR_STALE_MS
/** 开发者模式下当前 IMU 通道角度数据超过该时间未更新则告警（ms） */
#define DBG_CLI_DEV_SENSOR_STALE_MS  IMU_HEALTH_STALE_MS
#endif

#ifndef DBG_CLI_DEV_MOTOR_MOVE_MIN_DEG
#define DBG_CLI_DEV_MOTOR_MOVE_MIN_DEG  2.0f
#endif

#ifndef DBG_CLI_DEV_SENSOR_MOVE_MIN_DEG
#define DBG_CLI_DEV_SENSOR_MOVE_MIN_DEG  0.3f
#endif

#ifndef DBG_CLI_DEV_SENSOR_WARN_COUNT
#define DBG_CLI_DEV_SENSOR_WARN_COUNT  3u
#endif

#ifndef DBG_CLI_DEV_SENSOR_WARN_MAX_SKEW_MS
/** 方向/比例异常判定允许的最大 parent-child 时间戳偏差（ms） */
#define DBG_CLI_DEV_SENSOR_WARN_MAX_SKEW_MS  200u
#endif

#ifndef DBG_CLI_DEV_GO_RATIO
#define DBG_CLI_DEV_GO_RATIO  6.33f
#endif

#ifndef DBG_CLI_DEV_ZERO_TOL_DEG
#define DBG_CLI_DEV_ZERO_TOL_DEG  10.0f
#endif

#ifndef DBG_CLI_DEV_ZERO_STEP_MAX_DEG
#define DBG_CLI_DEV_ZERO_STEP_MAX_DEG  40.0f
#endif

#ifndef DBG_CLI_DEV_ZERO_CMD_MS
#define DBG_CLI_DEV_ZERO_CMD_MS  200u
#endif

#ifndef DBG_CLI_DEV_ZERO_TIMEOUT_MS
#define DBG_CLI_DEV_ZERO_TIMEOUT_MS  15000u
#endif

#ifndef DBG_CLI_DEV_GZERO_WAIT_MS
#define DBG_CLI_DEV_GZERO_WAIT_MS  2000u
#endif

#ifndef DBG_CLI_DEV_GZERO_RETRY_MS
#define DBG_CLI_DEV_GZERO_RETRY_MS  20u
#endif

#ifndef DBG_CLI_DEV_REMOTE_STATE_TIMEOUT_MS
#define DBG_CLI_DEV_REMOTE_STATE_TIMEOUT_MS  200u
#endif

#ifndef DBG_CLI_DEV_CAL_IMU_WAIT_MS
#define DBG_CLI_DEV_CAL_IMU_WAIT_MS  800u
#endif

#ifndef DBG_CLI_DEV_CAL_IMU_MAX_AGE_MS
#define DBG_CLI_DEV_CAL_IMU_MAX_AGE_MS  150u
#endif

#ifndef DBG_CLI_DEV_CAL_IMU_MAX_SKEW_MS
#define DBG_CLI_DEV_CAL_IMU_MAX_SKEW_MS  100u
#endif

/** home 启动/verify 样本 freshness，与从控 HOME_SAMPLE_MAX_* 对齐 */
#ifndef DBG_CLI_DEV_HOME_SAMPLE_MAX_AGE_MS
#define DBG_CLI_DEV_HOME_SAMPLE_MAX_AGE_MS  300u
#endif
#ifndef DBG_CLI_DEV_HOME_SAMPLE_MAX_SKEW_MS
#define DBG_CLI_DEV_HOME_SAMPLE_MAX_SKEW_MS  DBG_CLI_DEV_CAL_IMU_MAX_SKEW_MS
#endif
#ifndef DBG_CLI_DEV_HOME_START_WAIT_MS
#define DBG_CLI_DEV_HOME_START_WAIT_MS  3000u
#endif
#ifndef DBG_CLI_DEV_HOME_START_RETRY_MS
#define DBG_CLI_DEV_HOME_START_RETRY_MS  DBG_CLI_DEV_GZERO_RETRY_MS
#endif

/** 1=home ABORT/SUCCESS 时打印 HOME_REPORT 探针，用于确认是否 stale report */
#ifndef DBG_CLI_HOME_REPORT_PROBE
#define DBG_CLI_HOME_REPORT_PROBE  1
#endif

#ifndef DBG_CLI_DEV_MODE_COUNT
#define DBG_CLI_DEV_MODE_COUNT  4u
#endif
#ifndef DBG_CLI_DEV_HOME_MODE
#define DBG_CLI_DEV_HOME_MODE  3u
#endif

/** 自动轴线采样：GO 用 mode1（go_kp=0.10，刚度最高） */
#ifndef DBG_CLI_DEV_CAL_AUTO_MODE_GO
#define DBG_CLI_DEV_CAL_AUTO_MODE_GO  1u
#endif
/** 自动轴线采样：LK 用 mode1（lk_max_speed=72000，速度最高） */
#ifndef DBG_CLI_DEV_CAL_AUTO_MODE_LK
#define DBG_CLI_DEV_CAL_AUTO_MODE_LK  1u
#endif
#ifndef DBG_CLI_DEV_CAL_AUTO_SETTLE_MS
#define DBG_CLI_DEV_CAL_AUTO_SETTLE_MS  600u
#endif
#ifndef DBG_CLI_DEV_CAL_AUTO_MOTOR_MOVE_MIN_DEG
#define DBG_CLI_DEV_CAL_AUTO_MOTOR_MOVE_MIN_DEG  1.0f
#endif
/** 电机机械停稳后，等待 IMU 收敛再采样（ms） */
#ifndef DBG_CLI_DEV_CAL_AUTO_SENSOR_SETTLE_MS
#define DBG_CLI_DEV_CAL_AUTO_SENSOR_SETTLE_MS  5000u
#endif
#ifndef DBG_CLI_DEV_CAL_AUTO_TIMEOUT_MS
#define DBG_CLI_DEV_CAL_AUTO_TIMEOUT_MS  120000u
#endif

#define DBG_CLI_DEV_SLOT_NONE  0xFFu
#define DBG_CLI_PARAM_PENDING_NONE   0u
#define DBG_CLI_PARAM_PENDING_MODE   1u
#define DBG_CLI_PARAM_PENDING_FLASH  2u

static char     s_line[DBG_CLI_LINE_MAX + 1u];
static uint16_t s_line_len;
static uint32_t s_line_idle_ref_ms;

static knob_servo_t *s_knob_cli;
static uint8_t       s_knob_raw_stream;

typedef enum {
    DEV_MOTOR_GO = 0,
    DEV_MOTOR_LK = 1
} dev_motor_proto_t;

typedef struct {
    uint8_t id;
    uint8_t imu_ch;
    dev_motor_proto_t proto;
} dev_slot_cfg_t;

static const dev_slot_cfg_t s_dev_slots[6] = {
    {4u, 0u, DEV_MOTOR_GO},
    {5u, 1u, DEV_MOTOR_GO},
    {6u, 2u, DEV_MOTOR_LK},
    {1u, 3u, DEV_MOTOR_LK},
    {2u, 4u, DEV_MOTOR_LK},
    {3u, 5u, DEV_MOTOR_LK},
};

typedef enum {
    DEV_CAL_AUTO_OFF = 0,
    DEV_CAL_AUTO_STEP_CMD,
    DEV_CAL_AUTO_STEP_SETTLE,
    DEV_CAL_AUTO_SENSOR_SETTLE,
    DEV_CAL_AUTO_SAMPLE_SYNC
} dev_cal_auto_phase_t;

typedef struct {
    uint8_t enabled;
    uint8_t slot;          /* DBG_CLI_DEV_SLOT_NONE 或 0..5 */
    uint8_t sensor_on;
    uint8_t sensor_log;
    uint8_t motor_log_raw;
    uint8_t motor_log_cmd;
    /** 1=当 imu_view=acc 时在 [DEV][SENSOR] 行末追加 age/skew/pa/ca */
    uint8_t sensor_acc_detail_log;
    /** axis cal 期间为 1 时在 [DEV][SENSOR] 行末追加 pq/cq */
    uint8_t sensor_cal_quat_log;
    uint8_t prev_valid;
    float   prev_motor_deg;
    float   prev_sensor_deg;
    uint8_t warn_count;
    uint8_t param_pending;
    uint8_t param_pending_mode;
    MotorModeProfile_t param_pending_profile;
    uint8_t motor_zero_valid[6];
    float   motor_zero_deg[6];
    /** bitN=1 表示 jointN 的 ref update 已判定 stale，控制将退化为 joint 参考 */
    uint8_t ref_stale_mask;
    /** bitN=1 表示已为该 joint 发过 fallback danger（防刷屏） */
    uint8_t fallback_danger_sent_mask;
    uint8_t zero_align_active;
    uint8_t zero_align_mode;
    float   zero_align_tol_deg;
    uint32_t zero_align_start_ms;
    uint32_t zero_align_last_cmd_ms;
    uint32_t zero_align_last_status_ms;
    float   home_dbg_start_joint_deg;
    uint32_t last_motor_log_ms;
    uint32_t last_sensor_check_ms;
    uint32_t last_sensor_warn_ms;
    uint32_t last_sensor_stale_warn_ms;
    /** 1= 周期性 [DEV][MOTOR]/[DEV][SENSOR]/[DEV][ZERO] 流式打印；0= 仅保留 >OK/>ERR/[WARN] 等关键输出 */
    uint8_t stream_realtime;
    /** axis cal 期间当前 slot 电机卸力；finish/abort 后恢复卸力前目标 */
    uint8_t cal_motor_unloaded;
    float   cal_saved_target_deg;
    uint8_t cal_saved_mode;
    uint8_t cal_auto_planned;
    int8_t  cal_auto_dir;
    float   cal_auto_step_deg;
    uint8_t cal_auto_count;
    dev_cal_auto_phase_t cal_auto_phase;
    uint8_t cal_auto_sample_idx;
    float   cal_auto_start_raw;
    float   cal_auto_cmd_target;
    float   cal_auto_step_from_raw;
    uint32_t cal_auto_phase_ms;
    uint32_t cal_auto_run_start_ms;
} dev_cli_state_t;

static dev_cli_state_t s_dev;

static void dev_reset_sensor_baseline(void);
#if IMU_AXIS_CAL_ENABLE
static uint8_t dev_cal_motor_unload_begin(void);
#endif
static void dev_cal_motor_unload_end(void);
static uint8_t dev_get_sensor_joint_relative(uint8_t slot, float *joint_rel_deg);
#if IMU_AXIS_CAL_ENABLE
static void dev_cal_auto_reset(void);
static void dev_cal_auto_begin_sensor_settle(uint32_t now_ms);
static void dev_cal_auto_service(void);
static void dev_print_axis_cal_debug(void);
static void dev_print_axis_cal_sample_debug(uint8_t sample_idx);
#endif
static uint8_t dev_get_imu_pair_ages(uint8_t slot,
                                     uint32_t now_ms,
                                     uint32_t *p_age_ms,
                                     uint32_t *c_age_ms,
                                     uint32_t *skew_ms,
                                     uint32_t *parent_ts_ms,
                                     uint32_t *child_ts_ms);
#if !NZ001_HAS_MOTOR
static uint8_t dev_remote_set_command(uint8_t slot, float target_raw_deg, uint8_t mode);
static void dev_soft_limit_sync_ref(uint8_t slot);
#endif

#if !NZ001_HAS_MOTOR
static uint8_t dev_motor_poll_needed(void)
{
    if (s_dev.slot >= 6u) {
        return 0u;
    }
    return (s_dev.sensor_on != 0u
#if DBG_CLI_DEV_MOTOR_STREAM_LOG
            || s_dev.motor_log_raw != 0u
            || s_dev.motor_log_cmd != 0u
#endif
            ) ? 1u : 0u;
}

static void dev_motor_poll_apply(void)
{
    if (dev_motor_poll_needed() != 0u) {
        ProtoMotor_MasterPollSetJoint(s_dev.slot);
    } else {
        ProtoMotor_MasterPollDisable();
    }
}
#endif

static void cli_reply(const char *s)
{
    DBG_UART_PutString(s);
}

static char cli_ascii_tolower(char c)
{
    if (c >= 'A' && c <= 'Z') {
        return (char)(c + ('a' - 'A'));
    }
    return c;
}

static void to_lower_inplace(char *s)
{
    for (; *s; ++s) {
        *s = cli_ascii_tolower(*s);
    }
}

static int parse_onoff(const char *s)
{
    if (s == NULL || *s == '\0') {
        return -1;
    }
    char c = cli_ascii_tolower(s[0]);
    if (c == '1' || c == 'y' || c == 't') {
        return 1;
    }
    if (c == '0' || c == 'n' || c == 'f') {
        return 0;
    }
    if (c == 'o') {
        if ((s[1] == 'n' || s[1] == 'N') && s[2] == '\0') {
            return 1;
        }
        if ((s[1] == 'f' || s[1] == 'F') && s[2] == '\0') {
            return 0;
        }
    }
    return -1;
}

static int split_args(char *buf, char *argv[], int maxargs)
{
    int argc = 0;
    char *p = buf;

    while (*p != '\0' && argc < maxargs) {
        while (*p == ' ' || *p == '\t') {
            *p++ = '\0';
        }
        if (*p == '\0') {
            break;
        }
        argv[argc++] = p;
        while (*p != '\0' && *p != ' ' && *p != '\t') {
            ++p;
        }
    }
    return argc;
}

static float cli_absf(float x)
{
    return (x >= 0.0f) ? x : -x;
}

static float wrap_deg_0_360(float deg)
{
    while (deg >= 360.0f) {
        deg -= 360.0f;
    }
    while (deg < 0.0f) {
        deg += 360.0f;
    }
    return deg;
}

static float wrap_diff_deg(float diff_deg)
{
    while (diff_deg > 180.0f) {
        diff_deg -= 360.0f;
    }
    while (diff_deg <= -180.0f) {
        diff_deg += 360.0f;
    }
    return diff_deg;
}

static uint8_t dev_slot_from_id(uint8_t id)
{
    for (uint8_t i = 0u; i < 6u; i++) {
        if (s_dev_slots[i].id == id) {
            return i;
        }
    }
    return DBG_CLI_DEV_SLOT_NONE;
}

static uint8_t dev_parse_slot_token(const char *s, uint8_t *slot_out)
{
    if (s == NULL || slot_out == NULL) {
        return 0u;
    }

    if (strncmp(s, "slot", 4) == 0) {
        unsigned long v = strtoul(s + 4, NULL, 0);
        if (v < 6u) {
            *slot_out = (uint8_t)v;
            return 1u;
        }
        return 0u;
    }

    if (s[0] == 's' && s[1] != '\0') {
        unsigned long v = strtoul(s + 1, NULL, 0);
        if (v < 6u) {
            *slot_out = (uint8_t)v;
            return 1u;
        }
        return 0u;
    }

    if (strncmp(s, "id", 2) == 0) {
        unsigned long id = strtoul(s + 2, NULL, 0);
        uint8_t slot = dev_slot_from_id((uint8_t)id);
        if (id <= 255u && slot != DBG_CLI_DEV_SLOT_NONE) {
            *slot_out = slot;
            return 1u;
        }
        return 0u;
    }

    unsigned long v = strtoul(s, NULL, 0);
    if (v < 6u) {
        *slot_out = (uint8_t)v;
        return 1u;
    }
    return 0u;
}

static uint8_t dev_get_motor_angle(uint8_t slot, float *angle_deg)
{
    if (angle_deg == NULL || slot >= 6u) {
        return 0u;
    }

#if NZ001_HAS_MOTOR
    const dev_slot_cfg_t *cfg = &s_dev_slots[slot];
    if (cfg->proto == DEV_MOTOR_GO) {
        M8010_Status_t st;
        if (!M8010_GetLastStatus(cfg->id, &st)) {
            return 0u;
        }
        float rotor_deg = ((float)st.pos_q15 * 360.0f) / 32768.0f;
        *angle_deg = wrap_deg_0_360(rotor_deg / DBG_CLI_DEV_GO_RATIO);
        return 1u;
    } else {
        LK_Status_t st;
        if (!LK_GetLastStatus(cfg->id, &st)) {
            return 0u;
        }
        {
            uint32_t cpr = LK_ENCODER_COUNTS_PER_REV;
            if (cpr == 0u) {
                *angle_deg = wrap_deg_0_360((float)st.encoder / 100.0f);
            } else {
                *angle_deg = wrap_deg_0_360(((float)(st.encoder % cpr) * 360.0f) / (float)cpr);
            }
        }
        return 1u;
    }
#else
    Nz001MotorStateItem st;

    if (ProtoMotor_MasterGetMotorStateIfFresh(slot, &st, 0u) != 0u) {
        *angle_deg = wrap_deg_0_360(st.pos_deg);
        return 1u;
    }
    if (!ProtoMotor_MasterFetchMotorState(slot,
                                          (uint32_t)DBG_CLI_DEV_REMOTE_STATE_TIMEOUT_MS,
                                          &st)) {
        return 0u;
    }
    if ((st.flags & NZ001_MOTOR_ST_VALID) == 0u) {
        return 0u;
    }
    *angle_deg = wrap_deg_0_360(st.pos_deg);
    return 1u;
#endif
}

static float dev_motor_display_angle(uint8_t slot, float raw_deg)
{
    if (slot < 6u && s_dev.motor_zero_valid[slot] != 0u) {
        return wrap_diff_deg(raw_deg - s_dev.motor_zero_deg[slot]);
    }
    return raw_deg;
}

static uint8_t dev_get_joint_gain(uint8_t slot, float *gain_out)
{
    ImuJointCalib_t c;
    float gain;

    if (slot >= 6u || gain_out == NULL) {
        return 0u;
    }
    memset(&c, 0, sizeof(c));
    if (!ImuBus_GetJointCalib(slot, &c) || c.sign == 0) {
        return 0u;
    }
    gain = (float)c.sign * c.scale;
    if (cli_absf(gain) < 0.05f) {
        return 0u;
    }
    *gain_out = gain;
    return 1u;
}

static uint8_t dev_estimate_ref_zero_from_joint(uint8_t slot,
                                                float *ref_zero_raw_deg,
                                                float *joint_gain,
                                                float *motor_raw_deg,
                                                float *joint_deg)
{
    float raw = 0.0f;
    float joint = 0.0f;
    float gain = 0.0f;

    if (slot >= 6u || ref_zero_raw_deg == NULL || joint_gain == NULL) {
        return 0u;
    }
    if (!dev_get_motor_angle(slot, &raw) ||
        !dev_get_sensor_joint_relative(slot, &joint) ||
        !dev_get_joint_gain(slot, &gain)) {
        return 0u;
    }

    *ref_zero_raw_deg = wrap_deg_0_360(raw - (joint / gain));
    *joint_gain = gain;
    if (motor_raw_deg != NULL) {
        *motor_raw_deg = raw;
    }
    if (joint_deg != NULL) {
        *joint_deg = joint;
    }
    return 1u;
}

static uint8_t dev_build_control_reference(uint8_t slot,
                                           const char *op_tag,
                                           float *ref_zero_raw_deg,
                                           float *user_to_motor_scale,
                                           uint8_t *fallback_joint_out)
{
    float ref_zero = 0.0f;
    float gain = 0.0f;
    float raw_now = 0.0f;
    float joint_now = 0.0f;
    uint8_t stale = (slot < 6u && (s_dev.ref_stale_mask & (uint8_t)(1u << slot)) != 0u) ? 1u : 0u;

    if (slot >= 6u || ref_zero_raw_deg == NULL || user_to_motor_scale == NULL) {
        return 0u;
    }

    if (slot < 6u && s_dev.motor_zero_valid[slot] != 0u && stale == 0u) {
        *ref_zero_raw_deg = s_dev.motor_zero_deg[slot];
        *user_to_motor_scale = 1.0f;
        if (fallback_joint_out != NULL) {
            *fallback_joint_out = 0u;
        }
        return 1u;
    }

    if (!dev_estimate_ref_zero_from_joint(slot, &ref_zero, &gain, &raw_now, &joint_now)) {
        cli_reply(">ERR dev motor: no valid reference (need home ref or fresh joint+motor)\r\n");
        return 0u;
    }

    *ref_zero_raw_deg = ref_zero;
    *user_to_motor_scale = 1.0f / gain;
    if (fallback_joint_out != NULL) {
        *fallback_joint_out = 1u;
    }
    DBG_UART_Printf(">WARN dev %s: ref unavailable%s, fallback to joint reference (gain=%.3f raw=%.2f joint=%.2f ref_est=%.2f)\r\n",
                    (op_tag != NULL) ? op_tag : "motor",
                    stale != 0u ? "/stale" : "",
                    (double)gain,
                    (double)raw_now,
                    (double)joint_now,
                    (double)ref_zero);
    return 1u;
}

#if IMU_AXIS_CAL_ENABLE

/** HAL_GetTick 差值；若 now < start（同轮主循环 CLI 刚写入 start）则返回 0，避免无符号下溢 */
static uint32_t dev_tick_elapsed_ms(uint32_t start_ms, uint32_t now_ms)
{
    if (start_ms == 0u || now_ms < start_ms) {
        return 0u;
    }
    return (uint32_t)(now_ms - start_ms);
}

static uint8_t dev_wait_fresh_imu_pair(uint8_t slot,
                                       uint32_t parent_ts_before,
                                       uint32_t child_ts_before,
                                       uint32_t timeout_ms,
                                       uint32_t *p_age_ms,
                                       uint32_t *c_age_ms,
                                       uint32_t *skew_ms)
{
    const uint32_t t0 = HAL_GetTick();

    while ((uint32_t)(HAL_GetTick() - t0) < timeout_ms) {
        const uint32_t now = HAL_GetTick();

        ImuBus_Service(now);

        uint32_t pts = 0u;
        uint32_t cts = 0u;
        uint32_t p_age = 0u;
        uint32_t c_age = 0u;
        uint32_t skew = 0u;

        if (!dev_get_imu_pair_ages(slot, now, &p_age, &c_age, &skew, &pts, &cts)) {
            continue;
        }

        if (pts <= parent_ts_before || cts <= child_ts_before) {
            continue;
        }
        if (p_age > (uint32_t)DBG_CLI_DEV_CAL_IMU_MAX_AGE_MS ||
            c_age > (uint32_t)DBG_CLI_DEV_CAL_IMU_MAX_AGE_MS ||
            skew > (uint32_t)DBG_CLI_DEV_CAL_IMU_MAX_SKEW_MS) {
            continue;
        }

        if (p_age_ms != NULL) {
            *p_age_ms = p_age;
        }
        if (c_age_ms != NULL) {
            *c_age_ms = c_age;
        }
        if (skew_ms != NULL) {
            *skew_ms = skew;
        }
        return 1u;
    }

    return 0u;
}

static uint8_t dev_cal_auto_mode_for_slot(uint8_t slot)
{
    if (slot >= 6u) {
        return 0u;
    }
    return (s_dev_slots[slot].proto == DEV_MOTOR_GO) ?
           DBG_CLI_DEV_CAL_AUTO_MODE_GO : DBG_CLI_DEV_CAL_AUTO_MODE_LK;
}

static uint8_t dev_cal_motor_set_raw(uint8_t slot, float raw_deg)
{
    if (slot >= 6u) {
        return 0u;
    }
    const uint8_t mode = dev_cal_auto_mode_for_slot(slot);
    const float target = wrap_deg_0_360(raw_deg);
#if NZ001_HAS_MOTOR
    (void)MotorBusCtrl_SetHoldEnabledById(s_dev_slots[slot].id, 1u);
    return MotorBusCtrl_SetCommandById(s_dev_slots[slot].id, target, mode);
#else
    return dev_remote_set_command(slot, target, mode);
#endif
}

static uint8_t dev_fetch_motor_raw(uint8_t slot,
                                   float *raw_deg,
                                   uint32_t *age_ms,
                                   uint8_t *flags)
{
    if (raw_deg == NULL || slot >= 6u) {
        return 0u;
    }

#if NZ001_HAS_MOTOR
    if (dev_get_motor_angle(slot, raw_deg) == 0u) {
        return 0u;
    }
    if (age_ms != NULL) {
        *age_ms = 0u;
    }
    if (flags != NULL) {
        *flags = 0x01u;
    }
    return 1u;
#else
    Nz001MotorStateItem st;
    if (!ProtoMotor_MasterFetchMotorState(slot,
                                          (uint32_t)DBG_CLI_DEV_REMOTE_STATE_TIMEOUT_MS,
                                          &st)) {
        return 0u;
    }
    if (age_ms != NULL) {
        *age_ms = st.age_ms;
    }
    if (flags != NULL) {
        *flags = st.flags;
    }
    if ((st.flags & NZ001_MOTOR_ST_VALID) == 0u ||
        (st.flags & NZ001_MOTOR_ST_STALE) != 0u) {
        return 0u;
    }
    *raw_deg = wrap_deg_0_360(st.pos_deg);
    return 1u;
#endif
}

static uint8_t dev_cal_auto_safety_check(uint8_t slot, float target_raw_deg)
{
    (void)slot;
    (void)target_raw_deg;
    return 1u;
}

static void dev_cal_auto_reset(void)
{
    s_dev.cal_auto_planned = 0u;
    s_dev.cal_auto_dir = 0;
    s_dev.cal_auto_step_deg = 0.0f;
    s_dev.cal_auto_count = 0u;
    s_dev.cal_auto_phase = DEV_CAL_AUTO_OFF;
    s_dev.cal_auto_sample_idx = 0u;
    s_dev.cal_auto_start_raw = 0.0f;
    s_dev.cal_auto_cmd_target = 0.0f;
    s_dev.cal_auto_step_from_raw = 0.0f;
    s_dev.cal_auto_phase_ms = 0u;
    s_dev.cal_auto_run_start_ms = 0u;
}

static const char *dev_cal_auto_dir_name(int8_t dir)
{
    return (dir > 0) ? "motor_raw++" : "motor_raw--";
}

static uint8_t dev_cal_auto_parse_dir(const char *s, int8_t *dir_out)
{
    if (s == NULL || dir_out == NULL) {
        return 0u;
    }
    if (strcmp(s, "+") == 0 || strcmp(s, "pos") == 0 || strcmp(s, "positive") == 0 ||
        strcmp(s, "fwd") == 0 || strcmp(s, "forward") == 0 || strcmp(s, "+1") == 0 ||
        strcmp(s, "1") == 0) {
        *dir_out = 1;
        return 1u;
    }
    if (strcmp(s, "-") == 0 || strcmp(s, "neg") == 0 || strcmp(s, "negative") == 0 ||
        strcmp(s, "rev") == 0 || strcmp(s, "reverse") == 0 || strcmp(s, "-1") == 0) {
        *dir_out = -1;
        return 1u;
    }
    return 0u;
}

static void dev_cal_auto_abort(const char *reason)
{
    if (s_dev.cal_auto_phase == DEV_CAL_AUTO_OFF) {
        return;
    }
    dev_cal_auto_reset();
    DBG_UART_Printf("[WARN][DEV_CAL_AUTO] aborted slot%u reason=%s\r\n",
                    (unsigned)s_dev.slot,
                    (reason != NULL) ? reason : "unknown");
}

static uint8_t dev_cal_capture_sample(uint8_t slot,
                                      uint32_t now_ms,
                                      float *motor_raw_out,
                                      uint32_t *p_age_ms,
                                      uint32_t *c_age_ms,
                                      uint32_t *skew_ms)
{
    ImuJointCalib_t cal_joint;
    uint32_t parent_ts_before = 0u;
    uint32_t child_ts_before = 0u;
    float motor_raw = 0.0f;

    if (!ImuBus_GetJointCalib(slot, &cal_joint) ||
        !ImuBus_GetQuat(cal_joint.parent_ch, NULL, &parent_ts_before) ||
        !ImuBus_GetQuat(cal_joint.child_ch, NULL, &child_ts_before)) {
        return 0u;
    }
    if (dev_wait_fresh_imu_pair(slot,
                                parent_ts_before,
                                child_ts_before,
                                (uint32_t)DBG_CLI_DEV_CAL_IMU_WAIT_MS,
                                p_age_ms,
                                c_age_ms,
                                skew_ms) == 0u) {
        return 0u;
    }

    now_ms = HAL_GetTick();
    if (!dev_fetch_motor_raw(slot, &motor_raw, NULL, NULL)) {
        return 0u;
    }
    if (ImuBus_AxisCalAddSample(slot,
                                now_ms,
                                (uint32_t)DBG_CLI_DEV_SENSOR_STALE_MS,
                                motor_raw,
                                1u) == 0u) {
        return 0u;
    }
    if (motor_raw_out != NULL) {
        *motor_raw_out = motor_raw;
    }
    return 1u;
}

static void dev_cal_auto_begin_sensor_settle(uint32_t now_ms)
{
    s_dev.cal_auto_phase = DEV_CAL_AUTO_SENSOR_SETTLE;
    s_dev.cal_auto_phase_ms = now_ms;
    DBG_UART_Printf("[CAL_AUTO] sensor settle %ums\r\n",
                    (unsigned)DBG_CLI_DEV_CAL_AUTO_SENSOR_SETTLE_MS);
}

static void dev_cal_auto_finish_success(float spread_max_deg)
{
    float axis[3] = {0.0f, 0.0f, 1.0f};
    uint8_t quality = 0u;

    (void)ImuBus_AxisCalGetLastFit(axis, &spread_max_deg, &quality);
    DBG_UART_Printf(">OK dev sensor cal auto finish joint%u samples=%u axis=%.5f,%.5f,%.5f spread_max=%.2fdeg quality=%s axis_valid=1 (RAM)\r\n",
                    (unsigned)s_dev.slot,
                    (unsigned)s_dev.cal_auto_count,
                    (double)axis[0],
                    (double)axis[1],
                    (double)axis[2],
                    (double)spread_max_deg,
                    (quality == 2u) ? "GOOD" : ((quality == 1u) ? "WARN" : "BAD"));
    dev_print_axis_cal_debug();
    dev_cal_motor_unload_end();
    dev_cal_auto_reset();
}

static void dev_cal_auto_service(void)
{
    const uint32_t now_ms = HAL_GetTick();

    if (s_dev.cal_auto_phase == DEV_CAL_AUTO_OFF ||
        s_dev.slot == DBG_CLI_DEV_SLOT_NONE) {
        return;
    }

    if (dev_tick_elapsed_ms(s_dev.cal_auto_run_start_ms, now_ms) >
        (uint32_t)DBG_CLI_DEV_CAL_AUTO_TIMEOUT_MS) {
        dev_cal_auto_abort("timeout");
        return;
    }

    ImuBus_Service(now_ms);
#if !NZ001_HAS_MOTOR
    ProtoMotor_MasterPollService(now_ms);
#endif

    switch (s_dev.cal_auto_phase) {
    case DEV_CAL_AUTO_STEP_CMD: {
        float here = 0.0f;
        if (!dev_fetch_motor_raw(s_dev.slot, &here, NULL, NULL)) {
            dev_cal_auto_abort("motor_feedback");
            return;
        }
        s_dev.cal_auto_step_from_raw = here;
        if (!dev_cal_auto_safety_check(s_dev.slot, s_dev.cal_auto_cmd_target)) {
            dev_cal_auto_abort("safety");
            return;
        }
        if (!dev_cal_motor_set_raw(s_dev.slot, s_dev.cal_auto_cmd_target)) {
            dev_cal_auto_abort("motor_cmd");
            return;
        }
        s_dev.cal_auto_phase = DEV_CAL_AUTO_STEP_SETTLE;
        s_dev.cal_auto_phase_ms = now_ms;
        DBG_UART_Printf("[CAL_AUTO] step target raw=%.2f mode=%u\r\n",
                        (double)s_dev.cal_auto_cmd_target,
                        (unsigned)dev_cal_auto_mode_for_slot(s_dev.slot));
        return;
    }

    case DEV_CAL_AUTO_STEP_SETTLE:
        if (dev_tick_elapsed_ms(s_dev.cal_auto_phase_ms, now_ms) <
            (uint32_t)DBG_CLI_DEV_CAL_AUTO_SETTLE_MS) {
            return;
        }
        {
            float motor_raw = 0.0f;
            float moved = 0.0f;

            if (!dev_fetch_motor_raw(s_dev.slot, &motor_raw, NULL, NULL)) {
                dev_cal_auto_abort("motor_feedback");
                return;
            }
            moved = wrap_diff_deg(motor_raw - s_dev.cal_auto_step_from_raw);
            if (s_dev.cal_auto_dir > 0) {
                if (moved < DBG_CLI_DEV_CAL_AUTO_MOTOR_MOVE_MIN_DEG) {
                    dev_cal_auto_abort("motor_no_move");
                    return;
                }
            } else if (moved > -DBG_CLI_DEV_CAL_AUTO_MOTOR_MOVE_MIN_DEG) {
                dev_cal_auto_abort("motor_no_move");
                return;
            }
        }
        dev_cal_auto_begin_sensor_settle(now_ms);
        return;

    case DEV_CAL_AUTO_SENSOR_SETTLE:
        if (dev_tick_elapsed_ms(s_dev.cal_auto_phase_ms, now_ms) <
            (uint32_t)DBG_CLI_DEV_CAL_AUTO_SENSOR_SETTLE_MS) {
            return;
        }
        s_dev.cal_auto_phase = DEV_CAL_AUTO_SAMPLE_SYNC;
        return;

    case DEV_CAL_AUTO_SAMPLE_SYNC: {
        float motor_raw = 0.0f;
        uint32_t p_age_ms = 0u;
        uint32_t c_age_ms = 0u;
        uint32_t skew_ms = 0u;

        if (dev_cal_capture_sample(s_dev.slot,
                                   now_ms,
                                   &motor_raw,
                                   &p_age_ms,
                                   &c_age_ms,
                                   &skew_ms) == 0u) {
            dev_cal_auto_abort("sample_failed");
            return;
        }
        DBG_UART_Printf(">OK dev sensor cal auto add %u/%u motor_raw=%.2f p_age=%lu c_age=%lu skew=%lu\r\n",
                        (unsigned)(s_dev.cal_auto_sample_idx + 1u),
                        (unsigned)s_dev.cal_auto_count,
                        (double)motor_raw,
                        (unsigned long)p_age_ms,
                        (unsigned long)c_age_ms,
                        (unsigned long)skew_ms);
        {
            uint8_t count = ImuBus_AxisCalGetCount();
            if (count > 0u) {
                dev_print_axis_cal_sample_debug((uint8_t)(count - 1u));
            }
        }

        s_dev.cal_auto_sample_idx++;
        if (s_dev.cal_auto_sample_idx >= s_dev.cal_auto_count) {
            float spread_max_deg = 0.0f;
            ImuBus_AxisCalPrintVariantReport();
            if (ImuBus_AxisCalFinish(s_dev.slot, &spread_max_deg) == 0u) {
                dev_cal_auto_abort("fit_failed");
                return;
            }
            dev_cal_auto_finish_success(spread_max_deg);
            return;
        }

        s_dev.cal_auto_cmd_target = wrap_deg_0_360(s_dev.cal_auto_start_raw +
            (float)s_dev.cal_auto_dir *
            s_dev.cal_auto_step_deg *
            (float)s_dev.cal_auto_sample_idx);
        s_dev.cal_auto_phase = DEV_CAL_AUTO_STEP_CMD;
        s_dev.cal_auto_phase_ms = now_ms;
        return;
    }

    default:
        dev_cal_auto_abort("bad_phase");
        return;
    }
}

#endif /* IMU_AXIS_CAL_ENABLE */

static uint8_t dev_get_sensor_joint_relative(uint8_t slot, float *joint_rel_deg)
{
    if (joint_rel_deg == NULL || slot >= 6u) {
        return 0u;
    }
    return ImuBus_GetJointAngle(slot,
                                HAL_GetTick(),
                                (uint32_t)DBG_CLI_DEV_SENSOR_STALE_MS,
                                joint_rel_deg);
}

static uint8_t dev_age_from_ts(uint32_t now_ms, uint32_t ts_ms, uint32_t *age_ms)
{
    if (ts_ms == 0u) {
        return 0u;
    }
    if (age_ms != NULL) {
        /* now<ts 视为“刚更新”，按 0ms 处理，避免无符号下溢导致假大值。 */
        *age_ms = (now_ms >= ts_ms) ? (now_ms - ts_ms) : 0u;
    }
    return 1u;
}

/** acc 可读时写 age 并返回 1；不可读返回 0 */
static uint8_t dev_imu_acc_age_ms(uint8_t ch, uint32_t now_ms, uint32_t *age_ms, uint32_t *ts_ms)
{
    const ImuWitData *imu = ImuBus_GetImu(ch);

    if (imu == NULL || imu->ts_acc_ms == 0u) {
        return 0u;
    }
    if (ts_ms != NULL) {
        *ts_ms = imu->ts_acc_ms;
    }
    return dev_age_from_ts(now_ms, imu->ts_acc_ms, age_ms);
}

static uint8_t dev_get_imu_pair_ages(uint8_t slot,
                                     uint32_t now_ms,
                                     uint32_t *p_age_ms,
                                     uint32_t *c_age_ms,
                                     uint32_t *skew_ms,
                                     uint32_t *parent_ts_ms,
                                     uint32_t *child_ts_ms)
{
    ImuJointCalib_t c;
    uint32_t pts = 0u;
    uint32_t cts = 0u;

    if (!ImuBus_GetJointCalib(slot, &c)) {
        return 0u;
    }
    if (!dev_imu_acc_age_ms(c.parent_ch, now_ms, p_age_ms, &pts) ||
        !dev_imu_acc_age_ms(c.child_ch, now_ms, c_age_ms, &cts)) {
        return 0u;
    }

    if (skew_ms != NULL) {
        *skew_ms = (pts >= cts) ? (pts - cts) : (cts - pts);
    }
    if (parent_ts_ms != NULL) {
        *parent_ts_ms = pts;
    }
    if (child_ts_ms != NULL) {
        *child_ts_ms = cts;
    }
    return 1u;
}

typedef struct {
    uint8_t motor_ok;
    uint8_t joint_ok;
    uint8_t pair_ok;
    uint8_t p_age_ok;
    uint8_t c_age_ok;
    uint8_t skew_ok;
    float   motor_deg;
    float   joint_deg;
    float   pair_deg;
    uint32_t p_age_ms;
    uint32_t c_age_ms;
    uint32_t skew_ms;
} dev_sensor_stream_snap_t;

static uint8_t dev_sensor_stream_is_fresh(const dev_sensor_stream_snap_t *snap, uint32_t stale_ms)
{
    if (snap == NULL) {
        return 0u;
    }
    if (snap->p_age_ok == 0u || snap->c_age_ok == 0u) {
        return 0u;
    }
    return (snap->p_age_ms <= stale_ms && snap->c_age_ms <= stale_ms) ? 1u : 0u;
}

static uint8_t dev_get_motor_angle_stream(uint8_t slot, float *angle_deg)
{
#if !NZ001_HAS_MOTOR
    Nz001MotorStateItem st;

    if (angle_deg == NULL || slot >= 6u) {
        return 0u;
    }
    if (ProtoMotor_MasterGetMotorState(slot, &st) != 0u &&
        (st.flags & NZ001_MOTOR_ST_VALID) != 0u) {
        *angle_deg = wrap_deg_0_360(st.pos_deg);
        return 1u;
    }
    return 0u;
#else
    return dev_get_motor_angle(slot, angle_deg);
#endif
}

static void dev_collect_sensor_stream(uint8_t slot,
                                      uint32_t now_ms,
                                      dev_sensor_stream_snap_t *snap)
{
    if (snap == NULL || slot >= 6u) {
        return;
    }

    memset(snap, 0, sizeof(*snap));

    if (dev_get_motor_angle_stream(slot, &snap->motor_deg) != 0u) {
        snap->motor_ok = 1u;
    }

    if (ImuBus_GetJointAngle(slot,
                             now_ms,
                             (uint32_t)DBG_CLI_DEV_SENSOR_STALE_MS,
                             &snap->joint_deg) != 0u) {
        snap->joint_ok = 1u;
    }
    if (ImuBus_GetJointGravityRaw(slot,
                                  now_ms,
                                  (uint32_t)DBG_CLI_DEV_SENSOR_STALE_MS,
                                  &snap->pair_deg) != 0u) {
        snap->pair_ok = 1u;
    }

    {
        ImuJointCalib_t c;

        if (ImuBus_GetJointCalib(slot, &c)) {
            uint32_t pts = 0u;
            uint32_t cts = 0u;
            if (dev_imu_acc_age_ms(c.parent_ch, now_ms, &snap->p_age_ms, &pts) != 0u) {
                snap->p_age_ok = 1u;
            }
            if (dev_imu_acc_age_ms(c.child_ch, now_ms, &snap->c_age_ms, &cts) != 0u) {
                snap->c_age_ok = 1u;
            }
            if (snap->p_age_ok != 0u && snap->c_age_ok != 0u) {
                snap->skew_ok = 1u;
                snap->skew_ms = (pts >= cts) ? (pts - cts) : (cts - pts);
            }
        }
    }
}

#if DBG_CLI_DEV_SENSOR_STREAM

/** 按 imu_view 在 [DEV][SENSOR] 行末追加单路 IMU 字段（pa/ca、pg/cg 等） */
static int dev_append_sensor_imu_field(char *line, size_t cap, int n,
                                       const char *tag, const ImuWitData *imu, uint8_t view)
{
    int add;

    if (n <= 0 || (size_t)n >= cap || tag == NULL) {
        return n;
    }

    if (imu == NULL) {
        add = snprintf(line + n, cap - (size_t)n, " %s=-", tag);
        return (add > 0) ? (n + add) : n;
    }

    switch (view) {
    case IMU_PRINT_VIEW_ACC:
        if (imu->ts_acc_ms == 0u) {
            add = snprintf(line + n, cap - (size_t)n, " %s=-", tag);
        } else {
            add = snprintf(line + n, cap - (size_t)n, " %s=%.3f,%.3f,%.3f", tag,
                           (double)imu->acc_g[0],
                           (double)imu->acc_g[1],
                           (double)imu->acc_g[2]);
        }
        break;
    case IMU_PRINT_VIEW_GYRO:
        if (imu->ts_gyro_ms == 0u) {
            add = snprintf(line + n, cap - (size_t)n, " %s=-", tag);
        } else {
            add = snprintf(line + n, cap - (size_t)n, " %s=%.3f,%.3f,%.3f", tag,
                           (double)imu->gyro_dps[0],
                           (double)imu->gyro_dps[1],
                           (double)imu->gyro_dps[2]);
        }
        break;
    case IMU_PRINT_VIEW_ANGLE:
        if (imu->ts_angle_ms == 0u) {
            add = snprintf(line + n, cap - (size_t)n, " %s=-", tag);
        } else {
            add = snprintf(line + n, cap - (size_t)n, " %s=%.3f,%.3f,%.3f", tag,
                           (double)imu->angle_deg[0],
                           (double)imu->angle_deg[1],
                           (double)imu->angle_deg[2]);
        }
        break;
    default:
        if (imu->ts_quat_ms == 0u) {
            add = snprintf(line + n, cap - (size_t)n, " %s=-", tag);
        } else {
            add = snprintf(line + n, cap - (size_t)n, " %s=%.3f,%.3f,%.3f,%.3f", tag,
                           (double)imu->quat[0],
                           (double)imu->quat[1],
                           (double)imu->quat[2],
                           (double)imu->quat[3]);
        }
        break;
    }

    if (add <= 0 || (size_t)(n + add) >= cap) {
        return -1;
    }
    return n + add;
}

static void dev_print_sensor_stream(const dev_sensor_stream_snap_t *snap, const char *tag)
{
    char line[384];
    const uint8_t view = ImuBus_GetPrintView();
    const uint8_t append_acc_detail = ((view == (uint8_t)IMU_PRINT_VIEW_ACC) &&
                                       (s_dev.sensor_acc_detail_log != 0u)) ? 1u : 0u;
    int n = 0;

    if (snap == NULL || tag == NULL || s_dev.slot == DBG_CLI_DEV_SLOT_NONE) {
        return;
    }

    if (snap->motor_ok != 0u) {
        float motor_rel = 0.0f;
        uint8_t has_ref = (s_dev.motor_zero_valid[s_dev.slot] != 0u) ? 1u : 0u;
        n = snprintf(line, sizeof(line),
                     "%s s%u motor_raw=%.2f",
                     tag,
                     (unsigned)s_dev.slot,
                     (double)snap->motor_deg);
        if (n > 0 && (size_t)n < sizeof(line)) {
            if (has_ref != 0u) {
                motor_rel = wrap_diff_deg(snap->motor_deg - s_dev.motor_zero_deg[s_dev.slot]);
                n += snprintf(line + n, sizeof(line) - (size_t)n,
                              " ref=%.2f rmotor=%.2f",
                              (double)s_dev.motor_zero_deg[s_dev.slot],
                              (double)motor_rel);
            } else {
                n += snprintf(line + n, sizeof(line) - (size_t)n,
                              " ref=- rmotor=-");
            }
        }
    } else {
        n = snprintf(line, sizeof(line),
                     "%s s%u motor_raw=- ref=- rmotor=-",
                     tag,
                     (unsigned)s_dev.slot);
    }
    if (n <= 0 || (size_t)n >= sizeof(line)) {
        return;
    }

    if (snap->joint_ok != 0u) {
        n += snprintf(line + n, sizeof(line) - (size_t)n,
                      " joint=%.2f",
                      (double)snap->joint_deg);
    } else {
        n += snprintf(line + n, sizeof(line) - (size_t)n, " joint=-");
    }
    if (n <= 0 || (size_t)n >= sizeof(line)) {
        return;
    }

    if (snap->pair_ok != 0u) {
        n += snprintf(line + n, sizeof(line) - (size_t)n,
                      " pair=%.2f",
                      (double)snap->pair_deg);
    } else {
        n += snprintf(line + n, sizeof(line) - (size_t)n, " pair=-");
    }

    if (append_acc_detail != 0u) {
        if (snap->p_age_ok != 0u) {
            n += snprintf(line + n, sizeof(line) - (size_t)n,
                          " p_age=%lu",
                          (unsigned long)snap->p_age_ms);
        } else {
            n += snprintf(line + n, sizeof(line) - (size_t)n, " p_age=-");
        }
        if (snap->c_age_ok != 0u) {
            n += snprintf(line + n, sizeof(line) - (size_t)n,
                          " c_age=%lu",
                          (unsigned long)snap->c_age_ms);
        } else {
            n += snprintf(line + n, sizeof(line) - (size_t)n, " c_age=-");
        }
        if (snap->skew_ok != 0u) {
            n += snprintf(line + n, sizeof(line) - (size_t)n,
                          " skew=%lu",
                          (unsigned long)snap->skew_ms);
        } else {
            n += snprintf(line + n, sizeof(line) - (size_t)n, " skew=-");
        }

        {
            ImuJointCalib_t jc;
            if (ImuBus_GetJointCalib(s_dev.slot, &jc)) {
                const ImuWitData *parent = ImuBus_GetImu(jc.parent_ch);
                const ImuWitData *child = ImuBus_GetImu(jc.child_ch);

                n = dev_append_sensor_imu_field(line, sizeof(line), n, "pa", parent, view);
                if (n <= 0 || (size_t)n >= sizeof(line)) {
                    return;
                }
                n = dev_append_sensor_imu_field(line, sizeof(line), n, "ca", child, view);
            }
        }
    }

    if (n <= 0 || (size_t)n >= sizeof(line)) {
        return;
    }
    (void)snprintf(line + n, sizeof(line) - (size_t)n, "\r\n");
    DBG_UART_PutString(line);
}

#endif /* DBG_CLI_DEV_SENSOR_STREAM */

static uint8_t dev_save_joint_config_masked(uint8_t save_mask)
{
    ImuJointCalib_t calibs[IMU_JOINT_COUNT];

    if (!ImuBus_GetAllJointCalibs(calibs)) {
        return 0u;
    }
    return AppConfig_SaveJointCalibFields(calibs, save_mask);
}

#if NZ001_HAS_MOTOR
static uint8_t dev_save_all_config(void)
{
    return dev_save_joint_config_masked(APP_CFG_SAVE_ALL);
}
#endif

static uint8_t dev_homing_ready_or_reply(uint8_t slot)
{
    if (ImuBus_JointHomingReady(slot) != 0u) {
        return 1u;
    }
    if (ImuBus_JointAxisReady(slot) == 0u) {
        cli_reply(">ERR dev sensor home: need sensor axis set (axis_valid=0)\r\n");
        return 0u;
    }
    cli_reply(">ERR dev sensor home: need gravity zero set (zero_valid=0)\r\n");
    return 0u;
}

static uint8_t dev_sensor_is_fresh(uint8_t slot, uint32_t now_ms)
{
    if (slot >= 6u) {
        return 0u;
    }

    uint32_t p_age = 0u;
    uint32_t c_age = 0u;
    if (!dev_get_imu_pair_ages(slot, now_ms, &p_age, &c_age, NULL, NULL, NULL)) {
        return 0u;
    }
    return (p_age <= (uint32_t)DBG_CLI_DEV_SENSOR_STALE_MS &&
            c_age <= (uint32_t)DBG_CLI_DEV_SENSOR_STALE_MS) ? 1u : 0u;
}

static void dev_warn_sensor_stale(uint32_t now_ms, const dev_sensor_stream_snap_t *snap)
{
#if DBG_CLI_DEV_SENSOR_STREAM
    if (s_dev.slot == DBG_CLI_DEV_SLOT_NONE) {
        return;
    }

    if ((uint32_t)(now_ms - s_dev.last_sensor_stale_warn_ms) <
        (uint32_t)DBG_CLI_DEV_SENSOR_WARN_REPEAT_MS) {
        return;
    }
    s_dev.last_sensor_stale_warn_ms = now_ms;

    ImuJointCalib_t c;
    if (!ImuBus_GetJointCalib(s_dev.slot, &c)) {
        DBG_UART_Printf("[WARN][DEV_SENSOR] stale slot%u ID%u no joint calib\r\n",
                        (unsigned)s_dev.slot,
                        (unsigned)s_dev_slots[s_dev.slot].id);
        return;
    }

    uint32_t p_age = 0u;
    uint32_t c_age = 0u;
    uint8_t p_age_ok = 0u;
    uint8_t c_age_ok = 0u;

    if (snap != NULL) {
        p_age_ok = snap->p_age_ok;
        c_age_ok = snap->c_age_ok;
        p_age = snap->p_age_ms;
        c_age = snap->c_age_ms;
    } else {
        p_age_ok = dev_imu_acc_age_ms(c.parent_ch, now_ms, &p_age, NULL);
        c_age_ok = dev_imu_acc_age_ms(c.child_ch, now_ms, &c_age, NULL);
    }

    if (p_age_ok != 0u && c_age_ok != 0u) {
        DBG_UART_Printf("[WARN][DEV_SENSOR] stale slot%u ID%u parent%u age=%lums child%u age=%lums th=%u\r\n",
                        (unsigned)s_dev.slot,
                        (unsigned)s_dev_slots[s_dev.slot].id,
                        (unsigned)c.parent_ch,
                        (unsigned long)p_age,
                        (unsigned)c.child_ch,
                        (unsigned long)c_age,
                        (unsigned)DBG_CLI_DEV_SENSOR_STALE_MS);
        return;
    }

    if (p_age_ok != 0u) {
        DBG_UART_Printf("[WARN][DEV_SENSOR] stale slot%u ID%u parent%u age=%lums child%u age=- th=%u\r\n",
                        (unsigned)s_dev.slot,
                        (unsigned)s_dev_slots[s_dev.slot].id,
                        (unsigned)c.parent_ch,
                        (unsigned long)p_age,
                        (unsigned)c.child_ch,
                        (unsigned)DBG_CLI_DEV_SENSOR_STALE_MS);
        return;
    }

    if (c_age_ok != 0u) {
        DBG_UART_Printf("[WARN][DEV_SENSOR] stale slot%u ID%u parent%u age=- child%u age=%lums th=%u\r\n",
                        (unsigned)s_dev.slot,
                        (unsigned)s_dev_slots[s_dev.slot].id,
                        (unsigned)c.parent_ch,
                        (unsigned)c.child_ch,
                        (unsigned long)c_age,
                        (unsigned)DBG_CLI_DEV_SENSOR_STALE_MS);
        return;
    }

    DBG_UART_Printf("[WARN][DEV_SENSOR] stale slot%u ID%u parent%u age=- child%u age=- th=%u\r\n",
                    (unsigned)s_dev.slot,
                    (unsigned)s_dev_slots[s_dev.slot].id,
                    (unsigned)c.parent_ch,
                    (unsigned)c.child_ch,
                    (unsigned)DBG_CLI_DEV_SENSOR_STALE_MS);
#else
    (void)now_ms;
    (void)snap;
#endif
}

/** joint_step 为朝 joint=0 的修正量；motor_step = joint_step / (sign*scale) */
#if NZ001_HAS_MOTOR
static uint8_t dev_zero_align_joint_step_to_motor(uint8_t slot,
                                                  float joint_step,
                                                  float *motor_delta_out)
{
    ImuJointCalib_t c;
    float gain;

    if (motor_delta_out == NULL || slot >= 6u) {
        return 0u;
    }
    if (!ImuBus_GetJointCalib(slot, &c) || c.sign == 0) {
        return 0u;
    }
    gain = (float)c.sign * c.scale;
    if (cli_absf(gain) < 0.05f) {
        return 0u;
    }
    *motor_delta_out = joint_step / gain;
    return 1u;
}
#endif

#if NZ001_HAS_MOTOR

static void dev_zero_align_abort(const char *reason)
{
    if (s_dev.zero_align_active == 0u) {
        return;
    }

    float here = 0.0f;
    uint8_t slot = s_dev.slot;
    s_dev.zero_align_active = 0u;
    if (slot != DBG_CLI_DEV_SLOT_NONE &&
        dev_get_motor_angle(slot, &here)) {
        (void)MotorBusCtrl_SetCommandById(s_dev_slots[slot].id,
                                          here,
                                          s_dev.zero_align_mode);
    }
    if (slot != DBG_CLI_DEV_SLOT_NONE) {
        DBG_UART_Printf("[WARN][DEV_ZERO] aborted slot%u ID%u reason=%s\r\n",
                        (unsigned)slot,
                        (unsigned)s_dev_slots[slot].id,
                        (reason != NULL) ? reason : "unknown");
    } else {
        DBG_UART_Printf("[WARN][DEV_ZERO] aborted reason=%s\r\n",
                        (reason != NULL) ? reason : "unknown");
    }
}

static void dev_zero_align_success(float motor_raw_deg, float sensor_joint_deg)
{
    if (s_dev.slot == DBG_CLI_DEV_SLOT_NONE) {
        return;
    }

    s_dev.motor_zero_valid[s_dev.slot] = 1u;
    s_dev.motor_zero_deg[s_dev.slot] = motor_raw_deg;
    s_dev.zero_align_active = 0u;
    (void)MotorBusCtrl_SetCommandById(s_dev_slots[s_dev.slot].id,
                                      motor_raw_deg,
                                      s_dev.zero_align_mode);
    ImuJointCalib_t c;
    memset(&c, 0, sizeof(c));
    (void)ImuBus_GetJointCalib(s_dev.slot, &c);
    DBG_UART_Printf(">OK dev zero aligned slot%u ID%u parent%u child%u motor_zero=%.2fdeg joint=%.2fdeg saved=RAM-only\r\n",
                    (unsigned)s_dev.slot,
                    (unsigned)s_dev_slots[s_dev.slot].id,
                    (unsigned)c.parent_ch,
                    (unsigned)c.child_ch,
                    (double)motor_raw_deg,
                    (double)sensor_joint_deg);
#if !NZ001_HAS_MOTOR
    dev_soft_limit_sync_ref(s_dev.slot);
#endif
    KnobBridge_OnSlotHomed(s_dev.slot);
}

static void dev_zero_align_process(uint32_t now_ms, float motor_raw_deg, float sensor_joint_deg)
{
    if (s_dev.zero_align_active == 0u || s_dev.slot == DBG_CLI_DEV_SLOT_NONE) {
        return;
    }

    if ((uint32_t)(now_ms - s_dev.zero_align_start_ms) >
        (uint32_t)DBG_CLI_DEV_ZERO_TIMEOUT_MS) {
        dev_zero_align_abort("timeout");
        return;
    }

    if (cli_absf(sensor_joint_deg) <= s_dev.zero_align_tol_deg) {
        dev_zero_align_success(motor_raw_deg, sensor_joint_deg);
        return;
    }

    if ((uint32_t)(now_ms - s_dev.zero_align_last_cmd_ms) <
        (uint32_t)DBG_CLI_DEV_ZERO_CMD_MS) {
        return;
    }
    s_dev.zero_align_last_cmd_ms = now_ms;

    float joint_corr = -sensor_joint_deg;
    float motor_delta = 0.0f;

    if (!dev_zero_align_joint_step_to_motor(s_dev.slot, joint_corr, &motor_delta)) {
        dev_zero_align_abort("bad_sign_scale");
        return;
    }

    float target = wrap_deg_0_360(motor_raw_deg + motor_delta);
    if (!MotorBusCtrl_SetCommandById(s_dev_slots[s_dev.slot].id,
                                     target,
                                     s_dev.zero_align_mode)) {
        dev_zero_align_abort("command_rejected");
        return;
    }

    if (s_dev.stream_realtime != 0u) {
        DBG_UART_Printf("[DEV][ZERO] slot%u ID%u sensor_rel=%.2fdeg joint_corr=%.2fdeg motor_corr=%.2fdeg target=%.2fdeg tol=%.2f\r\n",
                        (unsigned)s_dev.slot,
                        (unsigned)s_dev_slots[s_dev.slot].id,
                        (double)sensor_joint_deg,
                        (double)joint_corr,
                        (double)motor_delta,
                        (double)target,
                        (double)s_dev.zero_align_tol_deg);
    }
}

static void dev_zero_align_start(uint8_t mode, float tol_deg)
{
    if (s_dev.slot == DBG_CLI_DEV_SLOT_NONE || s_dev.sensor_on == 0u) {
        cli_reply(">ERR dev sensor home: need active motor and sensor on\r\n");
        return;
    }
    if (!dev_homing_ready_or_reply(s_dev.slot)) {
        return;
    }

    uint32_t now = HAL_GetTick();
    if (!dev_sensor_is_fresh(s_dev.slot, now)) {
        cli_reply(">ERR dev sensor home: sensor data stale\r\n");
        return;
    }

    float motor_raw = 0.0f;
    float sensor_joint = 0.0f;
    if (!dev_get_motor_angle(s_dev.slot, &motor_raw) ||
        !dev_get_sensor_joint_relative(s_dev.slot, &sensor_joint)) {
        cli_reply(">ERR dev sensor home: need motor feedback and gravity joint angle\r\n");
        return;
    }

    (void)mode;
    if (tol_deg <= 0.0f || tol_deg > 10.0f) {
        cli_reply(">ERR dev sensor home: tol range 0..10 deg\r\n");
        return;
    }

    s_dev.zero_align_active = 1u;
    s_dev.zero_align_mode = DBG_CLI_DEV_HOME_MODE; /* home 固定慢速 mode3，走统一控制链路 */
    s_dev.zero_align_tol_deg = tol_deg;
    s_dev.zero_align_start_ms = now;
    s_dev.zero_align_last_cmd_ms = 0u;
    dev_reset_sensor_baseline();

    ImuJointCalib_t c;
    memset(&c, 0, sizeof(c));
    (void)ImuBus_GetJointCalib(s_dev.slot, &c);
    DBG_UART_Printf(">OK dev sensor home start slot%u ID%u parent%u child%u joint=%.2fdeg sign=%d scale=%.3f rawgain=%.3f mode%u tol=%.2f\r\n",
                    (unsigned)s_dev.slot,
                    (unsigned)s_dev_slots[s_dev.slot].id,
                    (unsigned)c.parent_ch,
                    (unsigned)c.child_ch,
                    (double)sensor_joint,
                    (int)c.sign,
                    (double)c.scale,
                    (double)c.raw_per_motor_gain,
                    (unsigned)s_dev.zero_align_mode,
                    (double)tol_deg);
    dev_zero_align_process(now, motor_raw, sensor_joint);
}

#endif /* NZ001_HAS_MOTOR (zero_align) */

#if !NZ001_HAS_MOTOR

static uint8_t dev_get_active_mode(uint8_t *mode_out)
{
    if (mode_out == NULL) {
        return 0u;
    }
    *mode_out = 0u;
    return 1u;
}

#if DBG_CLI_DANGER_LOG

static void dev_print_danger_report(const Nz001DangerReportPayload *rep)
{
    const char *sub_name;

    if (rep == NULL || rep->valid == 0u) {
        cli_reply(">WARN [DANGER] no snapshot\r\n");
        return;
    }
    sub_name = ProtoMotor_MasterDangerSubName(rep->sub_reason);

    if (rep->reason == NZ001_ESTOP_SOFT_LIMIT) {
        float over_deg = 0.0f;
        const char *side = "in_range";
        if (rep->rel_deg < rep->limit_min_deg) {
            over_deg = rep->limit_min_deg - rep->rel_deg;
            side = "below_min";
        } else if (rep->rel_deg > rep->limit_max_deg) {
            over_deg = rep->rel_deg - rep->limit_max_deg;
            side = "above_max";
        }
        DBG_UART_Printf(">WARN [DANGER] soft_limit joint%u sub=%s rel=%.2f range=[%.2f,%.2f] over=%.2f(%s) raw=%.2f ref=%.2f hold_snap=%.2f hold_target=%.2f action=%s ver=%u\r\n",
                        (unsigned)rep->joint,
                        sub_name,
                        (double)rep->rel_deg,
                        (double)rep->limit_min_deg,
                        (double)rep->limit_max_deg,
                        (double)over_deg,
                        side,
                        (double)rep->raw_deg,
                        (double)rep->ref_zero_deg,
                        (double)rep->hold_raw_deg,
                        (double)rep->hold_target_raw_deg,
                        ProtoMotor_MasterDangerActionStr(rep->action_flags),
                        (unsigned)rep->report_ver);
        return;
    }

    if (rep->sub_reason == NZ001_DANGER_SUB_MOTOR_FAULT) {
        DBG_UART_Printf(">WARN [DANGER] motor_fault joint%u reason=%u fault=0x%04X raw=%.2f hold_target=%.2f action=%s ver=%u\r\n",
                        (unsigned)rep->joint,
                        (unsigned)rep->reason,
                        (unsigned)rep->fault_code,
                        (double)rep->raw_deg,
                        (double)rep->hold_target_raw_deg,
                        ProtoMotor_MasterDangerActionStr(rep->action_flags),
                        (unsigned)rep->report_ver);
        return;
    }

    if (rep->sub_reason == NZ001_DANGER_SUB_MOTOR_OVERTEMP ||
        rep->sub_reason == NZ001_DANGER_SUB_DRIVER_OVERTEMP) {
        DBG_UART_Printf(">WARN [DANGER] overtemp joint%u sub=%s temp=%.1f limit=%.1f action=%s motion=%s raw=%.2f ver=%u\r\n",
                        (unsigned)rep->joint,
                        sub_name,
                        (double)rep->temp_c,
                        (double)rep->temp_limit_c,
                        ProtoMotor_MasterDangerActionStr(rep->action_flags),
                        ProtoMotor_MasterMotionDirName(rep->motion_dir),
                        (double)rep->raw_deg,
                        (unsigned)rep->report_ver);
        return;
    }

    DBG_UART_Printf(">WARN [DANGER] protect joint%u sub=%s value=%.3f prev=%.3f limit=%.3f action=%s motion=%s raw=%.2f hold_target=%.2f ver=%u\r\n",
                    (unsigned)rep->joint,
                    sub_name,
                    (double)rep->effort_value,
                    (double)rep->effort_prev,
                    (double)rep->effort_limit,
                    ProtoMotor_MasterDangerActionStr(rep->action_flags),
                    ProtoMotor_MasterMotionDirName(rep->motion_dir),
                    (double)rep->raw_deg,
                    (double)rep->hold_target_raw_deg,
                    (unsigned)rep->report_ver);
}

static uint8_t              s_danger_print_pending;
static Nz001DangerReportPayload s_danger_print_rep;

static void dbg_cli_danger_notify(const Nz001DangerReportPayload *rep)
{
    if (rep == NULL || rep->valid == 0u) {
        return;
    }
    s_danger_print_rep = *rep;
    s_danger_print_pending = 1u;
}

void DbgCli_ServiceDangerNotify(void)
{
    if (s_danger_print_pending == 0u) {
        return;
    }
    s_danger_print_pending = 0u;
    dev_print_danger_report(&s_danger_print_rep);
}

#else /* !DBG_CLI_DANGER_LOG */

void DbgCli_ServiceDangerNotify(void)
{
}

#endif /* DBG_CLI_DANGER_LOG */

static void dev_print_remote_error(const char *tag)
{
    Nz001ErrorPayload err;
    uint32_t age_ms = 0u;

    if (!ProtoMotor_MasterGetLastError(&err, &age_ms)) {
        DBG_UART_Printf(">ERR %s: no ack/timeout\r\n", tag);
        return;
    }

    DBG_UART_Printf(">ERR %s: %s(0x%04X) detail=0x%04X age=%lums\r\n",
                    tag,
                    ProtoMotor_MasterErrorName(err.err_code),
                    (unsigned)err.err_code,
                    (unsigned)err.detail,
                    (unsigned long)age_ms);

#if DBG_CLI_DANGER_LOG
    if (err.err_code == NZ001_ERR_SOFT_LIMIT ||
        err.err_code == NZ001_ERR_DANGER_ACTIVE) {
        Nz001DangerReportPayload rep;
        if (ProtoMotor_MasterFetchDangerReport(180u, &rep) != 0u) {
            dev_print_danger_report(&rep);
        } else {
            cli_reply(">WARN [DANGER] fetch report timeout\r\n");
        }
    }
#endif
}

static uint8_t dev_remote_set_command(uint8_t slot, float target_raw_deg, uint8_t mode)
{
    return ProtoMotor_MasterSetOne(slot, target_raw_deg, mode, 1u);
}

static uint8_t dev_remote_set_hold(uint8_t slot, uint8_t enabled)
{
    return ProtoMotor_MasterHoldSet(slot, enabled);
}

#if DBG_CLI_DEV_MOTOR_STREAM_LOG

static void dev_format_opt_float(char *out, size_t out_sz, uint8_t valid, float value)
{
    if (out == NULL || out_sz == 0u) {
        return;
    }
    if (valid != 0u) {
        (void)snprintf(out, out_sz, "%.2f", (double)value);
    } else {
        (void)snprintf(out, out_sz, "-");
    }
}

static void dev_format_opt_u8(char *out, size_t out_sz, uint8_t valid, uint8_t value)
{
    if (out == NULL || out_sz == 0u) {
        return;
    }
    if (valid != 0u) {
        (void)snprintf(out, out_sz, "%u", (unsigned)value);
    } else {
        (void)snprintf(out, out_sz, "-");
    }
}

static void dev_format_opt_flags(char *out, size_t out_sz, uint8_t valid, uint8_t flags)
{
    if (out == NULL || out_sz == 0u) {
        return;
    }
    if (valid != 0u) {
        (void)snprintf(out, out_sz, "0x%02X", (unsigned)flags);
    } else {
        (void)snprintf(out, out_sz, "-");
    }
}

static const char *dev_lk_spin_name(float diff_deg)
{
    return (diff_deg >= 0.0f) ? "CW" : "CCW";
}

static const char *dev_lk_spin_pred_name(float diff_deg)
{
    return (diff_deg >= 0.0f) ? "raw+" : "raw-";
}

static const char *dev_motor_effort_label(uint8_t slot, uint8_t motor_id)
{
    if (slot <= 1u) {
        return "tau";
    }
    if (motor_id == 2u || motor_id == 3u) {
        return "ibus";
    }
    return "iq";
}

static void dev_print_motor_stream_remote(void)
{
    Nz001MotorStateItem st;
    uint8_t has_state = 0u;
    uint8_t fb_valid = 0u;
    uint8_t cmd_valid = 0u;
    uint8_t slot;
    uint8_t motor_id;
    char rel_text[24];
    char target_text[24];
    char raw_text[24];
    char speed_text[24];
    char effort_text[24];
    char mode_text[12];
    char hold_text[12];
    char flags_text[12];

    if (s_dev.slot >= 6u) {
        return;
    }
    slot = s_dev.slot;
    motor_id = s_dev_slots[slot].id;
    if (ProtoMotor_MasterGetMotorState(slot, &st) != 0u) {
        has_state = 1u;
        fb_valid = ((st.flags & NZ001_MOTOR_ST_VALID) != 0u) ? 1u : 0u;
        cmd_valid = ((st.cmd_flags & NZ001_MOTOR_CMD_ST_VALID) != 0u) ? 1u : 0u;
    } else {
        memset(&st, 0, sizeof(st));
    }

    if (s_dev.motor_log_raw != 0u) {
        float raw_deg = wrap_deg_0_360(st.pos_deg);
        float rel_deg = dev_motor_display_angle(slot, raw_deg);
        uint8_t effort_valid =
            ((st.flags & NZ001_MOTOR_ST_EFFORT_VALID) != 0u) ? 1u : 0u;
        const char *effort_label = dev_motor_effort_label(slot, motor_id);

        dev_format_opt_float(raw_text, sizeof(raw_text), fb_valid, raw_deg);
        dev_format_opt_float(rel_text, sizeof(rel_text), fb_valid, rel_deg);
        dev_format_opt_float(speed_text, sizeof(speed_text), fb_valid, st.speed_dps);
        dev_format_opt_float(effort_text, sizeof(effort_text), effort_valid, st.torque_nm);
        dev_format_opt_u8(mode_text, sizeof(mode_text), cmd_valid, st.mode_idx);
        dev_format_opt_flags(flags_text, sizeof(flags_text), has_state, st.flags);
        DBG_UART_Printf("[DEV][MOTOR][RAW] s%u id%u raw=%s rel=%s speed=%s %s=%s mode=%s flags=%s age=%lu\r\n",
                        (unsigned)slot,
                        (unsigned)motor_id,
                        raw_text,
                        rel_text,
                        speed_text,
                        effort_label,
                        effort_text,
                        mode_text,
                        flags_text,
                        (unsigned long)st.age_ms);
    }

    if (s_dev.motor_log_cmd != 0u) {
        float raw_deg = wrap_deg_0_360(st.pos_deg);
        float target_raw = wrap_deg_0_360(st.target_deg);
        float rel_deg = dev_motor_display_angle(slot, raw_deg);
        float target_rel = dev_motor_display_angle(slot, target_raw);
        dev_format_opt_float(rel_text, sizeof(rel_text), fb_valid, rel_deg);
        dev_format_opt_float(target_text, sizeof(target_text), cmd_valid, target_rel);
        dev_format_opt_u8(hold_text, sizeof(hold_text), cmd_valid, (uint8_t)((st.hold_enabled != 0u) ? 1u : 0u));
        dev_format_opt_u8(mode_text, sizeof(mode_text), cmd_valid, st.mode_idx);
        dev_format_opt_flags(flags_text, sizeof(flags_text), has_state, st.flags);
        if (s_dev_slots[slot].proto == DEV_MOTOR_LK && fb_valid != 0u && cmd_valid != 0u) {
            float diff_raw = wrap_diff_deg(target_raw - raw_deg);
            DBG_UART_Printf("[DEV][MOTOR][CMD] s%u id%u rel=%s target=%s hold=%s mode=%s flags=%s raw=%.2f tgt_raw=%.2f diff=%.2f spin=%s pred=%s\r\n",
                            (unsigned)slot,
                            (unsigned)motor_id,
                            rel_text,
                            target_text,
                            hold_text,
                            mode_text,
                            flags_text,
                            (double)raw_deg,
                            (double)target_raw,
                            (double)diff_raw,
                            dev_lk_spin_name(diff_raw),
                            dev_lk_spin_pred_name(diff_raw));
        } else {
            DBG_UART_Printf("[DEV][MOTOR][CMD] s%u id%u rel=%s target=%s hold=%s mode=%s flags=%s\r\n",
                            (unsigned)slot,
                            (unsigned)motor_id,
                            rel_text,
                            target_text,
                            hold_text,
                            mode_text,
                            flags_text);
        }
    }
}

#endif /* DBG_CLI_DEV_MOTOR_STREAM_LOG */

static uint8_t dev_build_limit_ref(uint8_t slot,
                                   uint8_t *ref_flags,
                                   float *ref_zero_deg,
                                   float ref_axis[3])
{
    ImuJointCalib_t jc;

    if (slot >= 6u || ref_flags == NULL || ref_zero_deg == NULL || ref_axis == NULL) {
        return 0u;
    }
    *ref_flags = 0u;
    *ref_zero_deg = 0.0f;
    ref_axis[0] = 0.0f;
    ref_axis[1] = 0.0f;
    ref_axis[2] = 0.0f;

    if (s_dev.motor_zero_valid[slot] != 0u) {
        *ref_flags |= NZ001_LIMIT_REF_ZERO_VALID;
        *ref_zero_deg = s_dev.motor_zero_deg[slot];
    }

    memset(&jc, 0, sizeof(jc));
    if (ImuBus_GetJointCalib(slot, &jc) != 0u && jc.axis_valid != 0u) {
        *ref_flags |= NZ001_LIMIT_REF_AXIS_VALID;
        (void)ImuBus_GetJointChildAxisUnit(slot, ref_axis);
    }
    return 1u;
}

static void dev_update_ref_stale_flag(uint8_t slot, const Nz001SoftLimitReportPayload *rep)
{
    if (slot >= 6u || rep == NULL) {
        return;
    }
    if ((rep->status_flags & NZ001_LIMIT_STATUS_REF_STALE) != 0u) {
        s_dev.ref_stale_mask |= (uint8_t)(1u << slot);
    } else {
        s_dev.ref_stale_mask &= (uint8_t)~(uint8_t)(1u << slot);
    }
}

static void dev_maybe_trigger_fallback_danger(uint8_t slot, float joint_deg, uint8_t joint_valid)
{
    uint8_t bit;
    Nz001SoftLimitReportPayload rep;
    Nz001MotorStateItem st;
    float gain = 0.0f;
    float rel_est = 0.0f;
    uint8_t sub_reason;
    uint16_t detail;
    uint8_t sent_ok;

    if (slot >= 6u || joint_valid == 0u) {
        return;
    }
    bit = (uint8_t)(1u << slot);
    if (!ProtoMotor_MasterGetSoftLimitReport(&rep) ||
        rep.joint != slot ||
        rep.enabled == NZ001_SOFT_LIMIT_ENABLED_DISABLE ||
        (rep.status_flags & NZ001_LIMIT_STATUS_HAS_LIMIT) == 0u ||
        rep.max_deg <= rep.min_deg) {
        return;
    }

    if (ProtoMotor_MasterGetMotorState(slot, &st) != 0u &&
        (st.flags & NZ001_MOTOR_ST_DANGER) == 0u) {
        s_dev.fallback_danger_sent_mask &= (uint8_t)~bit;
    }

    if (s_dev.motor_zero_valid[slot] != 0u &&
        (s_dev.ref_stale_mask & bit) == 0u &&
        ProtoMotor_MasterGetMotorState(slot, &st) != 0u &&
        (st.flags & NZ001_MOTOR_ST_VALID) != 0u &&
        (st.flags & NZ001_MOTOR_ST_STALE) == 0u) {
        /* motor_rel 可用时交给从控直接判定，不走主控 fallback。 */
        s_dev.fallback_danger_sent_mask &= (uint8_t)~bit;
        return;
    }

    if (!dev_get_joint_gain(slot, &gain) || cli_absf(gain) < 0.05f) {
        return;
    }

    rel_est = joint_deg / gain;

    if (rel_est >= rep.min_deg && rel_est <= rep.max_deg) {
        s_dev.fallback_danger_sent_mask &= (uint8_t)~bit;
        return;
    }

    if ((s_dev.fallback_danger_sent_mask & bit) != 0u) {
        return;
    }

    sub_reason = (rel_est < rep.min_deg) ? NZ001_DANGER_SUB_LIMIT_RUNTIME_MIN
                                         : NZ001_DANGER_SUB_LIMIT_RUNTIME_MAX;
    detail = NZ001_DANGER_DETAIL_MAKE(slot, sub_reason);
    sent_ok = ProtoMotor_MasterDangerSet(NZ001_ESTOP_SOFT_LIMIT, slot, detail);
    if (sent_ok == 0u) {
        Nz001ErrorPayload err;
        if (!ProtoMotor_MasterGetLastError(&err, NULL) ||
            err.err_code != NZ001_ERR_DANGER_ACTIVE) {
            return;
        }
    }

    s_dev.fallback_danger_sent_mask |= bit;
}

static void dev_soft_limit_sync_ref(uint8_t slot)
{
    uint8_t ref_flags = 0u;
    float ref_zero = 0.0f;
    float ref_axis[3] = {0.0f, 0.0f, 0.0f};
    Nz001SoftLimitReportPayload rep;

    if (slot >= 6u) {
        return;
    }
    if (!dev_build_limit_ref(slot, &ref_flags, &ref_zero, ref_axis)) {
        return;
    }
    if (!ProtoMotor_MasterSoftLimitRefUpdate(slot, ref_flags, ref_zero, ref_axis)) {
        return;
    }
    if (!ProtoMotor_MasterFetchSoftLimitReport(slot, 180u, &rep)) {
        return;
    }
    dev_update_ref_stale_flag(slot, &rep);
    if ((rep.status_flags & NZ001_LIMIT_STATUS_HAS_LIMIT) == 0u) {
        return;
    }
    if ((rep.status_flags & NZ001_LIMIT_STATUS_REF_STALE) != 0u) {
        DBG_UART_Printf(">WARN dev sensor limit joint%u ref changed too much (zero_delta=%.2f axis_delta=%.2fdeg), please reset limits\r\n",
                        (unsigned)slot,
                        (double)rep.zero_delta_deg,
                        (double)rep.axis_delta_deg);
    } else if ((rep.status_flags & NZ001_LIMIT_STATUS_REF_HINT) != 0u) {
        DBG_UART_Printf(">OK dev sensor limit joint%u ref updated (zero_delta=%.2f axis_delta=%.2fdeg)\r\n",
                        (unsigned)slot,
                        (double)rep.zero_delta_deg,
                        (double)rep.axis_delta_deg);
    }
}

#ifndef DEV_LIMIT_DEFAULT_SPAN_DEG
#define DEV_LIMIT_DEFAULT_SPAN_DEG  120.0f
#endif
#ifndef DEV_LIMIT_ZERO_EPS_DEG
#define DEV_LIMIT_ZERO_EPS_DEG        2.0f
#endif

typedef enum {
    DEV_LIMIT_UPDATE_AUTO = 0,
    DEV_LIMIT_UPDATE_MIN  = 1,
    DEV_LIMIT_UPDATE_MAX  = 2,
    DEV_LIMIT_UPDATE_BOTH = 3,
} dev_limit_update_side_t;

static uint8_t dev_sample_limit_rel(uint8_t slot, float *rel_out, const char **source_tag)
{
    Nz001MotorStateItem st;
    float motor_raw = 0.0f;
    float joint_deg = 0.0f;
    float gain = 0.0f;
    uint8_t stale = 0u;

    if (rel_out == NULL || slot >= 6u) {
        return 0u;
    }

    stale = ((s_dev.ref_stale_mask & (uint8_t)(1u << slot)) != 0u) ? 1u : 0u;
    if (s_dev.motor_zero_valid[slot] != 0u && stale == 0u &&
        ProtoMotor_MasterGetMotorState(slot, &st) != 0u &&
        (st.flags & NZ001_MOTOR_ST_VALID) != 0u &&
        (st.flags & NZ001_MOTOR_ST_STALE) == 0u &&
        dev_get_motor_angle(slot, &motor_raw)) {
        *rel_out = wrap_diff_deg(motor_raw - s_dev.motor_zero_deg[slot]);
        if (source_tag != NULL) {
            *source_tag = "motor_rel";
        }
        return 1u;
    }

    if (!dev_get_sensor_joint_relative(slot, &joint_deg) ||
        !dev_get_joint_gain(slot, &gain)) {
        return 0u;
    }
    *rel_out = joint_deg / gain;
    if (source_tag != NULL) {
        *source_tag = "joint_est";
    }
    return 1u;
}

static uint8_t dev_soft_limit_prepare_ref(uint8_t slot,
                                          float *control_ref_zero,
                                          uint8_t *ref_flags,
                                          float *ref_zero,
                                          float ref_axis[3])
{
    float user_to_motor = 1.0f;

    if (slot >= 6u || control_ref_zero == NULL || ref_flags == NULL ||
        ref_zero == NULL || ref_axis == NULL) {
        return 0u;
    }
    if (!dev_build_control_reference(slot, "sensor limit", control_ref_zero, &user_to_motor, NULL)) {
        return 0u;
    }
    if (!dev_build_limit_ref(slot, ref_flags, ref_zero, ref_axis)) {
        cli_reply(">ERR dev sensor limit: ref build failed\r\n");
        return 0u;
    }
    *ref_zero = *control_ref_zero;
    *ref_flags |= NZ001_LIMIT_REF_ZERO_VALID;
    if ((*ref_flags & NZ001_LIMIT_REF_AXIS_VALID) == 0u) {
        cli_reply(">ERR dev sensor limit: need axis_valid=1\r\n");
        return 0u;
    }
    return 1u;
}

static uint8_t dev_soft_limit_merge(dev_limit_update_side_t side,
                                    const Nz001SoftLimitReportPayload *cur,
                                    float value_min,
                                    float value_max,
                                    float *out_min,
                                    float *out_max)
{
    float new_min;
    float new_max;
    uint8_t uninitialized = 0u;

    if (cur == NULL || out_min == NULL || out_max == NULL) {
        return 0u;
    }

    new_min = cur->min_deg;
    new_max = cur->max_deg;
    uninitialized = (cur->max_deg <= cur->min_deg) ? 1u : 0u;

    switch (side) {
    case DEV_LIMIT_UPDATE_MIN:
        new_min = value_min;
        break;
    case DEV_LIMIT_UPDATE_MAX:
        new_max = value_max;
        break;
    case DEV_LIMIT_UPDATE_BOTH:
        new_min = value_min;
        new_max = value_max;
        break;
    case DEV_LIMIT_UPDATE_AUTO:
    default:
        if (value_min < -DEV_LIMIT_ZERO_EPS_DEG) {
            new_min = value_min;
        } else if (value_min > DEV_LIMIT_ZERO_EPS_DEG) {
            new_max = value_min;
        } else {
            return 0u;
        }
        break;
    }

    if (uninitialized != 0u) {
        if (side == DEV_LIMIT_UPDATE_MIN ||
            (side == DEV_LIMIT_UPDATE_AUTO && value_min < -DEV_LIMIT_ZERO_EPS_DEG)) {
            if (new_max <= new_min) {
                new_max = new_min + DEV_LIMIT_DEFAULT_SPAN_DEG;
            }
        } else if (side == DEV_LIMIT_UPDATE_MAX ||
                   (side == DEV_LIMIT_UPDATE_AUTO && value_min > DEV_LIMIT_ZERO_EPS_DEG)) {
            if (new_max <= new_min) {
                new_min = new_max - DEV_LIMIT_DEFAULT_SPAN_DEG;
            }
        }
    }

    if (new_max <= new_min || (new_max - new_min) < 0.1f) {
        return 0u;
    }
    *out_min = new_min;
    *out_max = new_max;
    return 1u;
}

static void dev_soft_limit_print_ref_status(uint8_t slot, const Nz001SoftLimitReportPayload *rep)
{
    if (rep == NULL) {
        return;
    }
    if ((rep->status_flags & NZ001_LIMIT_STATUS_REF_STALE) != 0u) {
        DBG_UART_Printf(">WARN dev sensor limit joint%u ref changed too much (zero_delta=%.2f axis_delta=%.2fdeg), please reset limits\r\n",
                        (unsigned)slot,
                        (double)rep->zero_delta_deg,
                        (double)rep->axis_delta_deg);
    } else if ((rep->status_flags & NZ001_LIMIT_STATUS_REF_HINT) != 0u) {
        DBG_UART_Printf(">OK dev sensor limit joint%u ref updated (zero_delta=%.2f axis_delta=%.2fdeg)\r\n",
                        (unsigned)slot,
                        (double)rep->zero_delta_deg,
                        (double)rep->axis_delta_deg);
    }
}

static uint8_t dev_soft_limit_apply(uint8_t slot,
                                    dev_limit_update_side_t side,
                                    float value_min,
                                    float value_max,
                                    const char *op_tag,
                                    Nz001SoftLimitReportPayload *rep_out)
{
    uint8_t ref_flags = 0u;
    float ref_zero = 0.0f;
    float control_ref_zero = 0.0f;
    float ref_axis[3] = {0.0f, 0.0f, 0.0f};
    Nz001SoftLimitReportPayload cur;
    Nz001SoftLimitReportPayload rep;
    float new_min = 0.0f;
    float new_max = 0.0f;

    if (!dev_soft_limit_prepare_ref(slot, &control_ref_zero, &ref_flags, &ref_zero, ref_axis)) {
        return 0u;
    }
    if (!ProtoMotor_MasterFetchSoftLimitReport(slot, 200u, &cur)) {
        cli_reply(">ERR dev sensor limit: no current report\r\n");
        return 0u;
    }
    if (!dev_soft_limit_merge(side, &cur, value_min, value_max, &new_min, &new_max)) {
        if (side == DEV_LIMIT_UPDATE_AUTO) {
            cli_reply(">ERR dev sensor limit sample: too close to zero (move to limit side)\r\n");
        } else {
            cli_reply(">ERR dev sensor limit: invalid merged range\r\n");
        }
        return 0u;
    }
    if (!ProtoMotor_MasterSoftLimitSample(slot, new_min, new_max,
                                          ref_flags, ref_zero, ref_axis)) {
        dev_print_remote_error(op_tag);
        return 0u;
    }
    if (!ProtoMotor_MasterFetchSoftLimitReport(slot, 200u, &rep)) {
        cli_reply(">ERR dev sensor limit: no report\r\n");
        return 0u;
    }
    dev_update_ref_stale_flag(slot, &rep);
    dev_soft_limit_print_ref_status(slot, &rep);
    if (rep_out != NULL) {
        *rep_out = rep;
    }
    return 1u;
}

#if IMU_AXIS_CAL_ENABLE
static uint8_t dev_cal_motor_unload_begin(void)
{
    float restore_target = 0.0f;

    if (s_dev.slot == DBG_CLI_DEV_SLOT_NONE) {
        return 0u;
    }
    if (s_dev.cal_motor_unloaded != 0u) {
        return 1u;
    }
    if (!dev_get_motor_angle(s_dev.slot, &restore_target)) {
        return 0u;
    }
    if (!dev_remote_set_hold(s_dev.slot, 0u)) {
        return 0u;
    }

    s_dev.cal_saved_target_deg = restore_target;
    s_dev.cal_saved_mode = 0u;
    s_dev.cal_motor_unloaded = 1u;
    DBG_UART_Printf(">OK dev sensor cal motor unload ID%u (saved pos=%.2fdeg mode%u)\r\n",
                    (unsigned)s_dev_slots[s_dev.slot].id,
                    (double)restore_target,
                    (unsigned)s_dev.cal_saved_mode);
    return 1u;
}
#endif

static void dev_cal_motor_unload_end(void)
{
    if (s_dev.cal_motor_unloaded == 0u || s_dev.slot == DBG_CLI_DEV_SLOT_NONE) {
        s_dev.cal_motor_unloaded = 0u;
        return;
    }

    (void)dev_remote_set_command(s_dev.slot, s_dev.cal_saved_target_deg, s_dev.cal_saved_mode);
    (void)dev_remote_set_hold(s_dev.slot, 1u);
    DBG_UART_Printf(">OK dev sensor cal motor restore ID%u target=%.2fdeg mode%u\r\n",
                    (unsigned)s_dev_slots[s_dev.slot].id,
                    (double)s_dev.cal_saved_target_deg,
                    (unsigned)s_dev.cal_saved_mode);
    s_dev.cal_motor_unloaded = 0u;
}

static void dev_zero_align_abort(const char *reason)
{
    uint8_t slot = s_dev.slot;

    if (s_dev.zero_align_active == 0u) {
        return;
    }

    s_dev.zero_align_active = 0u;
    if (slot != DBG_CLI_DEV_SLOT_NONE) {
        (void)ProtoMotor_MasterHomeStop(slot);
    }
    if (slot != DBG_CLI_DEV_SLOT_NONE) {
        DBG_UART_Printf("[WARN][DEV_ZERO] aborted slot%u ID%u reason=%s\r\n",
                        (unsigned)slot,
                        (unsigned)s_dev_slots[slot].id,
                        (reason != NULL) ? reason : "unknown");
    } else {
        DBG_UART_Printf("[WARN][DEV_ZERO] aborted reason=%s\r\n",
                        (reason != NULL) ? reason : "unknown");
    }
}

static void dev_zero_align_success(float motor_raw_deg, float sensor_joint_deg)
{
    if (s_dev.slot == DBG_CLI_DEV_SLOT_NONE) {
        return;
    }

    s_dev.motor_zero_valid[s_dev.slot] = 1u;
    s_dev.motor_zero_deg[s_dev.slot] = motor_raw_deg;
    s_dev.zero_align_active = 0u;

    ImuJointCalib_t c;
    memset(&c, 0, sizeof(c));
    (void)ImuBus_GetJointCalib(s_dev.slot, &c);
    DBG_UART_Printf(">OK dev zero aligned slot%u ID%u parent%u child%u motor_zero=%.2fdeg joint=%.2fdeg saved=RAM-only\r\n",
                    (unsigned)s_dev.slot,
                    (unsigned)s_dev_slots[s_dev.slot].id,
                    (unsigned)c.parent_ch,
                    (unsigned)c.child_ch,
                    (double)motor_raw_deg,
                    (double)sensor_joint_deg);
#if !NZ001_HAS_MOTOR
    dev_soft_limit_sync_ref(s_dev.slot);
#endif
    KnobBridge_OnSlotHomed(s_dev.slot);
}

static uint8_t dev_build_home_sample(uint8_t slot,
                                     uint32_t now_ms,
                                     Nz001MotorHomeSamplePayload *sample)
{
    float joint_deg = 0.0f;
    uint32_t p_age = 0u;
    uint32_t c_age = 0u;
    uint32_t skew = 0u;
    uint32_t parent_ts = 0u;
    uint32_t child_ts = 0u;

    if (sample == NULL || slot >= 6u) {
        return 0u;
    }
    if (!dev_get_sensor_joint_relative(slot, &joint_deg) ||
        !dev_get_imu_pair_ages(slot, now_ms, &p_age, &c_age, &skew, &parent_ts, &child_ts)) {
        return 0u;
    }
    if (p_age > (uint32_t)DBG_CLI_DEV_HOME_SAMPLE_MAX_AGE_MS ||
        c_age > (uint32_t)DBG_CLI_DEV_HOME_SAMPLE_MAX_AGE_MS ||
        skew > (uint32_t)DBG_CLI_DEV_HOME_SAMPLE_MAX_SKEW_MS) {
        return 0u;
    }

    memset(sample, 0, sizeof(*sample));
    sample->joint = slot;
    sample->joint_deg = joint_deg;
    sample->parent_age_ms = (uint16_t)((p_age > 0xFFFFu) ? 0xFFFFu : p_age);
    sample->child_age_ms = (uint16_t)((c_age > 0xFFFFu) ? 0xFFFFu : c_age);
    sample->skew_ms = (uint16_t)((skew > 0xFFFFu) ? 0xFFFFu : skew);
    sample->sample_ts_ms = (parent_ts > child_ts) ? parent_ts : child_ts;
    sample->flags = (uint8_t)(NZ001_HOME_FLAG_SAMPLE_FRESH | NZ001_HOME_FLAG_SAMPLE_SKEW_OK);
    return 1u;
}

static void dev_reply_home_fresh_sample_timeout(uint8_t slot, uint32_t now_ms)
{
    uint32_t p_age = 0u;
    uint32_t c_age = 0u;
    uint32_t skew = 0u;

    if (dev_get_imu_pair_ages(slot, now_ms, &p_age, &c_age, &skew, NULL, NULL)) {
        DBG_UART_Printf(">ERR dev sensor home: fresh sample timeout p_age=%lums c_age=%lums skew=%lums th_age=%u th_skew=%u\r\n",
                        (unsigned long)p_age,
                        (unsigned long)c_age,
                        (unsigned long)skew,
                        (unsigned)DBG_CLI_DEV_HOME_SAMPLE_MAX_AGE_MS,
                        (unsigned)DBG_CLI_DEV_HOME_SAMPLE_MAX_SKEW_MS);
    } else {
        cli_reply(">ERR dev sensor home: fresh sample timeout\r\n");
    }
}

#if DBG_CLI_HOME_REPORT_PROBE && !NZ001_HAS_MOTOR

static const char *dev_home_report_probe_hint(uint32_t master_elapsed_ms,
                                              const Nz001MotorHomeReportPayload *rep)
{
    uint32_t slave_elapsed;

    if (rep == NULL) {
        return "no_rep";
    }
    slave_elapsed = (rep->update_ms >= rep->start_ms)
        ? (rep->update_ms - rep->start_ms)
        : 0u;

    if (rep->reason == NZ001_HOME_REASON_MOVE_TIMEOUT &&
        master_elapsed_ms < 15000u) {
        if (slave_elapsed > (master_elapsed_ms + 3000u)) {
            return "likely_stale_report";
        }
        if (slave_elapsed <= (master_elapsed_ms + 500u)) {
            return "likely_current_session";
        }
        return "tick_or_session_mismatch";
    }
    return "n/a";
}

static void dev_print_home_report_probe(uint32_t now_ms,
                                        const char *tag,
                                        const Nz001MotorHomeReportPayload *rep,
                                        float stream_motor_raw_deg)
{
    uint32_t recv_ms = 0u;
    uint32_t master_elapsed = 0u;
    uint32_t recv_after_start = 0u;
    uint32_t recv_age = 0u;
    uint32_t slave_elapsed = 0u;
    const char *hint = "n/a";

    if (rep == NULL || s_dev.zero_align_start_ms == 0u) {
        return;
    }

    master_elapsed = now_ms - s_dev.zero_align_start_ms;
    if (ProtoMotor_MasterGetHomeReportRecvMs(&recv_ms) != 0u) {
        if (recv_ms >= s_dev.zero_align_start_ms) {
            recv_after_start = recv_ms - s_dev.zero_align_start_ms;
        }
        if (now_ms >= recv_ms) {
            recv_age = now_ms - recv_ms;
        }
    }
    slave_elapsed = (rep->update_ms >= rep->start_ms)
        ? (rep->update_ms - rep->start_ms)
        : 0u;
    hint = dev_home_report_probe_hint(master_elapsed, rep);

    DBG_UART_Printf("[DEV][ZERO][PROBE] tag=%s hint=%s master_start_ms=%lu master_elapsed=%lums recv_ms=%lu recv_after_start=%lums recv_age=%lums\r\n",
                    (tag != NULL) ? tag : "?",
                    hint,
                    (unsigned long)s_dev.zero_align_start_ms,
                    (unsigned long)master_elapsed,
                    (unsigned long)recv_ms,
                    (unsigned long)recv_after_start,
                    (unsigned long)recv_age);
    DBG_UART_Printf("[DEV][ZERO][PROBE] rep state=%u reason=%s start_ms=%lu update_ms=%lu slave_elapsed=%lums target=%.2f raw=%.2f joint=%.2f start_joint=%.2f corr=%u stream_raw=%.2f\r\n",
                    (unsigned)rep->state,
                    ProtoMotor_MasterHomeReasonName(rep->reason),
                    (unsigned long)rep->start_ms,
                    (unsigned long)rep->update_ms,
                    (unsigned long)slave_elapsed,
                    (double)rep->target_raw_deg,
                    (double)rep->current_raw_deg,
                    (double)rep->last_joint_deg,
                    (double)s_dev.home_dbg_start_joint_deg,
                    (unsigned)rep->correction_count,
                    (double)stream_motor_raw_deg);
}

#endif /* DBG_CLI_HOME_REPORT_PROBE && !NZ001_HAS_MOTOR */

static uint8_t dev_wait_home_fresh_sample(uint8_t slot,
                                          uint32_t wait_ms,
                                          Nz001MotorHomeSamplePayload *sample)
{
    const uint32_t t0 = HAL_GetTick();

    if (sample == NULL || slot >= 6u) {
        return 0u;
    }

    for (;;) {
        uint32_t now_ms = HAL_GetTick();

        if (dev_build_home_sample(slot, now_ms, sample)) {
            return 1u;
        }
        if ((uint32_t)(now_ms - t0) >= wait_ms) {
            break;
        }

        ImuBus_Service(now_ms);
#if !NZ001_HAS_MOTOR
        ProtoMotor_MasterPollService(now_ms);
#endif
        HAL_Delay((uint32_t)DBG_CLI_DEV_HOME_START_RETRY_MS);
    }

    dev_reply_home_fresh_sample_timeout(slot, HAL_GetTick());
    return 0u;
}

static void dev_zero_align_process(uint32_t now_ms, float motor_raw_deg, float sensor_joint_deg)
{
    Nz001MotorHomeReportPayload rep;

    (void)motor_raw_deg;
    (void)sensor_joint_deg;

    if (s_dev.zero_align_active == 0u || s_dev.slot == DBG_CLI_DEV_SLOT_NONE) {
        return;
    }

    if ((uint32_t)(now_ms - s_dev.zero_align_start_ms) >
        (uint32_t)DBG_CLI_DEV_ZERO_TIMEOUT_MS) {
        dev_zero_align_abort("timeout");
        return;
    }

    if ((uint32_t)(now_ms - s_dev.zero_align_last_status_ms) >=
        (uint32_t)DBG_CLI_DEV_ZERO_CMD_MS) {
        s_dev.zero_align_last_status_ms = now_ms;
        (void)ProtoMotor_MasterHomeGet(s_dev.slot);
    }

    if (!ProtoMotor_MasterGetHomeStatusIfFreshSince(s_dev.slot,
                                                  &rep,
                                                  (uint32_t)DBG_CLI_DEV_ZERO_CMD_MS * 3u,
                                                  s_dev.zero_align_start_ms)) {
        return;
    }
    if (rep.state == NZ001_HOME_STATE_SUCCESS) {
#if DBG_CLI_HOME_REPORT_PROBE && !NZ001_HAS_MOTOR
        dev_print_home_report_probe(now_ms, "success", &rep, motor_raw_deg);
#endif
        dev_zero_align_success(rep.current_raw_deg, rep.last_joint_deg);
        return;
    }
    if (rep.state == NZ001_HOME_STATE_ABORT) {
#if DBG_CLI_HOME_REPORT_PROBE && !NZ001_HAS_MOTOR
        dev_print_home_report_probe(now_ms, "abort", &rep, motor_raw_deg);
#endif
        dev_zero_align_abort(ProtoMotor_MasterHomeReasonName(rep.reason));
        return;
    }

    if (rep.state == NZ001_HOME_STATE_VERIFY_WAIT_SAMPLE &&
        (uint32_t)(now_ms - s_dev.zero_align_last_cmd_ms) >=
            (uint32_t)DBG_CLI_DEV_ZERO_CMD_MS) {
        Nz001MotorHomeSamplePayload sample;

        s_dev.zero_align_last_cmd_ms = now_ms;
        if (dev_build_home_sample(s_dev.slot, now_ms, &sample)) {
            if (ProtoMotor_MasterHomeSample(&sample) == 0u) {
                dev_zero_align_abort("sample_rejected");
                return;
            }
        }
    }

    if (s_dev.stream_realtime != 0u) {
        DBG_UART_Printf("[DEV][ZERO] slot%u ID%u state=%u reason=%s joint=%.2fdeg target=%.2fdeg raw=%.2fdeg corr=%u tol=%.2f\r\n",
                        (unsigned)s_dev.slot,
                        (unsigned)s_dev_slots[s_dev.slot].id,
                        (unsigned)rep.state,
                        ProtoMotor_MasterHomeReasonName(rep.reason),
                        (double)rep.last_joint_deg,
                        (double)rep.target_raw_deg,
                        (double)rep.current_raw_deg,
                        (unsigned)rep.correction_count,
                        (double)rep.tol_deg);
    }
}

static void dev_zero_align_start(uint8_t mode, float tol_deg)
{
    uint32_t now;
    Nz001MotorHomeStartPayload start_req;
    Nz001MotorHomeSamplePayload sample;

    if (s_dev.slot == DBG_CLI_DEV_SLOT_NONE || s_dev.sensor_on == 0u) {
        cli_reply(">ERR dev sensor home: need active motor and sensor on\r\n");
        return;
    }
    if (!dev_homing_ready_or_reply(s_dev.slot)) {
        return;
    }

    (void)mode;
    if (tol_deg <= 0.0f || tol_deg > 10.0f) {
        cli_reply(">ERR dev sensor home: tol range 0..10 deg\r\n");
        return;
    }
    if (!dev_wait_home_fresh_sample(s_dev.slot,
                                    (uint32_t)DBG_CLI_DEV_HOME_START_WAIT_MS,
                                    &sample)) {
        return;
    }

    memset(&start_req, 0, sizeof(start_req));
    start_req.joint = s_dev.slot;
    start_req.mode = DBG_CLI_DEV_HOME_MODE;
    start_req.flags = sample.flags;
    start_req.tol_deg = tol_deg;
    start_req.joint_deg = sample.joint_deg;
    start_req.parent_age_ms = sample.parent_age_ms;
    start_req.child_age_ms = sample.child_age_ms;
    start_req.skew_ms = sample.skew_ms;
    start_req.sample_ts_ms = sample.sample_ts_ms;
    if (!ProtoMotor_MasterHomeStart(&start_req)) {
        cli_reply(">ERR dev sensor home: start rejected\r\n");
        return;
    }

    now = HAL_GetTick();
    s_dev.zero_align_active = 1u;
    s_dev.zero_align_mode = DBG_CLI_DEV_HOME_MODE; /* home 固定慢速 mode3，走统一控制链路 */
    s_dev.zero_align_tol_deg = tol_deg;
    s_dev.zero_align_start_ms = now;
    s_dev.home_dbg_start_joint_deg = sample.joint_deg;
    s_dev.zero_align_last_cmd_ms = 0u;
    s_dev.zero_align_last_status_ms = 0u;
    dev_reset_sensor_baseline();

#if DBG_CLI_HOME_REPORT_PROBE && !NZ001_HAS_MOTOR
    DBG_UART_Printf("[DEV][ZERO][PROBE] tag=home_start master_start_ms=%lu start_joint=%.2fdeg\r\n",
                    (unsigned long)s_dev.zero_align_start_ms,
                    (double)s_dev.home_dbg_start_joint_deg);
#endif

    {
        ImuJointCalib_t c;
        memset(&c, 0, sizeof(c));
        (void)ImuBus_GetJointCalib(s_dev.slot, &c);
        DBG_UART_Printf(">OK dev sensor home start slot%u ID%u parent%u child%u joint=%.2fdeg sign=%d scale=%.3f rawgain=%.3f mode%u tol=%.2f\r\n",
                        (unsigned)s_dev.slot,
                        (unsigned)s_dev_slots[s_dev.slot].id,
                        (unsigned)c.parent_ch,
                        (unsigned)c.child_ch,
                        (double)sample.joint_deg,
                        (int)c.sign,
                        (double)c.scale,
                        (double)c.raw_per_motor_gain,
                        (unsigned)s_dev.zero_align_mode,
                        (double)tol_deg);
    }
    dev_zero_align_process(now, 0.0f, 0.0f);
}
#endif

static void dev_reset_sensor_baseline(void)
{
    s_dev.prev_valid = 0u;
    s_dev.warn_count = 0u;
#if !NZ001_HAS_MOTOR
    if (s_dev.slot < 6u) {
        dev_soft_limit_sync_ref(s_dev.slot);
    }
#endif
}

#if NZ001_HAS_MOTOR

static uint8_t dev_get_active_mode(uint8_t *mode_out)
{
    if (mode_out == NULL || s_dev.slot == DBG_CLI_DEV_SLOT_NONE) {
        return 0u;
    }
    return MotorBusCtrl_GetModeById(s_dev_slots[s_dev.slot].id, mode_out);
}

#if IMU_AXIS_CAL_ENABLE
static uint8_t dev_cal_motor_unload_begin(void)
{
    if (s_dev.slot == DBG_CLI_DEV_SLOT_NONE) {
        return 0u;
    }
    if (s_dev.cal_motor_unloaded != 0u) {
        return 1u;
    }

    const uint8_t id = s_dev_slots[s_dev.slot].id;
    uint8_t mode = 0u;
    float restore_target = 0.0f;
    if (!MotorBusCtrl_GetTargetDegById(id, &restore_target) ||
        !MotorBusCtrl_GetModeById(id, &mode) ||
        !MotorBusCtrl_SetHoldEnabledById(id, 0u)) {
        return 0u;
    }

    /* 优先保存 cal start 时的实测位置，确保结束后回到“卸力前实际位置”而非历史目标。 */
    {
        float here = 0.0f;
        if (dev_get_motor_angle(s_dev.slot, &here) != 0u) {
            restore_target = here;
        }
    }

    s_dev.cal_saved_target_deg = restore_target;
    s_dev.cal_saved_mode = mode;
    s_dev.cal_motor_unloaded = 1u;
    DBG_UART_Printf(">OK dev sensor cal motor unload ID%u (saved pos=%.2fdeg mode%u)\r\n",
                    (unsigned)id,
                    (double)restore_target,
                    (unsigned)mode);
    return 1u;
}
#endif

static void dev_cal_motor_unload_end(void)
{
    if (s_dev.cal_motor_unloaded == 0u || s_dev.slot == DBG_CLI_DEV_SLOT_NONE) {
        s_dev.cal_motor_unloaded = 0u;
        return;
    }

    const uint8_t id = s_dev_slots[s_dev.slot].id;
    (void)MotorBusCtrl_SetCommandById(id, s_dev.cal_saved_target_deg, s_dev.cal_saved_mode);
    (void)MotorBusCtrl_SetHoldEnabledById(id, 1u);
    DBG_UART_Printf(">OK dev sensor cal motor restore ID%u target=%.2fdeg mode%u\r\n",
                    (unsigned)id,
                    (double)s_dev.cal_saved_target_deg,
                    (unsigned)s_dev.cal_saved_mode);
    s_dev.cal_motor_unloaded = 0u;
}

#endif /* NZ001_HAS_MOTOR */

static void dev_clear_param_pending(void)
{
    s_dev.param_pending = DBG_CLI_PARAM_PENDING_NONE;
}

static void print_help(void)
{
    cli_reply("\r\n");
}

#if DBG_CLI_DEV_SENSOR_STREAM
static const char *imu_view_name(uint8_t view)
{
    switch (view) {
    case IMU_PRINT_VIEW_ACC:   return "acc";
    case IMU_PRINT_VIEW_GYRO:  return "gyro";
    case IMU_PRINT_VIEW_ANGLE: return "angle";
    default:                   return "quat";
    }
}
#endif

static void cmd_log(int argc, char *argv[])
{
    if (argc < 2) {
        print_help();
        return;
    }
    to_lower_inplace(argv[1]);

#if DBG_CLI_DEV_EXTRA
    if (strcmp(argv[1], "status") == 0) {
        char b[48];
        (void)snprintf(b, sizeof(b), ">OK log mask=0x%08lX\r\n", (unsigned long)DbgLog_GetMask());
        cli_reply(b);
        return;
    }
#endif

#if DBG_CLI_DEV_SENSOR_STREAM
    if (strcmp(argv[1], "imu_view") == 0) {
        if (argc < 3) {
            cli_reply(">ERR log imu_view: quat|acc|gyro|angle\r\n");
            return;
        }
        to_lower_inplace(argv[2]);
#if DBG_CLI_DEV_EXTRA
        if (strcmp(argv[2], "status") == 0) {
            DBG_UART_Printf(">OK imu_view=%s acc_det=%u\r\n",
                            imu_view_name(ImuBus_GetPrintView()),
                            (unsigned)s_dev.sensor_acc_detail_log);
            return;
        }
#endif
        if (strcmp(argv[2], "quat") == 0) {
            ImuBus_SetPrintView((uint8_t)IMU_PRINT_VIEW_QUAT);
        } else if (strcmp(argv[2], "acc") == 0) {
            ImuBus_SetPrintView((uint8_t)IMU_PRINT_VIEW_ACC);
            if (argc >= 4) {
                int acc_detail = parse_onoff(argv[3]);
                if (acc_detail < 0) {
                    cli_reply(">ERR log imu_view acc: 0|1\r\n");
                    return;
                }
                s_dev.sensor_acc_detail_log = (acc_detail != 0) ? 1u : 0u;
            }
        } else if (strcmp(argv[2], "gyro") == 0) {
            ImuBus_SetPrintView((uint8_t)IMU_PRINT_VIEW_GYRO);
        } else if (strcmp(argv[2], "angle") == 0) {
            ImuBus_SetPrintView((uint8_t)IMU_PRINT_VIEW_ANGLE);
        } else {
            cli_reply(">ERR log imu_view: quat|acc|gyro|angle\r\n");
            return;
        }
        DBG_UART_Printf(">OK imu_view=%s acc_det=%u\r\n",
                        imu_view_name(ImuBus_GetPrintView()),
                        (unsigned)s_dev.sensor_acc_detail_log);
        return;
    }
#else
    if (strcmp(argv[1], "imu_view") == 0) {
        cli_reply(">ERR log: sensor stream off\r\n");
        return;
    }
#endif

#if !IMU_STREAM_LOG
    if (strcmp(argv[1], "imu") == 0 || strcmp(argv[1], "sensor_warn") == 0) {
        cli_reply(">ERR log: imu stream off\r\n");
        return;
    }
#endif

    if (argc < 3) {
        cli_reply(">ERR log: need subcommand + 0|1|on|off\r\n");
        return;
    }

    int v = parse_onoff(argv[2]);
    if (v < 0) {
        cli_reply(">ERR log: bad flag (use 0/1 on/off)\r\n");
        return;
    }

    uint32_t m = DbgLog_GetMask();

    if (strcmp(argv[1], "all") == 0) {
#if IMU_STREAM_LOG
        m = (v != 0) ? (DBG_LOG_IMU | DBG_LOG_MOTOR_ALL) : 0u;
#else
        m = (v != 0) ? DBG_LOG_MOTOR_ALL : 0u;
#endif
#if IMU_STREAM_LOG
    } else if (strcmp(argv[1], "imu") == 0) {
        if (v) {
            m |= DBG_LOG_IMU;
        } else {
            m &= ~DBG_LOG_IMU;
        }
#endif
    } else if (strcmp(argv[1], "pos") == 0) {
        if (v) {
            m |= DBG_LOG_MOTOR_POS;
        } else {
            m &= ~DBG_LOG_MOTOR_POS;
        }
    } else if (strcmp(argv[1], "warn") == 0 || strcmp(argv[1], "motor_warn") == 0) {
        if (v) {
            m |= DBG_LOG_MOTOR_WARN;
        } else {
            m &= ~DBG_LOG_MOTOR_WARN;
        }
#if IMU_STREAM_LOG
    } else if (strcmp(argv[1], "sensor_warn") == 0) {
        if (v) {
            m |= DBG_LOG_SENSOR_WARN;
        } else {
            m &= ~DBG_LOG_SENSOR_WARN;
        }
#endif
    } else if (strcmp(argv[1], "bus") == 0) {
        if (v) {
            m |= DBG_LOG_MOTOR_BUS;
        } else {
            m &= ~DBG_LOG_MOTOR_BUS;
        }
    } else if (strcmp(argv[1], "motor") == 0) {
        if (v) {
            m |= DBG_LOG_MOTOR_ALL;
        } else {
            m &= ~DBG_LOG_MOTOR_ALL;
        }
    } else if (strcmp(argv[1], "knob") == 0) {
#if DBG_CLI_KNOB_LOG
        if (v) {
            m |= DBG_LOG_KNOB;
        } else {
            m &= ~DBG_LOG_KNOB;
        }
#else
        cli_reply(">ERR log knob: not compiled\r\n");
        return;
#endif
    } else {
        cli_reply(">ERR log: unknown topic\r\n");
        return;
    }

    DbgLog_SetMask(m);
    cli_reply(">OK\r\n");
}

#if NZ001_HAS_MOTOR

static void cmd_motor(int argc, char *argv[])
{
    if (s_dev.enabled == 0u || s_dev.slot == DBG_CLI_DEV_SLOT_NONE) {
        cli_reply(">ERR motor: enter developer motor mode first (>dev on; >dev motor enter sN)\r\n");
        return;
    }

    if (argc < 4) {
        cli_reply(">ERR motor: need id deg mode (e.g. >motor 4 45.0 0)\r\n");
        return;
    }

    unsigned long id_ul = strtoul(argv[1], NULL, 0);
    float         deg    = (float)strtod(argv[2], NULL);
    unsigned long mode_ul = strtoul(argv[3], NULL, 0);

    if (id_ul > 255u || mode_ul > 255u) {
        cli_reply(">ERR motor: id/mode out of range\r\n");
        return;
    }

    if ((uint8_t)id_ul != s_dev_slots[s_dev.slot].id) {
        DBG_UART_Printf(">ERR motor: active dev motor is slot%u ID%u; use >dev motor exit before switching\r\n",
                        (unsigned)s_dev.slot,
                        (unsigned)s_dev_slots[s_dev.slot].id);
        return;
    }

    float ref_zero = 0.0f;
    float user_to_motor = 1.0f;
    if (!dev_build_control_reference(s_dev.slot, "motor target", &ref_zero, &user_to_motor, NULL)) {
        return;
    }
    float target_raw = wrap_deg_0_360(ref_zero + deg * user_to_motor);
    if (MotorBusCtrl_SetCommandById((uint8_t)id_ul, target_raw, (uint8_t)mode_ul) == 0u) {
        cli_reply(">ERR motor: invalid motor id\r\n");
        return;
    }
    KnobBridge_OnMotorTarget(s_dev.slot, target_raw);

    DBG_UART_Printf(">OK motor target=%.2f raw=%.2f\r\n", (double)deg, (double)target_raw);
}

#endif /* NZ001_HAS_MOTOR */

#ifndef KNOB_CLI_SET_SPEED_DEFAULT
#define KNOB_CLI_SET_SPEED_DEFAULT  1000u
#endif

#ifndef KNOB_CLI_SET_HOLD_MS
#define KNOB_CLI_SET_HOLD_MS  1500u
#endif

#define KNOB_POS_S(u16) ((int)(int16_t)(uint16_t)(u16))

static int32_t knob_cli_deg_f_to_x100(float deg)
{
    if (deg >= 0.0f) {
        return (int32_t)(deg * 100.0f + 0.5f);
    }
    return (int32_t)(deg * 100.0f - 0.5f);
}

static void knob_cli_format_deg(char *out, size_t out_sz, int32_t deg_x100)
{
    if (deg_x100 == KNOB_DEG_SKIP) {
        (void)snprintf(out, out_sz, "---");
        return;
    }
    int32_t ip  = deg_x100 / 100;
    int32_t frac = deg_x100 % 100;
    if (frac < 0) {
        frac = -frac;
    }
    (void)snprintf(out, out_sz, "%ld.%02lu", (long)ip, (unsigned long)frac);
}

#define KNOB_CLI_LE_U16(p) ((uint16_t)(uint8_t)(p)[0] | ((uint16_t)(uint8_t)(p)[1] << 8))

/* phase+lim 单次 unlock：0=ok 1=unlock 2=write 3=verify 4=mismatch */
static uint8_t knob_cli_eprom_phase_lim(knob_servo_t *ks, uint8_t sts_id,
                                        uint8_t phase_new, uint16_t lim_max_new,
                                        uint8_t wr_phase, uint8_t wr_lim,
                                        uint8_t *phase_rb, uint16_t *lim_max_rb,
                                        uint8_t *sts_err_out)
{
    uint8_t err = 0u;
    uint8_t buf[2];

    if (!sts_eprom_unlock(&ks->bus, sts_id)) {
        return 1u;
    }
    HAL_Delay(10u);
    if (wr_phase != 0u) {
        if (!sts_write_ex(&ks->bus, sts_id, STS_ADDR_PHASE, &phase_new, 1u, &err)) {
            (void)sts_eprom_lock(&ks->bus, sts_id);
            if (sts_err_out != NULL) {
                *sts_err_out = err;
            }
            return 2u;
        }
        HAL_Delay(10u);
    }
    if (wr_lim != 0u) {
        buf[0] = 0u;
        buf[1] = 0u;
        if (!sts_write_ex(&ks->bus, sts_id, STS_ADDR_MIN_ANGLE_LIM, buf, 2u, &err)) {
            (void)sts_eprom_lock(&ks->bus, sts_id);
            if (sts_err_out != NULL) {
                *sts_err_out = err;
            }
            return 2u;
        }
        HAL_Delay(10u);
        buf[0] = (uint8_t)(lim_max_new & 0xFFu);
        buf[1] = (uint8_t)(lim_max_new >> 8);
        if (!sts_write_ex(&ks->bus, sts_id, STS_ADDR_MAX_ANGLE_LIM, buf, 2u, &err)) {
            (void)sts_eprom_lock(&ks->bus, sts_id);
            if (sts_err_out != NULL) {
                *sts_err_out = err;
            }
            return 2u;
        }
        HAL_Delay(10u);
    }
    (void)sts_eprom_lock(&ks->bus, sts_id);
    HAL_Delay(10u);
    if (wr_phase != 0u) {
        uint8_t rb = 0u;
        if (!sts_read_ex(&ks->bus, sts_id, STS_ADDR_PHASE, 1u, &rb, &err)) {
            if (sts_err_out != NULL) {
                *sts_err_out = err;
            }
            return 3u;
        }
        if (phase_rb != NULL) {
            *phase_rb = rb;
        }
        if (rb != phase_new) {
            return 4u;
        }
    }
    if (wr_lim != 0u) {
        uint8_t lim[4];
        if (!sts_read_ex(&ks->bus, sts_id, STS_ADDR_MIN_ANGLE_LIM, 4u, lim, &err)) {
            if (sts_err_out != NULL) {
                *sts_err_out = err;
            }
            return 3u;
        }
        if (KNOB_CLI_LE_U16(lim) != 0u || KNOB_CLI_LE_U16(lim + 2) != lim_max_new) {
            return 4u;
        }
        if (lim_max_rb != NULL) {
            *lim_max_rb = KNOB_CLI_LE_U16(lim + 2);
        }
    }
    return 0u;
}

static void knob_cli_phase_mask_set(knob_servo_t *ks, uint8_t ch, uint8_t phase_val)
{
    if (ks == NULL || ch >= (uint8_t)KNOB_SERVO_N) {
        return;
    }
    if ((phase_val & STS_PHASE_BIT4_MULTI) != 0u) {
        ks->phase_multi_mask |= (uint8_t)(1u << ch);
    } else {
        ks->phase_multi_mask &= (uint8_t)~(uint8_t)(1u << ch);
    }
}

static void cmd_knob(int argc, char *argv[])
{
    if (argc >= 2 && argv[1] != NULL) {
        to_lower_inplace(argv[1]);
        if (strcmp(argv[1], "bridge") == 0) {
#if NZ001_KNOB_BRIDGE_ENABLE && DBG_CLI_KNOB_BRIDGE_LOG
            if (argc >= 3) {
                to_lower_inplace(argv[2]);
                if (strcmp(argv[2], "log") == 0 && argc >= 4) {
                    int v = parse_onoff(argv[3]);
                    if (v < 0) {
                        cli_reply(">ERR kbr: log 0|1\r\n");
                        return;
                    }
                    KnobBridge_SetDebugLog((uint8_t)((v != 0) ? 1u : 0u));
                }
            }
            DBG_UART_Printf(">OK kbr log=%u\r\n", (unsigned)KnobBridge_GetDebugLog());
#else
            cli_reply(">ERR kbr: not compiled\r\n");
#endif
            return;
        }
        if (strcmp(argv[1], "set") == 0) {
            if (argc < 4) {
                cli_reply(">ERR kset: ch deg [sp]\r\n");
                return;
            }
            if (s_knob_cli == NULL) {
                cli_reply(">ERR knob:nobind\r\n");
                return;
            }
            {
                unsigned long ch_ul = strtoul(argv[2], NULL, 0);
                float deg = (float)strtod(argv[3], NULL);
                unsigned long speed_ul = (argc >= 5) ? strtoul(argv[4], NULL, 0) : (unsigned long)KNOB_CLI_SET_SPEED_DEFAULT;
                uint8_t ch;
                int32_t deg_lim_x100 = (int32_t)KNOB_DEG_X100_SET_LIMIT;
                float deg_min = (float)(-deg_lim_x100) / 100.0f;
                float deg_max = (float)deg_lim_x100 / 100.0f;

                if (ch_ul >= (unsigned long)KNOB_SERVO_N) {
                    cli_reply(">ERR kset: ch0..5\r\n");
                    return;
                }
                if (deg < deg_min || deg > deg_max) {
                    DBG_UART_Printf(">ERR kset deg %.1f..%.1f\r\n",
                                    (double)deg_min, (double)deg_max);
                    return;
                }
                if (speed_ul == 0u || speed_ul > 65535u) {
                    cli_reply(">ERR kset: sp1..65535\r\n");
                    return;
                }
                ch = (uint8_t)ch_ul;
                if (KnobBridge_IsKnobCliWriteAllowed(ch) == 0u) {
                    DBG_UART_Printf(">ERR kset ch%u own=%c\r\n",
                                    (unsigned)ch,
                                    KnobBridge_GetOwnerChar(ch));
                    return;
                }
                if ((s_knob_cli->online_mask & (uint8_t)(1u << ch)) == 0u) {
                    cli_reply(">ERR kset: offline\r\n");
                    return;
                }

                {
                    knob_one_write_result_t wr;
                    int32_t deg_x100 = knob_cli_deg_f_to_x100(deg);

                    if (!knob_write_one_rel_signed_x100(s_knob_cli,
                                                          ch,
                                                          deg_x100,
                                                          0u,
                                                          (uint16_t)speed_ul,
                                                          &wr)) {
                        if (wr.read_err != 0u) {
                            DBG_UART_Printf(">ERR kset ch%u id%u rd e=%02X\r\n",
                                            (unsigned)ch,
                                            (unsigned)wr.sts_id,
                                            (unsigned)wr.read_err);
                        } else if (wr.goal_wr_err != 0u) {
                            DBG_UART_Printf(">ERR kset ch%u id%u wr e=%02X g_s=%d\r\n",
                                            (unsigned)ch,
                                            (unsigned)wr.sts_id,
                                            (unsigned)wr.goal_wr_err,
                                            KNOB_POS_S(wr.goal_ext_raw));
                        } else if (wr.torque_err != 0u) {
                            DBG_UART_Printf(">ERR kset ch%u id%u tq e=%02X\r\n",
                                            (unsigned)ch,
                                            (unsigned)wr.sts_id,
                                            (unsigned)wr.torque_err);
                        } else {
                            cli_reply(">ERR kset:fail\r\n");
                        }
                        return;
                    }

                    KnobBridge_NotifyCliKnobWrite((uint32_t)KNOB_CLI_SET_HOLD_MS);
                    DBG_UART_Printf(">OK kset ch%u id%u %.2f rel=%u g_s=%d abs_s %d->%d\r\n",
                                    (unsigned)ch,
                                    (unsigned)wr.sts_id,
                                    (double)deg,
                                    (unsigned)wr.rel_raw,
                                    KNOB_POS_S(wr.goal_ext_raw),
                                    KNOB_POS_S(wr.abs_before),
                                    KNOB_POS_S(wr.abs_after));
                }
            }
            return;
        }
        if (strcmp(argv[1], "rawlog") == 0) {
#if DBG_CLI_KNOB_LOG
            int v;
            if (argc < 3) {
                cli_reply(">ERR rawlog:0|1\r\n");
                return;
            }
            v = parse_onoff(argv[2]);
            if (v < 0) {
                cli_reply(">ERR rawlog:0|1\r\n");
                return;
            }
            s_knob_raw_stream = (uint8_t)((v != 0) ? 1u : 0u);
            DBG_UART_Printf(">OK rawlog=%u\r\n", (unsigned)s_knob_raw_stream);
#else
            cli_reply(">ERR rawlog: not compiled\r\n");
#endif
            return;
        }
        if (strcmp(argv[1], "zero") == 0) {
            if (s_knob_cli == NULL) {
                cli_reply(">ERR knob:nobind\r\n");
                return;
            }
            if (argc < 3) {
                cli_reply(">ERR kzero:show|save\r\n");
                return;
            }
            to_lower_inplace(argv[2]);
            if (strcmp(argv[2], "show") == 0) {
                DBG_UART_Printf(">OK kzero %u %u %u %u %u %u\r\n",
                                (unsigned)s_knob_cli->zero.zero_raw[0],
                                (unsigned)s_knob_cli->zero.zero_raw[1],
                                (unsigned)s_knob_cli->zero.zero_raw[2],
                                (unsigned)s_knob_cli->zero.zero_raw[3],
                                (unsigned)s_knob_cli->zero.zero_raw[4],
                                (unsigned)s_knob_cli->zero.zero_raw[5]);
                return;
            }
            if (strcmp(argv[2], "save") == 0) {
                if (!knob_zero_calibrate_now(s_knob_cli)) {
                    cli_reply(">ERR kzero:save\r\n");
                    return;
                }
                DBG_UART_Printf(">OK kzs %u %u %u %u %u %u\r\n",
                                (unsigned)s_knob_cli->zero.zero_raw[0],
                                (unsigned)s_knob_cli->zero.zero_raw[1],
                                (unsigned)s_knob_cli->zero.zero_raw[2],
                                (unsigned)s_knob_cli->zero.zero_raw[3],
                                (unsigned)s_knob_cli->zero.zero_raw[4],
                                (unsigned)s_knob_cli->zero.zero_raw[5]);
                return;
            }
            cli_reply(">ERR kzero:show|save\r\n");
            return;
        }
        if (strcmp(argv[1], "phase") == 0) {
            if (s_knob_cli == NULL) {
                cli_reply(">ERR knob:nobind\r\n");
                return;
            }
            if (argc < 4) {
                cli_reply(">ERR kph: query ch|multi ch 0|1\r\n");
                return;
            }
            to_lower_inplace(argv[2]);
            {
                unsigned long ch_ul = strtoul(argv[3], NULL, 0);
                uint8_t ch;
                uint8_t sts_id;
                uint8_t rd_err = 0u;
                uint8_t v = 0u;

                if (ch_ul >= (unsigned long)KNOB_SERVO_N) {
                    cli_reply(">ERR kph: ch 0..5\r\n");
                    return;
                }
                ch = (uint8_t)ch_ul;
                if ((s_knob_cli->online_mask & (uint8_t)(1u << ch)) == 0u) {
                    cli_reply(">ERR kph: offline\r\n");
                    return;
                }
                sts_id = s_knob_cli->ids[ch];

                if (strcmp(argv[2], "query") == 0) {
                    uint8_t lim[4];
                    uint16_t lim_mx = 0u;

                    if (!sts_read_ex(&s_knob_cli->bus, sts_id, STS_ADDR_PHASE, 1u, &v, &rd_err)) {
                        DBG_UART_Printf(">ERR kph q ch%u id%u e=0x%02X\r\n",
                                        (unsigned)ch, (unsigned)sts_id, (unsigned)rd_err);
                        return;
                    }
                    if (sts_read_ex(&s_knob_cli->bus, sts_id, STS_ADDR_MIN_ANGLE_LIM, 4u, lim, &rd_err)) {
                        lim_mx = KNOB_CLI_LE_U16(lim + 2);
                    }
                    DBG_UART_Printf(">OK kph ch%u v=%u b4=%u mx=%u\r\n",
                                    (unsigned)ch,
                                    (unsigned)v,
                                    (unsigned)((v & STS_PHASE_BIT4_MULTI) != 0u),
                                    (unsigned)lim_mx);
                    knob_cli_phase_mask_set(s_knob_cli, ch, v);
                    return;
                }
                if (strcmp(argv[2], "multi") == 0) {
                    int on;
                    uint8_t oldv;
                    uint8_t newv;
                    uint8_t lim[4];
                    uint16_t old_mx;
                    uint16_t new_mx;
                    uint8_t wr_phase;
                    uint8_t wr_lim;
                    uint8_t wr_err = 0u;
                    uint8_t rb = 0u;
                    uint16_t rb_mx = 0u;
                    uint8_t rc;

                    if (argc < 5) {
                        cli_reply(">ERR kph: multi ch 0|1\r\n");
                        return;
                    }
                    on = parse_onoff(argv[4]);
                    if (on < 0) {
                        cli_reply(">ERR kph: multi ch 0|1\r\n");
                        return;
                    }
                    if (!sts_read_ex(&s_knob_cli->bus, sts_id, STS_ADDR_PHASE, 1u, &oldv, &rd_err)) {
                        DBG_UART_Printf(">ERR kph rd ch%u id%u e=0x%02X\r\n",
                                        (unsigned)ch, (unsigned)sts_id, (unsigned)rd_err);
                        return;
                    }
                    if (!sts_read_ex(&s_knob_cli->bus, sts_id, STS_ADDR_MIN_ANGLE_LIM, 4u, lim, &rd_err)) {
                        DBG_UART_Printf(">ERR kph lm ch%u id%u e=0x%02X\r\n",
                                        (unsigned)ch, (unsigned)sts_id, (unsigned)rd_err);
                        return;
                    }
                    old_mx = KNOB_CLI_LE_U16(lim + 2);
                    newv = (on != 0)
                               ? (uint8_t)(oldv | STS_PHASE_BIT4_MULTI)
                               : (uint8_t)(oldv & (uint8_t)~STS_PHASE_BIT4_MULTI);
                    new_mx = (on != 0) ? 0u : (uint16_t)STS_ANGLE_LIM_SINGLE_MAX;
                    wr_phase = (newv != oldv) ? 1u : 0u;
                    wr_lim = (new_mx != old_mx || KNOB_CLI_LE_U16(lim) != 0u) ? 1u : 0u;
                    if (wr_phase == 0u && wr_lim == 0u) {
                        DBG_UART_Printf(">OK kph m ch%u v=%u b4=%u mx=%u\r\n",
                                        (unsigned)ch,
                                        (unsigned)oldv,
                                        (unsigned)((oldv & STS_PHASE_BIT4_MULTI) != 0u),
                                        (unsigned)old_mx);
                        knob_cli_phase_mask_set(s_knob_cli, ch, oldv);
                        return;
                    }
                    rc = knob_cli_eprom_phase_lim(s_knob_cli, sts_id, newv, new_mx,
                                                   wr_phase, wr_lim, &rb, &rb_mx, &wr_err);
                    if (rc != 0u) {
                        DBG_UART_Printf(">ERR kph rc=%u ch%u id%u e=0x%02X\r\n",
                                        (unsigned)rc, (unsigned)ch, (unsigned)sts_id, (unsigned)wr_err);
                        return;
                    }
                    if (wr_phase == 0u) {
                        rb = oldv;
                    }
                    if (wr_lim == 0u) {
                        rb_mx = old_mx;
                    }
                    DBG_UART_Printf(">OK kph m ch%u b4=%u mx=%u\r\n",
                                    (unsigned)ch,
                                    (unsigned)((rb & STS_PHASE_BIT4_MULTI) != 0u),
                                    (unsigned)rb_mx);
                    knob_cli_phase_mask_set(s_knob_cli, ch, rb);
                    return;
                }
            }
            cli_reply(">ERR kph: query|multi\r\n");
            return;
        }
        if (strcmp(argv[1], "query") != 0) {
            cli_reply(">ERR knob:cmd\r\n");
            return;
        }
    }
#if DBG_CLI_KNOB_LOG
    if (s_knob_cli == NULL) {
        cli_reply(">ERR knob:nobind\r\n");
        return;
    }

    int32_t deg[KNOB_SERVO_N];
    if (!knob_manual_read_rel_deg_signed_x100(s_knob_cli, deg)) {
        cli_reply(">ERR knob:rd\r\n");
        return;
    }

    char  cell[20];
    char  line[160];
    size_t pos = 0u;
    pos += (size_t)snprintf(line + pos, sizeof(line) - pos, ">OK knob ");
    for (int i = 0; i < KNOB_SERVO_N; ++i) {
        knob_cli_format_deg(cell, sizeof(cell), deg[i]);
        pos += (size_t)snprintf(line + pos, sizeof(line) - pos, "%s%s", (i > 0) ? " " : "", cell);
        if (pos >= sizeof(line)) {
            break;
        }
    }
    pos += (size_t)snprintf(line + pos, sizeof(line) - pos, "\r\n");
    (void)pos;
    cli_reply(line);
#else
    if (argc >= 2) {
        cli_reply(">ERR knob:cmd\r\n");
    } else {
        cli_reply(">ERR knob: not compiled\r\n");
    }
#endif
}

static void dev_print_status(void)
{
    if (s_dev.slot == DBG_CLI_DEV_SLOT_NONE) {
        DBG_UART_Printf(">OK dev=%u joint=none sensor=%u slog=%u mlog_raw=%u mlog_cmd=%u stream=%u acc_detail=%u\r\n",
                        (unsigned)s_dev.enabled,
                        (unsigned)s_dev.sensor_on,
                        (unsigned)s_dev.sensor_log,
                        (unsigned)s_dev.motor_log_raw,
                        (unsigned)s_dev.motor_log_cmd,
                        (unsigned)s_dev.stream_realtime,
                        (unsigned)s_dev.sensor_acc_detail_log);
        return;
    }

    const dev_slot_cfg_t *cfg = &s_dev_slots[s_dev.slot];
    ImuJointCalib_t jc;
    memset(&jc, 0, sizeof(jc));
    (void)ImuBus_GetJointCalib(s_dev.slot, &jc);
    DBG_UART_Printf(">OK dev=%u joint%u id%u parent%u child%u sensor=%u slog=%u mlog_raw=%u mlog_cmd=%u stream=%u acc_detail=%u parent_ax=%s child_ax=%s axis_valid=%u zero_valid=%u motor_zero=%u sign=%d scale=%.3f rawgain=%.3f cfgflash=%u\r\n",
                    (unsigned)s_dev.enabled,
                    (unsigned)s_dev.slot,
                    (unsigned)cfg->id,
                    (unsigned)jc.parent_ch,
                    (unsigned)jc.child_ch,
                    (unsigned)s_dev.sensor_on,
                    (unsigned)s_dev.sensor_log,
                    (unsigned)s_dev.motor_log_raw,
                    (unsigned)s_dev.motor_log_cmd,
                    (unsigned)s_dev.stream_realtime,
                    (unsigned)s_dev.sensor_acc_detail_log,
                    ImuBus_SensorAxisIdName(jc.parent_axis_id),
                    ImuBus_SensorAxisIdName(jc.child_axis_id),
                    (unsigned)jc.axis_valid,
                    (unsigned)jc.zero_valid,
                    (unsigned)s_dev.motor_zero_valid[s_dev.slot],
                    (int)jc.sign,
                    (double)jc.scale,
                    (double)jc.raw_per_motor_gain,
                    (unsigned)ImuBus_JointCalibsLoadedFromFlash());
}

static void dev_exit_motor(void)
{
#if NZ001_HAS_MOTOR
    dev_zero_align_abort("motor_exit");
#endif
#if IMU_AXIS_CAL_ENABLE
    dev_cal_auto_abort("motor_exit");
    dev_cal_auto_reset();
    ImuBus_AxisCalAbort();
#endif
    dev_cal_motor_unload_end();
#if !NZ001_HAS_MOTOR
    ProtoMotor_MasterPollDisable();
#endif
    s_dev.slot = DBG_CLI_DEV_SLOT_NONE;
    s_dev.sensor_on = 0u;
    s_dev.sensor_log = 0u;
    s_dev.motor_log_raw = 0u;
    s_dev.motor_log_cmd = 0u;
    s_dev.sensor_acc_detail_log = 0u;
    s_dev.sensor_cal_quat_log = 0u;
    dev_clear_param_pending();
    dev_reset_sensor_baseline();
}

#if NZ001_HAS_MOTOR

static uint8_t dev_param_set_field(MotorModeProfile_t *p, const char *name, const char *value)
{
    if (p == NULL || name == NULL || value == NULL) {
        return 0u;
    }

    if (strcmp(name, "go_t") == 0 || strcmp(name, "t") == 0 || strcmp(name, "torque") == 0) {
        p->go_torque_nm = (float)strtod(value, NULL);
    } else if (strcmp(name, "go_w") == 0 || strcmp(name, "w") == 0) {
        p->go_w_rad_s = (float)strtod(value, NULL);
    } else if (strcmp(name, "go_kp") == 0 || strcmp(name, "kp") == 0) {
        p->go_kp = (float)strtod(value, NULL);
    } else if (strcmp(name, "go_kw") == 0 || strcmp(name, "kw") == 0 || strcmp(name, "kd") == 0) {
        p->go_kw = (float)strtod(value, NULL);
    } else if (strcmp(name, "lk_speed") == 0 || strcmp(name, "speed") == 0 || strcmp(name, "lk_spd") == 0) {
        unsigned long v = strtoul(value, NULL, 0);
        p->lk_max_speed_dps_x100 = (uint32_t)v;
    } else {
        return 0u;
    }
    return 1u;
}

static void cmd_dev_motor_param(int argc, char *argv[])
{
    MotorModeProfile_t cur;
    uint8_t active_mode = 0u;

    if (argc >= 4) {
        to_lower_inplace(argv[3]);
        if (strcmp(argv[3], "reject") == 0 || strcmp(argv[3], "cancel") == 0) {
            uint8_t was = s_dev.param_pending;
            dev_clear_param_pending();
            if (was == DBG_CLI_PARAM_PENDING_NONE) {
                cli_reply(">OK param pending: none\r\n");
            } else if (was == DBG_CLI_PARAM_PENDING_MODE) {
                cli_reply(">OK param pending RAM save cancelled (mode slot unchanged)\r\n");
            } else {
                cli_reply(">OK param pending flash save cancelled (Flash unchanged)\r\n");
            }
            return;
        }
        if (strcmp(argv[3], "show") == 0) {
            uint8_t print_all = 1u;
            uint8_t one = 0u;
            if (argc >= 5) {
                to_lower_inplace(argv[4]);
                if (strcmp(argv[4], "all") == 0) {
                    print_all = 1u;
                } else {
                    unsigned long m = strtoul(argv[4], NULL, 0);
                    if (m >= MOTOR_MODE_PROFILE_COUNT) {
                        cli_reply(">ERR param show: mode 0..3 or all\r\n");
                        return;
                    }
                    print_all = 0u;
                    one = (uint8_t)m;
                }
            }
            if (print_all != 0u) {
                for (uint8_t i = 0u; i < MOTOR_MODE_PROFILE_COUNT; i++) {
                    MotorModeProfile_t p;
                    if (MotorBusCtrl_GetModeProfile(i, &p)) {
                        dev_print_profile_line("[DEV][PARAM] mode", i, &p);
                    }
                }
                cli_reply(">OK param show all modes\r\n");
            } else {
                MotorModeProfile_t p;
                if (!MotorBusCtrl_GetModeProfile(one, &p)) {
                    cli_reply(">ERR param show: read failed\r\n");
                    return;
                }
                dev_print_profile_line("[DEV][PARAM] mode", one, &p);
                cli_reply(">OK param show one mode\r\n");
            }
            return;
        }
    }

    if (!dev_get_active_profile(&cur, &active_mode)) {
        cli_reply(">ERR dev motor param: no active motor/profile\r\n");
        return;
    }

    if (argc < 4) {
        dev_print_profile_line("[DEV][PARAM] active", active_mode, &cur);
        cli_reply(">OK fields: go_t go_w go_kp go_kw lk_speed (use param show for modes 0..3)\r\n");
        return;
    }

    /* argv[3] already lowercased when argc >= 4 */
    if (strcmp(argv[3], "set") == 0) {
        if (argc < 6) {
            cli_reply(">ERR param set: need field value\r\n");
            return;
        }
        to_lower_inplace(argv[4]);
        if (!dev_param_set_field(&cur, argv[4], argv[5])) {
            cli_reply(">ERR param set: bad field/value\r\n");
            return;
        }
        if (!MotorBusCtrl_SetModeProfile(active_mode, &cur)) {
            cli_reply(">ERR param set: value out of safe range\r\n");
            return;
        }
        dev_clear_param_pending();
        dev_print_profile_line(">OK param set", active_mode, &cur);
        return;
    }

    if (strcmp(argv[3], "save") == 0) {
        if (argc < 5) {
            cli_reply(">ERR param save: need mode 0..3\r\n");
            return;
        }
        unsigned long m = strtoul(argv[4], NULL, 0);
        MotorModeProfile_t oldp;
        if (m >= MOTOR_MODE_PROFILE_COUNT || !MotorBusCtrl_GetModeProfile((uint8_t)m, &oldp)) {
            cli_reply(">ERR param save: invalid mode\r\n");
            return;
        }
        s_dev.param_pending = DBG_CLI_PARAM_PENDING_MODE;
        s_dev.param_pending_mode = (uint8_t)m;
        s_dev.param_pending_profile = cur;
        dev_print_profile_line("[DEV][PARAM] current", active_mode, &cur);
        dev_print_profile_line("[DEV][PARAM] old", (uint8_t)m, &oldp);
        cli_reply("Confirm RAM save: >dev motor param confirm\r\n");
        return;
    }

    if (strcmp(argv[3], "confirm") == 0) {
        if (s_dev.param_pending == DBG_CLI_PARAM_PENDING_MODE) {
            if (!MotorBusCtrl_SetModeProfile(s_dev.param_pending_mode, &s_dev.param_pending_profile)) {
                cli_reply(">ERR param confirm: RAM save failed\r\n");
            } else {
                dev_print_profile_line(">OK param saved RAM", s_dev.param_pending_mode, &s_dev.param_pending_profile);
            }
            dev_clear_param_pending();
            return;
        }
        if (s_dev.param_pending == DBG_CLI_PARAM_PENDING_FLASH) {
            if (dev_save_all_config()) {
                cli_reply(">OK param flash saved all modes\r\n");
            } else {
                cli_reply(">ERR param flash save failed\r\n");
            }
            dev_clear_param_pending();
            return;
        }
        cli_reply(">ERR param confirm: no pending save\r\n");
        return;
    }

    if (strcmp(argv[3], "flash") == 0) {
        if (argc < 5) {
            cli_reply(">ERR param flash: use save\r\n");
            return;
        }
        to_lower_inplace(argv[4]);
        if (strcmp(argv[4], "save") != 0) {
            cli_reply(">ERR param flash: use save\r\n");
            return;
        }
        s_dev.param_pending = DBG_CLI_PARAM_PENDING_FLASH;
        for (uint8_t i = 0u; i < MOTOR_MODE_PROFILE_COUNT; i++) {
            MotorModeProfile_t p;
            if (MotorBusCtrl_GetModeProfile(i, &p)) {
                dev_print_profile_line("[DEV][PARAM] flash", i, &p);
            }
        }
        cli_reply("Confirm Flash write: >dev motor param confirm\r\n");
        return;
    }

    if (strcmp(argv[3], "defaults") == 0) {
        MotorBusCtrl_ResetModeProfilesDefault();
        dev_clear_param_pending();
        cli_reply(">OK param defaults loaded to RAM; use flash save to persist\r\n");
        return;
    }

    cli_reply(">ERR param: use show|set|save|reject|confirm|flash|defaults\r\n");
}

static void cmd_dev_motor(int argc, char *argv[])
{
    if (s_dev.enabled == 0u) {
        cli_reply(">ERR dev motor: enable developer mode first (>dev on)\r\n");
        return;
    }
    if (argc < 3) {
        cli_reply(">ERR dev motor: use enter|exit|status|target|step|mode|param\r\n");
        return;
    }

    to_lower_inplace(argv[2]);

    if (strcmp(argv[2], "status") == 0) {
        dev_print_status();
        return;
    }

    if (strcmp(argv[2], "exit") == 0) {
        dev_exit_motor();
        cli_reply(">OK dev motor exited\r\n");
        return;
    }

    if (strcmp(argv[2], "enter") == 0) {
        uint8_t slot = DBG_CLI_DEV_SLOT_NONE;
        if (s_dev.slot != DBG_CLI_DEV_SLOT_NONE) {
            DBG_UART_Printf(">ERR dev motor: slot%u ID%u already active; use >dev motor exit first\r\n",
                            (unsigned)s_dev.slot,
                            (unsigned)s_dev_slots[s_dev.slot].id);
            return;
        }
        if (argc < 4) {
            cli_reply(">ERR dev motor enter: need slot (s0..s5) or id token (id4)\r\n");
            return;
        }
        to_lower_inplace(argv[3]);
        if (!dev_parse_slot_token(argv[3], &slot)) {
            cli_reply(">ERR dev motor enter: valid slots s0..s5; ids id4,id5,id6,id1,id2,id3\r\n");
            return;
        }
        s_dev.slot = slot;
        s_dev.sensor_on = 0u;
        s_dev.sensor_log = 0u;
        s_dev.sensor_acc_detail_log = 0u;
        s_dev.sensor_cal_quat_log = 0u;
        s_dev.last_motor_log_ms = 0u;
        s_dev.last_sensor_check_ms = 0u;
        s_dev.last_sensor_warn_ms = 0u;
        s_dev.last_sensor_stale_warn_ms = 0u;
        dev_reset_sensor_baseline();
#if !NZ001_HAS_MOTOR
        dev_motor_poll_apply();
#endif
        DBG_UART_Printf(">OK dev motor slot%u ID%u IMU%u active\r\n",
                        (unsigned)slot,
                        (unsigned)s_dev_slots[slot].id,
                        (unsigned)s_dev_slots[slot].imu_ch);
        return;
    }

    if (s_dev.slot == DBG_CLI_DEV_SLOT_NONE) {
        cli_reply(">ERR dev motor: no active motor; use >dev motor enter sN\r\n");
        return;
    }

    if (strcmp(argv[2], "param") == 0) {
        cmd_dev_motor_param(argc, argv);
        return;
    }

    if (strcmp(argv[2], "target") == 0) {
        if (argc < 4) {
            cli_reply(">ERR dev motor target: need deg [mode]\r\n");
            return;
        }
        float deg = (float)strtod(argv[3], NULL);
        float ref_zero = 0.0f;
        float user_to_motor = 1.0f;
        if (!dev_build_control_reference(s_dev.slot, "motor target", &ref_zero, &user_to_motor, NULL)) {
            return;
        }
        float target_raw = wrap_deg_0_360(ref_zero + deg * user_to_motor);
        unsigned long mode = (argc >= 5) ? strtoul(argv[4], NULL, 0) : 0u;
        if (mode > 255u) {
            cli_reply(">ERR dev motor target: mode out of range\r\n");
            return;
        }
        if (!MotorBusCtrl_SetCommandById(s_dev_slots[s_dev.slot].id, target_raw, (uint8_t)mode)) {
            cli_reply(">ERR dev motor target: command rejected\r\n");
            return;
        }
        KnobBridge_OnMotorTarget(s_dev.slot, target_raw);
        DBG_UART_Printf(">OK dev motor ID%u target %.2f raw %.2f mode %lu\r\n",
                        (unsigned)s_dev_slots[s_dev.slot].id,
                        (double)deg,
                        (double)target_raw,
                        mode);
        return;
    }

    if (strcmp(argv[2], "step") == 0) {
        if (argc < 4) {
            cli_reply(">ERR dev motor step: need deg_delta [mode]\r\n");
            return;
        }
        float here = 0.0f;
        if (!dev_get_motor_angle(s_dev.slot, &here)) {
            cli_reply(">ERR dev motor step: no current motor feedback yet\r\n");
            return;
        }
        float delta = (float)strtod(argv[3], NULL);
        float ref_zero = 0.0f;
        float user_to_motor = 1.0f;
        if (!dev_build_control_reference(s_dev.slot, "motor step", &ref_zero, &user_to_motor, NULL)) {
            return;
        }
        float target = wrap_deg_0_360(here + delta * user_to_motor);
        unsigned long mode = (argc >= 5) ? strtoul(argv[4], NULL, 0) : 0u;
        if (mode > 255u) {
            cli_reply(">ERR dev motor step: mode out of range\r\n");
            return;
        }
        if (!MotorBusCtrl_SetCommandById(s_dev_slots[s_dev.slot].id, target, (uint8_t)mode)) {
            cli_reply(">ERR dev motor step: command rejected\r\n");
            return;
        }
        KnobBridge_OnMotorTarget(s_dev.slot, target);
        DBG_UART_Printf(">OK dev motor ID%u step %.2f -> %.2f raw %.2f mode %lu\r\n",
                        (unsigned)s_dev_slots[s_dev.slot].id,
                        (double)delta,
                        (double)dev_motor_display_angle(s_dev.slot, target),
                        (double)target,
                        mode);
        return;
    }

    if (strcmp(argv[2], "mode") == 0) {
        if (argc < 4) {
            cli_reply(">ERR dev motor mode: need mode\r\n");
            return;
        }
        unsigned long mode = strtoul(argv[3], NULL, 0);
        if (mode > 255u || !MotorBusCtrl_SetModeById(s_dev_slots[s_dev.slot].id, (uint8_t)mode)) {
            cli_reply(">ERR dev motor mode: invalid mode\r\n");
            return;
        }
        DBG_UART_Printf(">OK dev motor ID%u mode %lu\r\n",
                        (unsigned)s_dev_slots[s_dev.slot].id,
                        mode);
        return;
    }

    cli_reply(">ERR dev motor: unknown subcommand\r\n");
}

#endif /* NZ001_HAS_MOTOR */

#if !NZ001_HAS_MOTOR

#if MOTOR_GO_TRAJ_TRACE
static void dev_motor_trace_print_item(const Nz001GoTrajTraceItem *it)
{
    if (it == NULL) {
        return;
    }
    DBG_UART_Printf("[GO_TR] t=%lu dt=%u j=%u id=%u m=%u f=0x%02X"
                    " tf=%.2f th=%.2f cmd=%.2f e=%.2f L=%.2f v=%.2f pd=%.2f\r\n",
                    (unsigned long)it->tick_ms,
                    (unsigned)it->dt_ms,
                    (unsigned)it->joint,
                    (unsigned)it->motor_id,
                    (unsigned)it->mode,
                    (unsigned)it->flags,
                    (double)it->target_deg,
                    (double)it->fb_deg,
                    (double)it->cmd_deg,
                    (double)it->remain_deg,
                    (double)it->lead_deg,
                    (double)it->vel_dps,
                    (double)it->pd_err_deg);
}
#endif /* MOTOR_GO_TRAJ_TRACE */

static void cmd_dev_motor_remote(int argc, char *argv[])
{
    if (s_dev.enabled == 0u) {
        cli_reply(">ERR dev motor: enable developer mode first (>dev on)\r\n");
        return;
    }
    if (argc < 3) {
#if MOTOR_GO_TRAJ_TRACE
        cli_reply(">ERR dev motor: use status|log|target|step|mode|trace (need >dev sensor select sN)\r\n");
#else
        cli_reply(">ERR dev motor: use status|log|target|step|mode (need >dev sensor select sN)\r\n");
#endif
        return;
    }

    to_lower_inplace(argv[2]);

    if (strcmp(argv[2], "status") == 0) {
        dev_print_status();
        return;
    }

    if (strcmp(argv[2], "log") == 0) {
#if DBG_CLI_DEV_MOTOR_STREAM_LOG
        if (argc < 4) {
            cli_reply(">ERR dev motor log: use 0|1|status or raw|cmd 0|1\r\n");
            return;
        }

        to_lower_inplace(argv[3]);
        if (strcmp(argv[3], "status") == 0) {
            DBG_UART_Printf(">OK dev motor log raw=%u cmd=%u stream=%u\r\n",
                            (unsigned)s_dev.motor_log_raw,
                            (unsigned)s_dev.motor_log_cmd,
                            (unsigned)s_dev.stream_realtime);
            return;
        }
        if (s_dev.slot == DBG_CLI_DEV_SLOT_NONE) {
            cli_reply(">ERR dev motor log: select joint first (>dev sensor select sN)\r\n");
            return;
        }

        if (argc >= 5 && (strcmp(argv[3], "raw") == 0 || strcmp(argv[3], "cmd") == 0)) {
            int v = parse_onoff(argv[4]);
            if (v < 0) {
                cli_reply(">ERR dev motor log: bad flag\r\n");
                return;
            }
            if (strcmp(argv[3], "raw") == 0) {
                s_dev.motor_log_raw = (v != 0) ? 1u : 0u;
            } else {
                s_dev.motor_log_cmd = (v != 0) ? 1u : 0u;
            }
            dev_motor_poll_apply();
            DBG_UART_Printf(">OK dev motor log raw=%u cmd=%u\r\n",
                            (unsigned)s_dev.motor_log_raw,
                            (unsigned)s_dev.motor_log_cmd);
            return;
        }

        if (argc == 4) {
            int v = parse_onoff(argv[3]);
            if (v < 0) {
                cli_reply(">ERR dev motor log: need 0|1|status or raw|cmd 0|1\r\n");
                return;
            }
            s_dev.motor_log_raw = (v != 0) ? 1u : 0u;
            dev_motor_poll_apply();
            DBG_UART_Printf(">OK dev motor log raw=%u cmd=%u\r\n",
                            (unsigned)s_dev.motor_log_raw,
                            (unsigned)s_dev.motor_log_cmd);
            return;
        }

        cli_reply(">ERR dev motor log: use 0|1|status or raw|cmd 0|1\r\n");
#else
        cli_reply(">ERR dev motor log: motor stream off\r\n");
#endif
        return;
    }

    if (s_dev.slot == DBG_CLI_DEV_SLOT_NONE) {
        cli_reply(">ERR dev motor: select joint first (>dev sensor select sN)\r\n");
        return;
    }

    if (strcmp(argv[2], "target") == 0) {
        if (argc < 4) {
            cli_reply(">ERR dev motor target: need deg [mode]\r\n");
            return;
        }
        {
            float deg = (float)strtod(argv[3], NULL);
            float ref_zero = 0.0f;
            float user_to_motor = 1.0f;
            if (!dev_build_control_reference(s_dev.slot, "motor target", &ref_zero, &user_to_motor, NULL)) {
                return;
            }
            float target_raw = wrap_deg_0_360(ref_zero + deg * user_to_motor);
            unsigned long mode = (argc >= 5) ? strtoul(argv[4], NULL, 0) : 0u;
            if (mode >= DBG_CLI_DEV_MODE_COUNT) {
                cli_reply(">ERR dev motor target: mode out of range\r\n");
                return;
            }
            if (!dev_remote_set_command(s_dev.slot, target_raw, (uint8_t)mode)) {
                dev_print_remote_error("dev motor target");
                return;
            }
            KnobBridge_OnMotorTarget(s_dev.slot, target_raw);
            DBG_UART_Printf(">OK dev motor slot%u ID%u target %.2f raw %.2f mode %lu\r\n",
                            (unsigned)s_dev.slot,
                            (unsigned)s_dev_slots[s_dev.slot].id,
                            (double)deg,
                            (double)target_raw,
                            mode);
        }
        return;
    }

    if (strcmp(argv[2], "step") == 0) {
        if (argc < 4) {
            cli_reply(">ERR dev motor step: need deg_delta [mode]\r\n");
            return;
        }
        {
            float here = 0.0f;
            if (!dev_get_motor_angle(s_dev.slot, &here)) {
                cli_reply(">ERR dev motor step: no motor feedback yet\r\n");
                return;
            }
            float delta = (float)strtod(argv[3], NULL);
            float ref_zero = 0.0f;
            float user_to_motor = 1.0f;
            if (!dev_build_control_reference(s_dev.slot, "motor step", &ref_zero, &user_to_motor, NULL)) {
                return;
            }
            float target = wrap_deg_0_360(here + delta * user_to_motor);
            unsigned long mode = (argc >= 5) ? strtoul(argv[4], NULL, 0) : 0u;
            if (mode >= DBG_CLI_DEV_MODE_COUNT) {
                cli_reply(">ERR dev motor step: mode out of range\r\n");
                return;
            }
            if (!dev_remote_set_command(s_dev.slot, target, (uint8_t)mode)) {
                dev_print_remote_error("dev motor step");
                return;
            }
            KnobBridge_OnMotorTarget(s_dev.slot, target);
            DBG_UART_Printf(">OK dev motor slot%u ID%u step %.2f -> %.2f raw %.2f mode %lu\r\n",
                            (unsigned)s_dev.slot,
                            (unsigned)s_dev_slots[s_dev.slot].id,
                            (double)delta,
                            (double)dev_motor_display_angle(s_dev.slot, target),
                            (double)target,
                            mode);
        }
        return;
    }

    if (strcmp(argv[2], "mode") == 0) {
        if (argc < 4) {
            cli_reply(">ERR dev motor mode: need mode\r\n");
            return;
        }
        {
            unsigned long mode = strtoul(argv[3], NULL, 0);
            if (mode >= DBG_CLI_DEV_MODE_COUNT ||
                !ProtoMotor_MasterModeSetJoint(s_dev.slot, (uint8_t)mode)) {
                cli_reply(">ERR dev motor mode: invalid mode or link failed\r\n");
                return;
            }
            DBG_UART_Printf(">OK dev motor slot%u ID%u mode %lu\r\n",
                            (unsigned)s_dev.slot,
                            (unsigned)s_dev_slots[s_dev.slot].id,
                            mode);
        }
        return;
    }

#if MOTOR_GO_TRAJ_TRACE
    if (strcmp(argv[2], "trace") == 0) {
        if (argc < 4) {
            cli_reply(">ERR dev motor trace: use on|off|clear|status|dump\r\n");
            return;
        }
        if (s_dev.slot == DBG_CLI_DEV_SLOT_NONE) {
            cli_reply(">ERR dev motor trace: select joint first (>dev sensor select sN)\r\n");
            return;
        }

        to_lower_inplace(argv[3]);
        if (strcmp(argv[3], "on") == 0) {
            if (!ProtoMotor_MasterGoTrajTraceSet(s_dev.slot, 1u, 1u)) {
                dev_print_remote_error("dev motor trace on");
                return;
            }
            cli_reply(">OK dev motor trace on (cleared)\r\n");
            return;
        }
        if (strcmp(argv[3], "off") == 0) {
            if (!ProtoMotor_MasterGoTrajTraceSet(s_dev.slot, 0u, 0u)) {
                dev_print_remote_error("dev motor trace off");
                return;
            }
            cli_reply(">OK dev motor trace off\r\n");
            return;
        }
        if (strcmp(argv[3], "clear") == 0) {
            if (!ProtoMotor_MasterGoTrajTraceSet(s_dev.slot,
                                                   NZ001_GO_TRAJ_TRACE_ENABLE_NOCHANGE,
                                                   1u)) {
                dev_print_remote_error("dev motor trace clear");
                return;
            }
            cli_reply(">OK dev motor trace cleared\r\n");
            return;
        }
        if (strcmp(argv[3], "status") == 0) {
            Nz001MotorGoTrajTraceReportPayload hdr;
            Nz001GoTrajTraceItem items[NZ001_GO_TRAJ_TRACE_MAX_ITEMS_PER_REPORT];

            if (!ProtoMotor_MasterFetchGoTrajTrace(s_dev.slot,
                                                   250u,
                                                   &hdr,
                                                   items,
                                                   0u)) {
                dev_print_remote_error("dev motor trace status");
                return;
            }
            DBG_UART_Printf(">OK dev motor trace slot%u pending=%u dropped=%u\r\n",
                            (unsigned)s_dev.slot,
                            (unsigned)hdr.pending,
                            (unsigned)hdr.dropped);
            return;
        }
        if (strcmp(argv[3], "dump") == 0) {
            Nz001MotorGoTrajTraceReportPayload hdr;
            Nz001GoTrajTraceItem items[NZ001_GO_TRAJ_TRACE_MAX_ITEMS_PER_REPORT];
            unsigned long lines = 0u;
            uint8_t dropped = 0u;

            for (;;) {
                uint8_t i;

                if (!ProtoMotor_MasterFetchGoTrajTrace(s_dev.slot,
                                                       250u,
                                                       &hdr,
                                                       items,
                                                       NZ001_GO_TRAJ_TRACE_MAX_ITEMS_PER_REPORT)) {
                    break;
                }
                dropped = hdr.dropped;
                if (hdr.count == 0u && hdr.pending == 0u) {
                    break;
                }
                for (i = 0u; i < hdr.count; ++i) {
                    dev_motor_trace_print_item(&items[i]);
                    lines++;
                }
                if (hdr.pending == 0u) {
                    break;
                }
            }
            DBG_UART_Printf(">OK dev motor trace dump slot%u lines=%lu dropped=%u\r\n",
                            (unsigned)s_dev.slot,
                            lines,
                            (unsigned)dropped);
            return;
        }
        cli_reply(">ERR dev motor trace: use on|off|clear|status|dump\r\n");
        return;
    }
#endif /* MOTOR_GO_TRAJ_TRACE */

#if MOTOR_GO_TRAJ_TRACE
    cli_reply(">ERR dev motor: use status|log|target|step|mode|trace\r\n");
#else
    cli_reply(">ERR dev motor: use status|log|target|step|mode\r\n");
#endif
}

#endif /* !NZ001_HAS_MOTOR */

#if DBG_CLI_DEV_GZERO || DBG_CLI_DEV_EXTRA

static void dev_print_joint_calib_line_gzero(const char *tag, uint8_t joint, const ImuJointCalib_t *c)
{
    if (c == NULL) {
        return;
    }
    DBG_UART_Printf("%s joint%u parent=%u child=%u zero=%u off=%.2f axis=%u sign=%d scale=%.3f rawgain=%.3f parent_ax=%s child_ax=%s\r\n",
                    tag,
                    (unsigned)joint,
                    (unsigned)c->parent_ch,
                    (unsigned)c->child_ch,
                    (unsigned)c->zero_valid,
                    (double)c->zero_offset_deg,
                    (unsigned)c->axis_valid,
                    (int)c->sign,
                    (double)c->scale,
                    (double)c->raw_per_motor_gain,
                    ImuBus_SensorAxisIdName(c->parent_axis_id),
                    ImuBus_SensorAxisIdName(c->child_axis_id));
}

#if DBG_CLI_DEV_GZERO

static const char *dev_gzero_primary_reason(uint32_t mask)
{
    if (mask & IMU_ZERO_DIAG_AXIS_NOT_SET) return "axis_not_set";
    if (mask & IMU_ZERO_DIAG_AXIS_ID_INVALID) return "axis_id_invalid";
    if (mask & (IMU_ZERO_DIAG_PARENT_ACC_MISS | IMU_ZERO_DIAG_CHILD_ACC_MISS)) return "acc_missing";
    if (mask & (IMU_ZERO_DIAG_PARENT_ACC_STALE | IMU_ZERO_DIAG_CHILD_ACC_STALE)) return "acc_stale";
    if (mask & (IMU_ZERO_DIAG_PARENT_GYRO_MISS | IMU_ZERO_DIAG_CHILD_GYRO_MISS)) return "gyro_missing";
    if (mask & (IMU_ZERO_DIAG_PARENT_GYRO_STALE | IMU_ZERO_DIAG_CHILD_GYRO_STALE)) return "gyro_stale";
    if (mask & (IMU_ZERO_DIAG_PARENT_ACC_NORM | IMU_ZERO_DIAG_CHILD_ACC_NORM)) return "acc_not_1g";
    if (mask & (IMU_ZERO_DIAG_PARENT_GYRO_MOVE | IMU_ZERO_DIAG_CHILD_GYRO_MOVE)) return "gyro_not_still";
    if (mask & (IMU_ZERO_DIAG_PARENT_PERP_SMALL | IMU_ZERO_DIAG_CHILD_PERP_SMALL)) return "gravity_singular";
    if (mask & IMU_ZERO_DIAG_BASIS_FAIL) return "basis_fail";
    if (mask & IMU_ZERO_DIAG_BAD_JOINT) return "bad_joint";
    return "unknown";
}

static uint8_t dev_capture_gzero_with_wait(uint8_t slot,
                                           uint32_t wait_ms,
                                           ImuJointCalib_t *calib_out,
                                           ImuJointZeroDiag_t *diag_out)
{
    const uint32_t t0 = HAL_GetTick();
    ImuJointZeroDiag_t last_diag;
    memset(&last_diag, 0, sizeof(last_diag));

    for (;;) {
        if (ImuBus_CaptureJointZero(slot, calib_out)) {
            if (diag_out != NULL) {
                memset(diag_out, 0, sizeof(*diag_out));
            }
            return 1u;
        }

        {
            uint32_t now_ms = HAL_GetTick();
            (void)ImuBus_DiagnoseJointZero(slot, now_ms, &last_diag);

            if ((last_diag.fail_mask &
                 (IMU_ZERO_DIAG_AXIS_NOT_SET |
                  IMU_ZERO_DIAG_AXIS_ID_INVALID |
                  IMU_ZERO_DIAG_BAD_JOINT)) != 0u) {
                break;
            }
            if ((uint32_t)(now_ms - t0) >= wait_ms) {
                break;
            }

            ImuBus_Service(now_ms);
#if !NZ001_HAS_MOTOR
            ProtoMotor_MasterPollService(now_ms);
#endif
            HAL_Delay((uint32_t)DBG_CLI_DEV_GZERO_RETRY_MS);
        }
    }

    if (diag_out != NULL) {
        *diag_out = last_diag;
    }
    return 0u;
}

static void dev_print_gzero_diag(uint8_t joint, const ImuJointZeroDiag_t *d)
{
    char reason[256];
    int n = 0;

    if (d == NULL) {
        return;
    }

    if (d->fail_mask & IMU_ZERO_DIAG_AXIS_NOT_SET)      n += snprintf(reason + n, sizeof(reason) - (size_t)n, "%saxis_not_set", (n > 0) ? "|" : "");
    if (d->fail_mask & IMU_ZERO_DIAG_AXIS_ID_INVALID)   n += snprintf(reason + n, sizeof(reason) - (size_t)n, "%saxis_id_invalid", (n > 0) ? "|" : "");
    if (d->fail_mask & IMU_ZERO_DIAG_PARENT_ACC_MISS)   n += snprintf(reason + n, sizeof(reason) - (size_t)n, "%sp_acc_missing", (n > 0) ? "|" : "");
    if (d->fail_mask & IMU_ZERO_DIAG_CHILD_ACC_MISS)    n += snprintf(reason + n, sizeof(reason) - (size_t)n, "%sc_acc_missing", (n > 0) ? "|" : "");
    if (d->fail_mask & IMU_ZERO_DIAG_PARENT_ACC_STALE)  n += snprintf(reason + n, sizeof(reason) - (size_t)n, "%sp_acc_stale", (n > 0) ? "|" : "");
    if (d->fail_mask & IMU_ZERO_DIAG_CHILD_ACC_STALE)   n += snprintf(reason + n, sizeof(reason) - (size_t)n, "%sc_acc_stale", (n > 0) ? "|" : "");
    if (d->fail_mask & IMU_ZERO_DIAG_PARENT_ACC_NORM)   n += snprintf(reason + n, sizeof(reason) - (size_t)n, "%sp_acc_not_1g", (n > 0) ? "|" : "");
    if (d->fail_mask & IMU_ZERO_DIAG_CHILD_ACC_NORM)    n += snprintf(reason + n, sizeof(reason) - (size_t)n, "%sc_acc_not_1g", (n > 0) ? "|" : "");
    if (d->fail_mask & IMU_ZERO_DIAG_PARENT_GYRO_MISS)  n += snprintf(reason + n, sizeof(reason) - (size_t)n, "%sp_gyro_missing", (n > 0) ? "|" : "");
    if (d->fail_mask & IMU_ZERO_DIAG_CHILD_GYRO_MISS)   n += snprintf(reason + n, sizeof(reason) - (size_t)n, "%sc_gyro_missing", (n > 0) ? "|" : "");
    if (d->fail_mask & IMU_ZERO_DIAG_PARENT_GYRO_STALE) n += snprintf(reason + n, sizeof(reason) - (size_t)n, "%sp_gyro_stale", (n > 0) ? "|" : "");
    if (d->fail_mask & IMU_ZERO_DIAG_CHILD_GYRO_STALE)  n += snprintf(reason + n, sizeof(reason) - (size_t)n, "%sc_gyro_stale", (n > 0) ? "|" : "");
    if (d->fail_mask & IMU_ZERO_DIAG_PARENT_GYRO_MOVE)  n += snprintf(reason + n, sizeof(reason) - (size_t)n, "%sp_gyro_not_still", (n > 0) ? "|" : "");
    if (d->fail_mask & IMU_ZERO_DIAG_CHILD_GYRO_MOVE)   n += snprintf(reason + n, sizeof(reason) - (size_t)n, "%sc_gyro_not_still", (n > 0) ? "|" : "");
    if (d->fail_mask & IMU_ZERO_DIAG_PARENT_PERP_SMALL) n += snprintf(reason + n, sizeof(reason) - (size_t)n, "%sp_perp_small", (n > 0) ? "|" : "");
    if (d->fail_mask & IMU_ZERO_DIAG_CHILD_PERP_SMALL)  n += snprintf(reason + n, sizeof(reason) - (size_t)n, "%sc_perp_small", (n > 0) ? "|" : "");
    if (d->fail_mask & IMU_ZERO_DIAG_BASIS_FAIL)        n += snprintf(reason + n, sizeof(reason) - (size_t)n, "%sbasis_fail", (n > 0) ? "|" : "");
    if (n <= 0 || (size_t)n >= sizeof(reason)) {
        (void)snprintf(reason, sizeof(reason), "unknown");
    }

    DBG_UART_Printf("[DEV][GZERO][ERR] s%u mask=0x%08lX reason=%s pch=%u cch=%u stale=%lu raw=%.2f\r\n",
                    (unsigned)joint,
                    (unsigned long)d->fail_mask,
                    reason,
                    (unsigned)d->parent_ch,
                    (unsigned)d->child_ch,
                    (unsigned long)d->stale_ms,
                    (double)d->raw_deg);
    DBG_UART_Printf("[DEV][GZERO][ERR] p_acc_age=%lu c_acc_age=%lu p_gyro_age=%lu c_gyro_age=%lu p|a|=%.3f c|a|=%.3f p|w|=%.3f c|w|=%.3f p_perp=%.3f c_perp=%.3f\r\n",
                    (unsigned long)d->parent_acc_age_ms,
                    (unsigned long)d->child_acc_age_ms,
                    (unsigned long)d->parent_gyro_age_ms,
                    (unsigned long)d->child_gyro_age_ms,
                    (double)d->parent_acc_norm_g,
                    (double)d->child_acc_norm_g,
                    (double)d->parent_gyro_norm_dps,
                    (double)d->child_gyro_norm_dps,
                    (double)d->parent_perp_norm,
                    (double)d->child_perp_norm);
}

#endif /* DBG_CLI_DEV_GZERO */

static void cmd_dev_sensor_zero(int argc, char *argv[])
{
    if (argc < 4) {
#if DBG_CLI_DEV_EXTRA
        ImuJointCalib_t c;
        if (ImuBus_GetJointCalib(s_dev.slot, &c)) {
            dev_print_joint_calib_line_gzero("[DEV][GZERO]", s_dev.slot, &c);
        }
        cli_reply(">OK sensor gzero: use show|set|defaults|flash save\r\n");
#else
        cli_reply(">OK sensor gzero: use set\r\n");
#endif
        return;
    }

    to_lower_inplace(argv[3]);

#if DBG_CLI_DEV_GZERO
    if (strcmp(argv[3], "set") == 0) {
        ImuJointCalib_t c;
        ImuJointZeroDiag_t diag;
        if (!dev_capture_gzero_with_wait(s_dev.slot,
                                         (uint32_t)DBG_CLI_DEV_GZERO_WAIT_MS,
                                         &c,
                                         &diag)) {
            dev_print_gzero_diag(s_dev.slot, &diag);
            DBG_UART_Printf(">ERR sensor gzero set: timeout(%s)\r\n",
                            dev_gzero_primary_reason(diag.fail_mask));
            return;
        }
        dev_print_joint_calib_line_gzero(">OK sensor gzero RAM set", s_dev.slot, &c);
        dev_reset_sensor_baseline();
        return;
    }
#endif

#if DBG_CLI_DEV_EXTRA
    if (strcmp(argv[3], "show") == 0) {
        uint8_t print_all = 0u;
        uint8_t joint = s_dev.slot;
        if (argc >= 5) {
            to_lower_inplace(argv[4]);
            if (strcmp(argv[4], "all") == 0) {
                print_all = 1u;
            } else {
                unsigned long v = strtoul(argv[4], NULL, 0);
                if (v >= (unsigned long)IMU_JOINT_COUNT) {
                    cli_reply(">ERR sensor gzero show: invalid joint\r\n");
                    return;
                }
                joint = (uint8_t)v;
            }
        }

        if (print_all != 0u) {
            for (uint8_t i = 0u; i < (uint8_t)IMU_JOINT_COUNT; i++) {
                ImuJointCalib_t c;
                if (ImuBus_GetJointCalib(i, &c)) {
                    dev_print_joint_calib_line_gzero("[DEV][GZERO]", i, &c);
                }
            }
            cli_reply(">OK sensor gzero show all\r\n");
        } else {
            ImuJointCalib_t c;
            if (!ImuBus_GetJointCalib(joint, &c)) {
                cli_reply(">ERR sensor gzero show: read failed\r\n");
                return;
            }
            dev_print_joint_calib_line_gzero("[DEV][GZERO]", joint, &c);
            cli_reply(">OK sensor gzero show\r\n");
        }
        return;
    }

    if (strcmp(argv[3], "defaults") == 0) {
        ImuBus_ResetJointCalibsDefault();
        s_dev.motor_zero_valid[s_dev.slot] = 0u;
        KnobBridge_DisarmSlot(s_dev.slot);
        dev_reset_sensor_baseline();
        cli_reply(">OK sensor gzero defaults loaded to RAM; use zero/axis/calib flash save to persist\r\n");
        return;
    }

    if (strcmp(argv[3], "flash") == 0) {
        if (argc < 5) {
            cli_reply(">ERR sensor gzero flash: use save\r\n");
            return;
        }
        to_lower_inplace(argv[4]);
        if (strcmp(argv[4], "save") != 0) {
            cli_reply(">ERR sensor gzero flash: use save\r\n");
            return;
        }
        if (dev_save_joint_config_masked(APP_CFG_SAVE_ZERO) != 0u) {
            cli_reply(">OK sensor gzero flash saved (zero fields only)\r\n");
        } else {
            cli_reply(">ERR sensor gzero flash save failed\r\n");
        }
        return;
    }

    cli_reply(">ERR sensor gzero: use show|set|defaults|flash save\r\n");
#endif /* DBG_CLI_DEV_EXTRA */

#if DBG_CLI_DEV_GZERO && !DBG_CLI_DEV_EXTRA
    cli_reply(">ERR sensor gzero: use set\r\n");
#endif
}

#endif /* DBG_CLI_DEV_GZERO || DBG_CLI_DEV_EXTRA */

#if IMU_AXIS_CAL_ENABLE

static void dev_print_axis_cal_debug(void)
{
    DBG_UART_Printf("[CALDBG] final fit: 50-70deg sliding windows + local-axis weighted fusion\r\n");
}

static void dev_print_axis_cal_sample_debug(uint8_t sample_idx)
{
    ImuQuat_t parent;
    ImuQuat_t child;
    ImuQuat_t rel_pc;
    ImuQuat_t delta_pc_left;
    ImuQuat_t delta_pc_right;
    ImuQuat_t rel_cp;
    ImuQuat_t delta_cp_left;
    ImuQuat_t delta_cp_right;
    uint32_t sample_ms = 0u;
    uint32_t parent_ts = 0u;
    uint32_t child_ts = 0u;
    if (ImuBus_AxisCalGetSampleDebug(sample_idx,
                                     &parent,
                                     &child,
                                     &rel_pc,
                                     &delta_pc_left,
                                     &delta_pc_right,
                                     &rel_cp,
                                     &delta_cp_left,
                                     &delta_cp_right) == 0u) {
        return;
    }
    (void)ImuBus_AxisCalGetSampleTiming(sample_idx, &sample_ms, &parent_ts, &child_ts);

    uint32_t parent_age = (parent_ts == 0u || sample_ms < parent_ts) ? 0u : (sample_ms - parent_ts);
    uint32_t child_age = (child_ts == 0u || sample_ms < child_ts) ? 0u : (sample_ms - child_ts);
    uint32_t skew = (parent_ts >= child_ts) ? (parent_ts - child_ts) : (child_ts - parent_ts);

    DBG_UART_Printf("[CALDBG][S%u] parent_q=%.5f,%.5f,%.5f,%.5f\r\n",
                    (unsigned)sample_idx,
                    (double)parent.q[0], (double)parent.q[1], (double)parent.q[2], (double)parent.q[3]);
    DBG_UART_Printf("[CALDBG][S%u] child_q =%.5f,%.5f,%.5f,%.5f\r\n",
                    (unsigned)sample_idx,
                    (double)child.q[0], (double)child.q[1], (double)child.q[2], (double)child.q[3]);
    DBG_UART_Printf("[CALDBG][S%u] sync sample=%lums parent_ts=%lums child_ts=%lums p_age=%lums c_age=%lums skew=%lums\r\n",
                    (unsigned)sample_idx,
                    (unsigned long)sample_ms,
                    (unsigned long)parent_ts,
                    (unsigned long)child_ts,
                    (unsigned long)parent_age,
                    (unsigned long)child_age,
                    (unsigned long)skew);
    DBG_UART_Printf("[CALDBG][S%u] rel_pc  =%.5f,%.5f,%.5f,%.5f   (conj(parent)*child)\r\n",
                    (unsigned)sample_idx,
                    (double)rel_pc.q[0], (double)rel_pc.q[1], (double)rel_pc.q[2], (double)rel_pc.q[3]);
    DBG_UART_Printf("[CALDBG][S%u] dpc_l   =%.5f,%.5f,%.5f,%.5f   (conj(qzero)*rel_pc)\r\n",
                    (unsigned)sample_idx,
                    (double)delta_pc_left.q[0], (double)delta_pc_left.q[1], (double)delta_pc_left.q[2], (double)delta_pc_left.q[3]);
    DBG_UART_Printf("[CALDBG][S%u] dpc_r   =%.5f,%.5f,%.5f,%.5f   (rel_pc*conj(qzero))\r\n",
                    (unsigned)sample_idx,
                    (double)delta_pc_right.q[0], (double)delta_pc_right.q[1], (double)delta_pc_right.q[2], (double)delta_pc_right.q[3]);
    DBG_UART_Printf("[CALDBG][S%u] rel_cp  =%.5f,%.5f,%.5f,%.5f   (child*conj(parent))\r\n",
                    (unsigned)sample_idx,
                    (double)rel_cp.q[0], (double)rel_cp.q[1], (double)rel_cp.q[2], (double)rel_cp.q[3]);
    DBG_UART_Printf("[CALDBG][S%u] dccp_l  =%.5f,%.5f,%.5f,%.5f   (conj(qzero)*rel_cp)\r\n",
                    (unsigned)sample_idx,
                    (double)delta_cp_left.q[0], (double)delta_cp_left.q[1], (double)delta_cp_left.q[2], (double)delta_cp_left.q[3]);
    DBG_UART_Printf("[CALDBG][S%u] dccp_r  =%.5f,%.5f,%.5f,%.5f   (rel_cp*conj(qzero))\r\n",
                    (unsigned)sample_idx,
                    (double)delta_cp_right.q[0], (double)delta_cp_right.q[1], (double)delta_cp_right.q[2], (double)delta_cp_right.q[3]);
}

static void cmd_dev_sensor_cal(int argc, char *argv[])
{
    if (argc < 4) {
#if DBG_CLI_DEV_SENSOR_STREAM
        cli_reply(">ERR dev sensor cal: use start|plan|run|add|finish|abort|status|quat\r\n");
#else
        cli_reply(">ERR dev sensor cal: use start|plan|run|add|finish|abort|status\r\n");
#endif
        return;
    }

    to_lower_inplace(argv[3]);

    if (strcmp(argv[3], "status") == 0) {
        if (ImuBus_AxisCalIsActive() == 0u) {
            cli_reply(">OK dev sensor cal inactive\r\n");
            return;
        }
#if DBG_CLI_DEV_SENSOR_STREAM
        DBG_UART_Printf(">OK dev sensor cal joint%u samples=%u/%u quat_log=%u auto=%u planned=%u step=%.2f count=%u dir=%s\r\n",
                        (unsigned)ImuBus_AxisCalGetJoint(),
                        (unsigned)ImuBus_AxisCalGetCount(),
                        (unsigned)ImuBus_AxisCalGetMaxSamples(),
                        (unsigned)s_dev.sensor_cal_quat_log,
                        (unsigned)(s_dev.cal_auto_phase != DEV_CAL_AUTO_OFF),
                        (unsigned)s_dev.cal_auto_planned,
                        (double)s_dev.cal_auto_step_deg,
                        (unsigned)s_dev.cal_auto_count,
                        (s_dev.cal_auto_planned != 0u) ? dev_cal_auto_dir_name(s_dev.cal_auto_dir) : "-");
#else
        DBG_UART_Printf(">OK dev sensor cal joint%u samples=%u/%u auto=%u planned=%u step=%.2f count=%u dir=%s\r\n",
                        (unsigned)ImuBus_AxisCalGetJoint(),
                        (unsigned)ImuBus_AxisCalGetCount(),
                        (unsigned)ImuBus_AxisCalGetMaxSamples(),
                        (unsigned)(s_dev.cal_auto_phase != DEV_CAL_AUTO_OFF),
                        (unsigned)s_dev.cal_auto_planned,
                        (double)s_dev.cal_auto_step_deg,
                        (unsigned)s_dev.cal_auto_count,
                        (s_dev.cal_auto_planned != 0u) ? dev_cal_auto_dir_name(s_dev.cal_auto_dir) : "-");
#endif
        return;
    }

#if DBG_CLI_DEV_SENSOR_STREAM
    if (strcmp(argv[3], "quat") == 0) {
        if (argc < 5) {
            DBG_UART_Printf(">OK cal quat=%u\r\n", (unsigned)s_dev.sensor_cal_quat_log);
            return;
        }
        to_lower_inplace(argv[4]);
        int v = parse_onoff(argv[4]);
        if (v < 0) {
            cli_reply(">ERR cal quat: 0|1\r\n");
            return;
        }
        if (v != 0 && s_dev.sensor_on == 0u) {
            cli_reply(">ERR cal quat: need sensor on\r\n");
            return;
        }
        s_dev.sensor_cal_quat_log = (v != 0) ? 1u : 0u;
        DBG_UART_Printf(">OK cal quat=%u\r\n", (unsigned)s_dev.sensor_cal_quat_log);
        return;
    }
#endif

    if (strcmp(argv[3], "abort") == 0) {
        dev_cal_auto_abort("user_abort");
        dev_cal_auto_reset();
        ImuBus_AxisCalAbort();
        s_dev.sensor_cal_quat_log = 0u;
        dev_cal_motor_unload_end();
        cli_reply(">OK dev sensor cal aborted\r\n");
        return;
    }

    if (strcmp(argv[3], "start") == 0) {
        ImuJointCalib_t c;
        uint32_t now = HAL_GetTick();

        if (!ImuBus_GetJointCalib(s_dev.slot, &c)) {
            cli_reply(">ERR dev sensor cal start: no joint calib\r\n");
            return;
        }
        if (!dev_sensor_is_fresh(s_dev.slot, now)) {
            cli_reply(">ERR dev sensor cal start: sensor data stale\r\n");
            return;
        }
        {
            float motor_raw = 0.0f;
            if (dev_get_motor_angle(s_dev.slot, &motor_raw) == 0u) {
                cli_reply(">ERR dev sensor cal start: need motor feedback\r\n");
                return;
            }
        }
        unsigned long max_ul = IMU_AXIS_CAL_MAX_SAMPLES;
        if (argc >= 5) {
            max_ul = strtoul(argv[4], NULL, 0);
            if (max_ul == 0u || max_ul > (unsigned long)IMU_AXIS_CAL_MAX_SAMPLES) {
                DBG_UART_Printf(">ERR dev sensor cal start: max 1..%u\r\n",
                                (unsigned)IMU_AXIS_CAL_MAX_SAMPLES);
                return;
            }
        }
        if (ImuBus_AxisCalBegin(s_dev.slot, (uint8_t)max_ul) == 0u) {
            cli_reply(">ERR dev sensor cal start: failed\r\n");
            return;
        }
        if (dev_cal_motor_unload_begin() == 0u) {
            ImuBus_AxisCalAbort();
            cli_reply(">ERR dev sensor cal start: motor unload failed\r\n");
            return;
        }
        dev_cal_auto_reset();
        DBG_UART_Printf(">OK dev sensor cal start joint%u max=%lu unload=1 (then: cal plan STEP COUNT DIR, reposition, cal run)\r\n",
                        (unsigned)s_dev.slot,
                        max_ul);
        return;
    }

    if (strcmp(argv[3], "plan") == 0) {
        float motor_raw = 0.0f;
        float span_deg = 0.0f;
        float end_raw = 0.0f;

        if (ImuBus_AxisCalIsActive() == 0u || s_dev.cal_motor_unloaded == 0u) {
            cli_reply(">ERR dev sensor cal plan: run cal start first\r\n");
            return;
        }
        if (s_dev.cal_auto_phase != DEV_CAL_AUTO_OFF) {
            cli_reply(">ERR dev sensor cal plan: auto sampling active\r\n");
            return;
        }
        if (argc < 7) {
            cli_reply(">ERR dev sensor cal plan: need STEP_DEG COUNT DIR (+|-)\r\n");
            return;
        }
        {
            float step_deg = (float)strtod(argv[4], NULL);
            unsigned long count_ul = strtoul(argv[5], NULL, 0);
            int8_t dir = 0;

            if (step_deg <= 0.0f) {
                cli_reply(">ERR dev sensor cal plan: STEP_DEG must be > 0\r\n");
                return;
            }
            if (count_ul < (unsigned long)IMU_AXIS_CAL_MIN_SAMPLES ||
                count_ul > (unsigned long)ImuBus_AxisCalGetMaxSamples()) {
                DBG_UART_Printf(">ERR dev sensor cal plan: COUNT must be %u..%u\r\n",
                                (unsigned)IMU_AXIS_CAL_MIN_SAMPLES,
                                (unsigned)ImuBus_AxisCalGetMaxSamples());
                return;
            }
            if (!dev_cal_auto_parse_dir(argv[6], &dir)) {
                cli_reply(">ERR dev sensor cal plan: DIR use +|- (motor_raw++ / motor_raw--)\r\n");
                return;
            }
            if (!dev_get_motor_angle(s_dev.slot, &motor_raw)) {
                cli_reply(">ERR dev sensor cal plan: need motor feedback\r\n");
                return;
            }

            s_dev.cal_auto_planned = 1u;
            s_dev.cal_auto_step_deg = step_deg;
            s_dev.cal_auto_count = (uint8_t)count_ul;
            s_dev.cal_auto_dir = dir;
            span_deg = step_deg * (float)(count_ul - 1u);
            end_raw = wrap_deg_0_360(motor_raw + (float)dir * span_deg);

            DBG_UART_Printf(">OK dev sensor cal plan joint%u step=%.2f count=%lu dir=%s (%s)\r\n",
                            (unsigned)s_dev.slot,
                            (double)step_deg,
                            count_ul,
                            (dir > 0) ? "+" : "-",
                            dev_cal_auto_dir_name(dir));
            DBG_UART_Printf("[CAL_AUTO] motor_raw now=%.2f span=%.2f end~%.2f reserve %s %.2fdeg / opposite %.2fdeg\r\n",
                            (double)motor_raw,
                            (double)span_deg,
                            (double)end_raw,
                            dev_cal_auto_dir_name(dir),
                            (double)span_deg,
                            (double)span_deg);
            DBG_UART_Printf("[CAL_AUTO] fixed mode GO=%u LK=%u; reposition joint then >dev sensor cal run\r\n",
                            (unsigned)DBG_CLI_DEV_CAL_AUTO_MODE_GO,
                            (unsigned)DBG_CLI_DEV_CAL_AUTO_MODE_LK);
        }
        return;
    }

    if (strcmp(argv[3], "run") == 0) {
        float motor_raw = 0.0f;
        const uint32_t now = HAL_GetTick();

        if (ImuBus_AxisCalIsActive() == 0u || s_dev.cal_motor_unloaded == 0u) {
            cli_reply(">ERR dev sensor cal run: run cal start first\r\n");
            return;
        }
        if (s_dev.cal_auto_planned == 0u) {
            cli_reply(">ERR dev sensor cal run: run cal plan first\r\n");
            return;
        }
        if (s_dev.cal_auto_phase != DEV_CAL_AUTO_OFF) {
            cli_reply(">ERR dev sensor cal run: already running\r\n");
            return;
        }
        if (s_dev.sensor_on == 0u) {
            cli_reply(">ERR dev sensor cal run: need >dev sensor on\r\n");
            return;
        }
        if (!dev_sensor_is_fresh(s_dev.slot, now)) {
            cli_reply(">ERR dev sensor cal run: sensor data stale\r\n");
            return;
        }
        if (!dev_get_motor_angle(s_dev.slot, &motor_raw)) {
            cli_reply(">ERR dev sensor cal run: need motor feedback\r\n");
            return;
        }

        s_dev.cal_auto_start_raw = motor_raw;
        s_dev.cal_auto_sample_idx = 0u;
        s_dev.cal_auto_run_start_ms = now;
        dev_cal_auto_begin_sensor_settle(now);
        {
            const float span_deg = s_dev.cal_auto_step_deg *
                                   (float)(s_dev.cal_auto_count - 1u);
            const float end_raw = wrap_deg_0_360(motor_raw +
                (float)s_dev.cal_auto_dir * span_deg);
            DBG_UART_Printf("[CAL_AUTO] run start_raw=%.2f span=%.2f end~%.2f reserve %s %.2fdeg\r\n",
                            (double)motor_raw,
                            (double)span_deg,
                            (double)end_raw,
                            dev_cal_auto_dir_name(s_dev.cal_auto_dir),
                            (double)span_deg);
        }
        DBG_UART_Printf(">OK dev sensor cal run joint%u samples=%u step=%.2f dir=%s\r\n",
                        (unsigned)s_dev.slot,
                        (unsigned)s_dev.cal_auto_count,
                        (double)s_dev.cal_auto_step_deg,
                        dev_cal_auto_dir_name(s_dev.cal_auto_dir));
        return;
    }

    if (strcmp(argv[3], "add") == 0) {
        if (ImuBus_AxisCalIsActive() == 0u) {
            cli_reply(">ERR dev sensor cal add: run cal start first\r\n");
            return;
        }
        if (ImuBus_AxisCalGetJoint() != s_dev.slot) {
            cli_reply(">ERR dev sensor cal add: session is for another joint/slot\r\n");
            return;
        }
        if (s_dev.cal_auto_phase != DEV_CAL_AUTO_OFF) {
            cli_reply(">ERR dev sensor cal add: auto sampling active\r\n");
            return;
        }

        {
            float motor_raw = 0.0f;
            uint32_t p_age_ms = 0u;
            uint32_t c_age_ms = 0u;
            uint32_t skew_ms = 0u;
            const uint32_t now = HAL_GetTick();

            if (!dev_cal_capture_sample(s_dev.slot,
                                        now,
                                        &motor_raw,
                                        &p_age_ms,
                                        &c_age_ms,
                                        &skew_ms)) {
                (void)dev_get_imu_pair_ages(s_dev.slot, now, &p_age_ms, &c_age_ms, &skew_ms, NULL, NULL);
                DBG_UART_Printf(">ERR dev sensor cal add: capture failed p_age=%lu c_age=%lu skew=%lu\r\n",
                                (unsigned long)p_age_ms,
                                (unsigned long)c_age_ms,
                                (unsigned long)skew_ms);
                return;
            }
            DBG_UART_Printf(">OK dev sensor cal add joint%u count=%u motor_raw=%.2f p_age=%lu c_age=%lu skew=%lu\r\n",
                            (unsigned)s_dev.slot,
                            (unsigned)ImuBus_AxisCalGetCount(),
                            (double)motor_raw,
                            (unsigned long)p_age_ms,
                            (unsigned long)c_age_ms,
                            (unsigned long)skew_ms);
            {
                uint8_t count = ImuBus_AxisCalGetCount();
                if (count > 0u) {
                    dev_print_axis_cal_sample_debug((uint8_t)(count - 1u));
                }
            }
        }
        return;
    }

    if (strcmp(argv[3], "finish") == 0) {
        float spread_max_deg = 0.0f;
        if (s_dev.cal_auto_phase != DEV_CAL_AUTO_OFF) {
            cli_reply(">ERR dev sensor cal finish: auto sampling active\r\n");
            return;
        }
        if (ImuBus_AxisCalIsActive() == 0u) {
            cli_reply(">ERR dev sensor cal finish: run cal start and add samples first\r\n");
            return;
        }
        if (ImuBus_AxisCalGetJoint() != s_dev.slot) {
            cli_reply(">ERR dev sensor cal finish: session is for another joint/slot\r\n");
            return;
        }
        ImuBus_AxisCalPrintVariantReport();
        uint8_t finish_ok = ImuBus_AxisCalFinish(s_dev.slot, &spread_max_deg);
        dev_cal_motor_unload_end();
        if (finish_ok == 0u) {
            cli_reply(">ERR dev sensor cal finish: no valid windows in 50-70deg or fit failed\r\n");
            dev_print_axis_cal_debug();
            return;
        }
        DBG_UART_Printf(">OK dev sensor cal finish joint%u axis updated (window fusion) spread_max=%.2fdeg\r\n",
                        (unsigned)s_dev.slot,
                        (double)spread_max_deg);
        dev_print_axis_cal_debug();
        return;
    }

    cli_reply(">ERR dev sensor cal: use start|plan|run|add|finish|abort|status|quat\r\n");
}

#else /* !IMU_AXIS_CAL_ENABLE */

static void cmd_dev_sensor_cal(int argc, char *argv[])
{
    (void)argc;
    (void)argv;
    cli_reply(">ERR dev sensor cal: disabled (IMU_AXIS_CAL_ENABLE=0)\r\n");
}

#endif /* IMU_AXIS_CAL_ENABLE */

static void dev_print_sensor_axis_status(uint8_t slot)
{
    ImuJointCalib_t jc;

    if (!ImuBus_GetJointCalib(slot, &jc)) {
        cli_reply(">ERR dev sensor axis: no joint calib\r\n");
        return;
    }
    DBG_UART_Printf(">OK dev sensor axis joint%u parent_ax=%s child_ax=%s axis_valid=%u\r\n",
                    (unsigned)slot,
                    ImuBus_SensorAxisIdName(jc.parent_axis_id),
                    ImuBus_SensorAxisIdName(jc.child_axis_id),
                    (unsigned)jc.axis_valid);
}

static void cmd_dev_sensor(int argc, char *argv[])
{
    if (s_dev.enabled == 0u) {
        cli_reply(">ERR dev sensor: enable developer mode first (>dev on)\r\n");
        return;
    }
    if (argc >= 3) {
        to_lower_inplace(argv[2]);
        if (strcmp(argv[2], "select") == 0) {
            if (argc < 4) {
                cli_reply(">ERR dev sensor select: need sN|slotN|idN|0..5\r\n");
                return;
            }
            uint8_t slot = DBG_CLI_DEV_SLOT_NONE;
            if (!dev_parse_slot_token(argv[3], &slot)) {
                cli_reply(">ERR dev sensor select: bad joint token\r\n");
                return;
            }
            s_dev.slot = slot;
            dev_reset_sensor_baseline();
#if !NZ001_HAS_MOTOR
            dev_motor_poll_apply();
#endif
            DBG_UART_Printf(">OK dev sensor select joint%u (motor ID%u)\r\n",
                            (unsigned)slot,
                            (unsigned)s_dev_slots[slot].id);
            return;
        }
    }
    if (s_dev.slot == DBG_CLI_DEV_SLOT_NONE) {
        cli_reply(">ERR dev sensor: select joint first (>dev sensor select sN)\r\n");
        return;
    }
    if (argc < 3) {
#if DBG_CLI_DEV_GZERO
  #if DBG_CLI_DEV_EXTRA
        cli_reply(">ERR dev sensor: use select|on|off|status|log|zero|cal|axis|sign|scale|rawgain|home|stop|limit\r\n");
  #else
        cli_reply(">ERR dev sensor: use select|on|off|status|log|zero|cal|home|stop|limit\r\n");
  #endif
#else
  #if DBG_CLI_DEV_EXTRA
        cli_reply(">ERR dev sensor: use select|on|off|status|log|cal|axis|sign|scale|rawgain|home|stop|limit\r\n");
  #else
        cli_reply(">ERR dev sensor: use select|on|off|status|log|cal|home|stop|limit\r\n");
  #endif
#endif
        return;
    }

    to_lower_inplace(argv[2]);

    if (strcmp(argv[2], "cal") == 0) {
        cmd_dev_sensor_cal(argc, argv);
        return;
    }

    if (strcmp(argv[2], "on") == 0) {
        s_dev.sensor_on = 1u;
        s_dev.last_sensor_stale_warn_ms = 0u;
        dev_reset_sensor_baseline();
#if !NZ001_HAS_MOTOR
        dev_motor_poll_apply();
#endif
        ImuJointCalib_t c;
        memset(&c, 0, sizeof(c));
        (void)ImuBus_GetJointCalib(s_dev.slot, &c);
        DBG_UART_Printf(">OK dev sensor joint%u parent%u child%u on parent_ax=%s child_ax=%s axis_valid=%u zero_valid=%u motor_zero=%u\r\n",
                        (unsigned)s_dev.slot,
                        (unsigned)c.parent_ch,
                        (unsigned)c.child_ch,
                        ImuBus_SensorAxisIdName(c.parent_axis_id),
                        ImuBus_SensorAxisIdName(c.child_axis_id),
                        (unsigned)c.axis_valid,
                        (unsigned)c.zero_valid,
                        (unsigned)s_dev.motor_zero_valid[s_dev.slot]);
        return;
    }
    if (strcmp(argv[2], "off") == 0) {
        dev_zero_align_abort("sensor_off");
        s_dev.sensor_on = 0u;
#if !NZ001_HAS_MOTOR
        dev_motor_poll_apply();
#endif
        dev_reset_sensor_baseline();
        cli_reply(">OK dev sensor off\r\n");
        return;
    }
    if (strcmp(argv[2], "status") == 0) {
        dev_print_status();
        return;
    }
#if DBG_CLI_DEV_GZERO || DBG_CLI_DEV_EXTRA
    if (strcmp(argv[2], "zero") == 0) {
        cmd_dev_sensor_zero(argc, argv);
        return;
    }
#endif
    if (strcmp(argv[2], "home") == 0) {
        uint8_t mode = 0u;
        if (!dev_get_active_mode(&mode)) {
            mode = 0u;
        }
        float tol = DBG_CLI_DEV_ZERO_TOL_DEG;
        if (argc >= 4) {
            unsigned long m = strtoul(argv[3], NULL, 0);
            if (m >= DBG_CLI_DEV_MODE_COUNT) {
                cli_reply(">ERR dev sensor home: mode must be 0..3\r\n");
                return;
            }
            mode = (uint8_t)m;
        }
        if (argc >= 5) {
            tol = (float)strtod(argv[4], NULL);
        }
        dev_zero_align_start(mode, tol);
        return;
    }
    if (strcmp(argv[2], "stop") == 0) {
        if (s_dev.zero_align_active != 0u) {
            dev_zero_align_abort("user_stop");
        } else {
            cli_reply(">OK dev sensor home inactive\r\n");
        }
        return;
    }
#if DBG_CLI_DEV_SENSOR_STREAM
    if (strcmp(argv[2], "log") == 0) {
        if (argc < 4) {
            cli_reply(">ERR dev sensor log: 0|1\r\n");
            return;
        }
        int v = parse_onoff(argv[3]);
        if (v < 0) {
            cli_reply(">ERR dev sensor log: 0|1\r\n");
            return;
        }
        s_dev.sensor_log = (v != 0) ? 1u : 0u;
        cli_reply(">OK dev sensor log\r\n");
        return;
    }
#endif
#if DBG_CLI_DEV_EXTRA
    if (strcmp(argv[2], "pair") == 0) {
        if (argc < 5) {
            cli_reply(">ERR dev sensor pair: need parent_ch child_ch\r\n");
            return;
        }
        ImuJointCalib_t jc;
        if (!ImuBus_GetJointCalib(s_dev.slot, &jc)) {
            cli_reply(">ERR dev sensor pair: no joint calib\r\n");
            return;
        }
        unsigned long parent = strtoul(argv[3], NULL, 0);
        unsigned long child = strtoul(argv[4], NULL, 0);
        if (parent >= IMU_USED_CH_NUM || child >= IMU_USED_CH_NUM) {
            cli_reply(">ERR dev sensor pair: channel out of range\r\n");
            return;
        }
        jc.parent_ch = (uint8_t)parent;
        jc.child_ch = (uint8_t)child;
        jc.zero_valid = 0u;
        if (!ImuBus_SetJointCalib(s_dev.slot, &jc)) {
            cli_reply(">ERR dev sensor pair: invalid calib\r\n");
            return;
        }
        dev_reset_sensor_baseline();
        DBG_UART_Printf(">OK dev sensor pair parent%lu child%lu; gravity zero cleared\r\n", parent, child);
        return;
    }
#endif
#if DBG_CLI_DEV_EXTRA
    if (strcmp(argv[2], "axis") == 0) {
        if (argc >= 5) {
            to_lower_inplace(argv[3]);
            if (strcmp(argv[3], "flash") == 0) {
                to_lower_inplace(argv[4]);
                if (strcmp(argv[4], "save") == 0) {
                    if (dev_save_joint_config_masked(APP_CFG_SAVE_AXIS) != 0u) {
                        cli_reply(">OK sensor axis flash saved (axis fields only)\r\n");
                    } else {
                        cli_reply(">ERR sensor axis flash save failed\r\n");
                    }
                    return;
                }
                cli_reply(">ERR dev sensor axis flash: use save\r\n");
                return;
            }
        }
        if (argc < 4) {
            dev_print_sensor_axis_status(s_dev.slot);
            return;
        }
        {
            uint8_t parent_id = (uint8_t)IMU_SENSOR_AXIS_INVALID;
            uint8_t child_id = (uint8_t)IMU_SENSOR_AXIS_INVALID;

            to_lower_inplace(argv[3]);
            if (strcmp(argv[3], "parent") == 0) {
                if (argc < 7 || strcmp(argv[5], "child") != 0) {
                    cli_reply(">ERR dev sensor axis: use parent +z child -y | +z -y | flash save\r\n");
                    return;
                }
                to_lower_inplace(argv[4]);
                to_lower_inplace(argv[6]);
                if (!ImuBus_ParseSensorAxisToken(argv[4], &parent_id) ||
                    !ImuBus_ParseSensorAxisToken(argv[6], &child_id)) {
                    cli_reply(">ERR dev sensor axis: bad token (use +x/-x/+y/-y/+z/-z)\r\n");
                    return;
                }
            } else if (argc >= 5) {
                to_lower_inplace(argv[4]);
                if (!ImuBus_ParseSensorAxisToken(argv[3], &parent_id) ||
                    !ImuBus_ParseSensorAxisToken(argv[4], &child_id)) {
                    cli_reply(">ERR dev sensor axis: bad token (use +x/-x/+y/-y/+z/-z)\r\n");
                    return;
                }
            } else {
                if (!ImuBus_ParseSensorAxisToken(argv[3], &parent_id)) {
                    cli_reply(">ERR dev sensor axis: bad token (use +x/-x/+y/-y/+z/-z)\r\n");
                    return;
                }
                child_id = parent_id;
            }
            if (!ImuBus_SetJointSensorAxes(s_dev.slot, parent_id, child_id)) {
                cli_reply(">ERR dev sensor axis: invalid axis/calib\r\n");
                return;
            }
            dev_reset_sensor_baseline();
            DBG_UART_Printf(">OK dev sensor axis parent_ax=%s child_ax=%s axis_valid=1 zero_valid=0\r\n",
                            ImuBus_SensorAxisIdName(parent_id),
                            ImuBus_SensorAxisIdName(child_id));
        }
        return;
    }
    if (strcmp(argv[2], "calib") == 0) {
        if (argc < 4) {
            cli_reply(">OK dev sensor calib: use flash save (zero+axis)\r\n");
            return;
        }
        to_lower_inplace(argv[3]);
        if (strcmp(argv[3], "flash") == 0) {
            if (argc < 5) {
                cli_reply(">ERR dev sensor calib flash: use save\r\n");
                return;
            }
            to_lower_inplace(argv[4]);
            if (strcmp(argv[4], "save") != 0) {
                cli_reply(">ERR dev sensor calib flash: use save\r\n");
                return;
            }
            if (dev_save_joint_config_masked(APP_CFG_SAVE_ALL) != 0u) {
                cli_reply(">OK sensor calib flash saved (zero+axis)\r\n");
            } else {
                cli_reply(">ERR sensor calib flash save failed\r\n");
            }
            return;
        }
        cli_reply(">ERR dev sensor calib: use flash save\r\n");
        return;
    }
    if (strcmp(argv[2], "sign") == 0) {
        if (argc < 4) {
            cli_reply(">ERR dev sensor sign: need +|-\r\n");
            return;
        }
        ImuJointCalib_t jc;
        if (!ImuBus_GetJointCalib(s_dev.slot, &jc)) {
            cli_reply(">ERR dev sensor sign: no joint calib\r\n");
            return;
        }
        if (argv[3][0] == '+') {
            jc.sign = 1;
        } else if (argv[3][0] == '-') {
            jc.sign = -1;
        } else {
            cli_reply(">ERR dev sensor sign: need +|-\r\n");
            return;
        }
        if (!ImuBus_SetJointCalib(s_dev.slot, &jc)) {
            cli_reply(">ERR dev sensor sign: invalid calib\r\n");
            return;
        }
        dev_reset_sensor_baseline();
        DBG_UART_Printf(">OK dev sensor sign %d\r\n", (int)jc.sign);
        return;
    }
    if (strcmp(argv[2], "scale") == 0) {
        if (argc < 4) {
            cli_reply(">ERR dev sensor scale: need value\r\n");
            return;
        }
        float scale = (float)strtod(argv[3], NULL);
        if (scale < 0.05f || scale > 20.0f) {
            cli_reply(">ERR dev sensor scale: range 0.05..20\r\n");
            return;
        }
        ImuJointCalib_t jc;
        if (!ImuBus_GetJointCalib(s_dev.slot, &jc)) {
            cli_reply(">ERR dev sensor scale: no joint calib\r\n");
            return;
        }
        jc.scale = scale;
        if (!ImuBus_SetJointCalib(s_dev.slot, &jc)) {
            cli_reply(">ERR dev sensor scale: invalid calib\r\n");
            return;
        }
        dev_reset_sensor_baseline();
        DBG_UART_Printf(">OK dev sensor scale %.3f\r\n", (double)jc.scale);
        return;
    }
    if (strcmp(argv[2], "rawgain") == 0 ||
        strcmp(argv[2], "raw_gain") == 0 ||
        strcmp(argv[2], "homegain") == 0 ||
        strcmp(argv[2], "home_gain") == 0) {
        if (argc < 4) {
            cli_reply(">ERR dev sensor rawgain: need value (IMU_raw_deg / motor_raw_deg)\r\n");
            return;
        }
        float raw_gain = (float)strtod(argv[3], NULL);
        if ((raw_gain > -0.05f && raw_gain < 0.05f) ||
            raw_gain < -20.0f ||
            raw_gain > 20.0f) {
            cli_reply(">ERR dev sensor rawgain: range [-20..-0.05] or [0.05..20]\r\n");
            return;
        }
        ImuJointCalib_t jc;
        if (!ImuBus_GetJointCalib(s_dev.slot, &jc)) {
            cli_reply(">ERR dev sensor rawgain: no joint calib\r\n");
            return;
        }
        jc.raw_per_motor_gain = raw_gain;
        if (!ImuBus_SetJointCalib(s_dev.slot, &jc)) {
            cli_reply(">ERR dev sensor rawgain: invalid calib\r\n");
            return;
        }
        dev_reset_sensor_baseline();
        DBG_UART_Printf(">OK dev sensor rawgain %.3f\r\n", (double)jc.raw_per_motor_gain);
        return;
    }
#else
    if (strcmp(argv[2], "axis") == 0 ||
        strcmp(argv[2], "sign") == 0 ||
        strcmp(argv[2], "scale") == 0 ||
        strcmp(argv[2], "rawgain") == 0 ||
        strcmp(argv[2], "raw_gain") == 0 ||
        strcmp(argv[2], "homegain") == 0 ||
        strcmp(argv[2], "home_gain") == 0) {
        cli_reply(">ERR dev sensor: axis|sign|scale|rawgain not compiled\r\n");
        return;
    }
#endif

    if (strcmp(argv[2], "limit") == 0) {
#if NZ001_HAS_MOTOR
        cli_reply(">ERR dev sensor limit: only supported on remote motor mode\r\n");
        return;
#else
        if (argc < 4) {
#if DBG_CLI_DEV_LIMIT_CLI
            cli_reply(">ERR dev sensor limit: use set min|max DEG | set MIN MAX | sample | on | off | status | save\r\n");
#else
            cli_reply(">ERR dev sensor limit: use on | off | save\r\n");
#endif
            return;
        }
        to_lower_inplace(argv[3]);
        if (strcmp(argv[3], "set") == 0) {
#if DBG_CLI_DEV_LIMIT_CLI
            Nz001SoftLimitReportPayload rep;
            float user_to_motor = 1.0f;
            float control_ref_zero = 0.0f;
            float mapped_deg = 0.0f;
            float min_deg = 0.0f;
            float max_deg = 0.0f;
            dev_limit_update_side_t side = DEV_LIMIT_UPDATE_BOTH;

            if (argc < 5) {
                cli_reply(">ERR dev sensor limit set: use min|max DEG or MIN MAX\r\n");
                return;
            }
            to_lower_inplace(argv[4]);
            if (strcmp(argv[4], "min") == 0) {
                if (argc < 6) {
                    cli_reply(">ERR dev sensor limit set min: need deg\r\n");
                    return;
                }
                side = DEV_LIMIT_UPDATE_MIN;
                if (!dev_build_control_reference(s_dev.slot, "sensor limit",
                                                 &control_ref_zero, &user_to_motor, NULL)) {
                    return;
                }
                mapped_deg = (float)strtod(argv[5], NULL) * user_to_motor;
                if (!dev_soft_limit_apply(s_dev.slot, side, mapped_deg, 0.0f,
                                          "dev sensor limit set min", &rep)) {
                    return;
                }
                DBG_UART_Printf(">OK dev sensor limit set min joint%u user=%.2f motor=%.2f enabled=%u range=[%.2f, %.2f]\r\n",
                                (unsigned)s_dev.slot,
                                (double)strtod(argv[5], NULL),
                                (double)rep.min_deg,
                                (unsigned)rep.enabled,
                                (double)rep.min_deg,
                                (double)rep.max_deg);
                return;
            }
            if (strcmp(argv[4], "max") == 0) {
                if (argc < 6) {
                    cli_reply(">ERR dev sensor limit set max: need deg\r\n");
                    return;
                }
                side = DEV_LIMIT_UPDATE_MAX;
                if (!dev_build_control_reference(s_dev.slot, "sensor limit",
                                                 &control_ref_zero, &user_to_motor, NULL)) {
                    return;
                }
                mapped_deg = (float)strtod(argv[5], NULL) * user_to_motor;
                if (!dev_soft_limit_apply(s_dev.slot, side, 0.0f, mapped_deg,
                                          "dev sensor limit set max", &rep)) {
                    return;
                }
                DBG_UART_Printf(">OK dev sensor limit set max joint%u user=%.2f motor=%.2f enabled=%u range=[%.2f, %.2f]\r\n",
                                (unsigned)s_dev.slot,
                                (double)strtod(argv[5], NULL),
                                (double)rep.max_deg,
                                (unsigned)rep.enabled,
                                (double)rep.min_deg,
                                (double)rep.max_deg);
                return;
            }
            if (argc < 6) {
                cli_reply(">ERR dev sensor limit set: need min_deg max_deg\r\n");
                return;
            }
            {
                float min_user_deg = (float)strtod(argv[4], NULL);
                float max_user_deg = (float)strtod(argv[5], NULL);

                if (max_user_deg <= min_user_deg) {
                    cli_reply(">ERR dev sensor limit set: max must > min\r\n");
                    return;
                }
                if (!dev_build_control_reference(s_dev.slot, "sensor limit",
                                                 &control_ref_zero, &user_to_motor, NULL)) {
                    return;
                }
                min_deg = min_user_deg * user_to_motor;
                max_deg = max_user_deg * user_to_motor;
                if (max_deg < min_deg) {
                    float t = min_deg;
                    min_deg = max_deg;
                    max_deg = t;
                }
                if ((max_deg - min_deg) < 0.1f) {
                    cli_reply(">ERR dev sensor limit set: mapped range too small\r\n");
                    return;
                }
                if (!dev_soft_limit_apply(s_dev.slot, DEV_LIMIT_UPDATE_BOTH, min_deg, max_deg,
                                          "dev sensor limit set", &rep)) {
                    return;
                }
                DBG_UART_Printf(">OK dev sensor limit set joint%u user=[%.2f, %.2f] motor=[%.2f, %.2f] enabled=%u ref(zero=%.2f axis=%.3f,%.3f,%.3f)\r\n",
                                (unsigned)s_dev.slot,
                                (double)min_user_deg,
                                (double)max_user_deg,
                                (double)rep.min_deg,
                                (double)rep.max_deg,
                                (unsigned)rep.enabled,
                                (double)rep.ref_zero_deg,
                                (double)rep.ref_axis[0],
                                (double)rep.ref_axis[1],
                                (double)rep.ref_axis[2]);
            }
            return;
#else
            cli_reply(">ERR dev sensor limit set: not compiled\r\n");
            return;
#endif
        }
        if (strcmp(argv[3], "sample") == 0) {
#if DBG_CLI_DEV_LIMIT_CLI
            Nz001SoftLimitReportPayload rep;
            const char *source = "motor_rel";
            const char *side_name = "auto";
            float sample_rel = 0.0f;
            dev_limit_update_side_t side = DEV_LIMIT_UPDATE_AUTO;

            if (argc >= 5) {
                to_lower_inplace(argv[4]);
                if (strcmp(argv[4], "min") == 0) {
                    side = DEV_LIMIT_UPDATE_MIN;
                    side_name = "min";
                } else if (strcmp(argv[4], "max") == 0) {
                    side = DEV_LIMIT_UPDATE_MAX;
                    side_name = "max";
                } else if (strcmp(argv[4], "auto") == 0) {
                    side = DEV_LIMIT_UPDATE_AUTO;
                    side_name = "auto";
                } else {
                    cli_reply(">ERR dev sensor limit sample: use [min|max|auto]\r\n");
                    return;
                }
            }
            if (!dev_sample_limit_rel(s_dev.slot, &sample_rel, &source)) {
                cli_reply(">ERR dev sensor limit sample: no valid rel (need motor_zero or fresh joint)\r\n");
                return;
            }
            if (!dev_soft_limit_apply(s_dev.slot, side, sample_rel, sample_rel,
                                      "dev sensor limit sample", &rep)) {
                return;
            }
            DBG_UART_Printf(">OK dev sensor limit sample joint%u side=%s src=%s rel=%.2f enabled=%u range=[%.2f, %.2f]\r\n",
                            (unsigned)s_dev.slot,
                            side_name,
                            source,
                            (double)sample_rel,
                            (unsigned)rep.enabled,
                            (double)rep.min_deg,
                            (double)rep.max_deg);
            return;
#else
            cli_reply(">ERR dev sensor limit sample: not compiled\r\n");
            return;
#endif
        }
        if (strcmp(argv[3], "on") == 0) {
            uint8_t ref_flags = 0u;
            float ref_zero = 0.0f;
            float ref_axis[3] = {0.0f, 0.0f, 0.0f};
            Nz001SoftLimitReportPayload rep;
            if (!dev_build_limit_ref(s_dev.slot, &ref_flags, &ref_zero, ref_axis)) {
                cli_reply(">ERR dev sensor limit on: ref build failed\r\n");
                return;
            }
            if (!ProtoMotor_MasterSoftLimitSet(s_dev.slot,
                                               NZ001_SOFT_LIMIT_ENABLED_RESUME,
                                               0.0f,
                                               0.0f,
                                               ref_flags,
                                               ref_zero,
                                               ref_axis)) {
                dev_print_remote_error("dev sensor limit on");
                return;
            }
            if (!ProtoMotor_MasterFetchSoftLimitReport(s_dev.slot, 220u, &rep)) {
                cli_reply(">ERR dev sensor limit on: no report\r\n");
                return;
            }
            if (rep.enabled != NZ001_SOFT_LIMIT_ENABLED_ENABLE) {
                DBG_UART_Printf(">ERR dev sensor limit on: still disabled range=[%.2f, %.2f]\r\n",
                                (double)rep.min_deg,
                                (double)rep.max_deg);
                return;
            }
            dev_update_ref_stale_flag(s_dev.slot, &rep);
            DBG_UART_Printf(">OK dev sensor limit on joint%u range=[%.2f, %.2f] status=0x%02X\r\n",
                            (unsigned)rep.joint,
                            (double)rep.min_deg,
                            (double)rep.max_deg,
                            (unsigned)rep.status_flags);
            return;
        }
        if (strcmp(argv[3], "off") == 0) {
            uint8_t ref_flags = 0u;
            float ref_zero = 0.0f;
            float ref_axis[3] = {0.0f, 0.0f, 0.0f};
            Nz001SoftLimitReportPayload rep;
            if (!dev_build_limit_ref(s_dev.slot, &ref_flags, &ref_zero, ref_axis)) {
                cli_reply(">ERR dev sensor limit off: ref build failed\r\n");
                return;
            }
            if (!ProtoMotor_MasterSoftLimitSet(s_dev.slot,
                                               NZ001_SOFT_LIMIT_ENABLED_DISABLE,
                                               0.0f,
                                               0.0f,
                                               ref_flags, ref_zero, ref_axis)) {
                dev_print_remote_error("dev sensor limit off");
                return;
            }
            if (!ProtoMotor_MasterFetchSoftLimitReport(s_dev.slot, 220u, &rep)) {
                cli_reply(">ERR dev sensor limit off: no report\r\n");
                return;
            }
            if (rep.enabled != NZ001_SOFT_LIMIT_ENABLED_DISABLE) {
                DBG_UART_Printf(">ERR dev sensor limit off: still enabled=%u range=[%.2f, %.2f]\r\n",
                                (unsigned)rep.enabled,
                                (double)rep.min_deg,
                                (double)rep.max_deg);
                return;
            }
            dev_update_ref_stale_flag(s_dev.slot, &rep);
            s_dev.fallback_danger_sent_mask &= (uint8_t)~(uint8_t)(1u << s_dev.slot);
            DBG_UART_Printf(">OK dev sensor limit off joint%u range_keep=[%.2f, %.2f]\r\n",
                            (unsigned)rep.joint,
                            (double)rep.min_deg,
                            (double)rep.max_deg);
            return;
        }
        if (strcmp(argv[3], "status") == 0) {
#if DBG_CLI_DEV_LIMIT_CLI
            Nz001SoftLimitReportPayload rep;
            if (!ProtoMotor_MasterFetchSoftLimitReport(s_dev.slot, 200u, &rep)) {
                cli_reply(">ERR dev sensor limit status: no report\r\n");
                return;
            }
            dev_update_ref_stale_flag(s_dev.slot, &rep);
            DBG_UART_Printf(">OK dev sensor limit joint%u enabled=%u range=[%.2f, %.2f] status=0x%02X zero_delta=%.2f axis_delta=%.2fdeg\r\n",
                            (unsigned)rep.joint,
                            (unsigned)rep.enabled,
                            (double)rep.min_deg,
                            (double)rep.max_deg,
                            (unsigned)rep.status_flags,
                            (double)rep.zero_delta_deg,
                            (double)rep.axis_delta_deg);
            return;
#else
            cli_reply(">ERR dev sensor limit status: not compiled\r\n");
            return;
#endif
        }
        if (strcmp(argv[3], "save") == 0) {
            if (!ProtoMotor_MasterSoftLimitSave()) {
                cli_reply(">ERR dev sensor limit save\r\n");
                return;
            }
            cli_reply(">OK dev sensor limit save\r\n");
            return;
        }
#if DBG_CLI_DEV_LIMIT_CLI
        cli_reply(">ERR dev sensor limit: use set min|max DEG | set MIN MAX | sample | on | off | status | save\r\n");
#else
        cli_reply(">ERR dev sensor limit: use on | off | save\r\n");
#endif
        return;
#endif
    }

    cli_reply(">ERR dev sensor: unknown subcommand\r\n");
}

static void cmd_dev(int argc, char *argv[])
{
    if (argc < 2) {
        dev_print_status();
        return;
    }

    to_lower_inplace(argv[1]);

    if (strcmp(argv[1], "on") == 0) {
        s_dev.enabled = 1u;
        cli_reply(">OK dev on\r\n");
        return;
    }
    if (strcmp(argv[1], "off") == 0) {
        s_dev.enabled = 0u;
        dev_exit_motor();
        cli_reply(">OK dev off\r\n");
        return;
    }
    if (strcmp(argv[1], "status") == 0) {
        dev_print_status();
        return;
    }
    if (strcmp(argv[1], "stream") == 0) {
        if (argc < 3) {
            DBG_UART_Printf(">OK dev stream=%u (0=quiet 1=realtime)\r\n",
                            (unsigned)s_dev.stream_realtime);
            return;
        }
        to_lower_inplace(argv[2]);
        if (strcmp(argv[2], "status") == 0) {
            DBG_UART_Printf(">OK dev stream=%u (0=quiet 1=realtime)\r\n",
                            (unsigned)s_dev.stream_realtime);
            return;
        }
        int v = parse_onoff(argv[2]);
        if (v < 0) {
            cli_reply(">ERR dev stream: need 0|1|on|off|status\r\n");
            return;
        }
        s_dev.stream_realtime = (v != 0) ? 1u : 0u;
        DBG_UART_Printf(">OK dev stream=%u\r\n", (unsigned)s_dev.stream_realtime);
        return;
    }
#if NZ001_HAS_MOTOR
    if (strcmp(argv[1], "motor") == 0) {
        cmd_dev_motor(argc, argv);
        return;
    }
#else
    if (strcmp(argv[1], "motor") == 0) {
        cmd_dev_motor_remote(argc, argv);
        return;
    }
#endif
    if (strcmp(argv[1], "sensor") == 0) {
        cmd_dev_sensor(argc, argv);
        return;
    }

    cli_reply(">ERR dev: use on|off|status|stream|motor|sensor\r\n");
}

#if DBG_CLI_DUMP_RAW_LINE
static void cli_dump_received_line(const char *buf, uint16_t len)
{
    DBG_UART_Printf("\r\n[CLI rx] len=%u hex:", (unsigned)len);
    for (uint16_t i = 0u; i < len; ++i) {
        DBG_UART_Printf(" %02X", (unsigned char)buf[i]);
    }
    DBG_UART_PutString("\r\n[CLI rx] txt:");
    for (uint16_t i = 0u; i < len; ++i) {
        unsigned char c = (unsigned char)buf[i];
        if (c >= 32u && c <= 126u) {
            DBG_UART_PutChar((char)c);
        } else {
            DBG_UART_PutChar('.');
        }
    }
    DBG_UART_PutString("\r\n");
}
#endif

static void process_line(char *line)
{
#if DBG_CLI_DUMP_RAW_LINE
    {
        size_t n = strlen(line);
        if (n > (size_t)DBG_CLI_LINE_MAX) {
            n = (size_t)DBG_CLI_LINE_MAX;
        }
        cli_dump_received_line(line, (uint16_t)n);
    }
#endif
    /* 去首尾空白与 \r\n */
    char *p = line;
    while (*p == ' ' || *p == '\t') {
        ++p;
    }
    char *end = p + strlen(p);
    while (end > p && ((unsigned char)end[-1] <= ' ')) {
        *--end = '\0';
    }

    if (*p == '\0') {
        return;
    }

    if (*p != '>') {
        cli_reply(">ERR line must start with '>'\r\n");
        return;
    }
    ++p;
    while (*p == ' ' || *p == '\t') {
        ++p;
    }

    /* 可选前缀：R = 信息/日志，C = 控制（仅作分类，解析器共用） */
    if ((p[0] == 'r' || p[0] == 'R') && (p[1] == ' ' || p[1] == '\t')) {
        p += 2;
        while (*p == ' ' || *p == '\t') {
            ++p;
        }
    } else if ((p[0] == 'c' || p[0] == 'C') && (p[1] == ' ' || p[1] == '\t')) {
        p += 2;
        while (*p == ' ' || *p == '\t') {
            ++p;
        }
    }

    char work[DBG_CLI_LINE_MAX + 1u];
    if (strlen(p) >= sizeof(work)) {
        cli_reply(">ERR line too long\r\n");
        return;
    }
    memcpy(work, p, strlen(p) + 1u);

    char *argv[12];
    int argc = split_args(work, argv, (int)(sizeof(argv) / sizeof(argv[0])));
    if (argc < 1) {
        return;
    }

    to_lower_inplace(argv[0]);

    if (strcmp(argv[0], "help") == 0 || strcmp(argv[0], "?") == 0) {
        print_help();
        return;
    }
    if (strcmp(argv[0], "log") == 0) {
        cmd_log(argc, argv);
        return;
    }
    if (strcmp(argv[0], "dev") == 0) {
        cmd_dev(argc, argv);
        return;
    }
#if NZ001_HAS_MOTOR
    if (strcmp(argv[0], "motor") == 0) {
        cmd_motor(argc, argv);
        return;
    }
#else
    if (strcmp(argv[0], "link") == 0) {
        if (argc < 3) {
            cli_reply(">ERR link motor: use set|hold|stop|mode|profile|estop|clear|danger\r\n");
            return;
        }
        to_lower_inplace(argv[1]);
        if (strcmp(argv[1], "motor") != 0) {
            cli_reply(">ERR link motor: use set|hold|stop|mode|profile|estop|clear|danger\r\n");
            return;
        }
        LinkMotorCli_Handle(argc - 2, argv + 2);
        return;
    }
#endif
    if (strcmp(argv[0], "knob") == 0) {
        cmd_knob(argc, argv);
        return;
    }

    cli_reply(">ERR unknown command (try >help)\r\n");
}

static void try_idle_line_flush(void)
{
    if (s_line_len == 0u) {
        return;
    }
    uint32_t now = HAL_GetTick();
    if ((uint32_t)(now - s_line_idle_ref_ms) < (uint32_t)DBG_CLI_IDLE_GAP_MS) {
        return;
    }
    s_line[s_line_len] = '\0';
    process_line(s_line);
    s_line_len = 0u;
}

void DbgCli_SetKnobServo(void *knob_ctx)
{
    s_knob_cli = (knob_servo_t *)knob_ctx;
}

uint8_t DbgCli_MotorZeroValid(uint8_t slot)
{
    if (slot >= 6u) {
        return 0u;
    }
    return s_dev.motor_zero_valid[slot];
}

float DbgCli_MotorZeroDeg(uint8_t slot)
{
    if (slot >= 6u) {
        return 0.0f;
    }
    return s_dev.motor_zero_deg[slot];
}

uint8_t DbgCli_IsSlotKnobMasterBlocked(uint8_t slot)
{
    if (slot >= 6u || s_dev.slot == DBG_CLI_DEV_SLOT_NONE) {
        return 0u;
    }
    if (s_dev.slot != slot) {
        return 0u;
    }
    if (s_dev.cal_motor_unloaded != 0u) {
        return 1u;
    }
    if (s_dev.cal_auto_phase != DEV_CAL_AUTO_OFF) {
        return 1u;
    }
    if (s_dev.zero_align_active != 0u) {
        return 1u;
    }
    return 0u;
}

void DbgCli_Init(void)
{
    DbgLog_Init();
    s_knob_cli         = NULL;
    s_knob_raw_stream  = 0u;
    s_line_len         = 0u;
    s_line_idle_ref_ms = HAL_GetTick();
    memset(&s_dev, 0, sizeof(s_dev));
    s_dev.slot = DBG_CLI_DEV_SLOT_NONE;
    s_dev.stream_realtime = 1u;
}

#if !NZ001_HAS_MOTOR
void DbgCli_RegisterDangerNotify(void)
{
#if DBG_CLI_DANGER_LOG
    ProtoMotor_MasterSetDangerNotifyHandler(dbg_cli_danger_notify);
#endif
}
#endif

#if NZ001_HAS_MOTOR

static void dev_print_motor_status(uint32_t now_ms)
{
    (void)now_ms;

    if (s_dev.slot == DBG_CLI_DEV_SLOT_NONE) {
        return;
    }

    const dev_slot_cfg_t *cfg = &s_dev_slots[s_dev.slot];
    if (cfg->proto == DEV_MOTOR_GO) {
        M8010_Status_t st;
        if (!M8010_GetLastStatus(cfg->id, &st)) {
            DBG_UART_Printf("[DEV][MOTOR] slot%u ID%u no GO feedback\r\n",
                            (unsigned)s_dev.slot,
                            (unsigned)cfg->id);
            return;
        }
        float raw_angle = wrap_deg_0_360(((float)st.pos_q15 * 360.0f) /
                                         (32768.0f * DBG_CLI_DEV_GO_RATIO));
        float angle = dev_motor_display_angle(s_dev.slot, raw_angle);
        float speed = ((float)st.speed_q8 * 360.0f) /
                      (256.0f * DBG_CLI_DEV_GO_RATIO);
        float torque = (float)st.torque_q8 / 256.0f;
        DBG_UART_Printf("[DEV][MOTOR] slot%u ID%u GO angle=%.2fdeg raw=%.2fdeg zero=%.2fdeg speed=%.2fdps tau=%.3fNm temp=%d err=%u\r\n",
                        (unsigned)s_dev.slot,
                        (unsigned)cfg->id,
                        (double)angle,
                        (double)raw_angle,
                        (double)((s_dev.motor_zero_valid[s_dev.slot] != 0u) ? s_dev.motor_zero_deg[s_dev.slot] : 0.0f),
                        (double)speed,
                        (double)torque,
                        (int)st.temp_c,
                        (unsigned)st.error);
    } else {
        LK_Status_t st;
        if (!LK_GetLastStatus(cfg->id, &st)) {
            DBG_UART_Printf("[DEV][MOTOR] slot%u ID%u no LK feedback\r\n",
                            (unsigned)s_dev.slot,
                            (unsigned)cfg->id);
            return;
        }
        float raw_angle = wrap_deg_0_360((float)dev_lk_encoder_to_deg_x100(st.encoder) / 100.0f);
        float angle = dev_motor_display_angle(s_dev.slot, raw_angle);
        DBG_UART_Printf("[DEV][MOTOR] slot%u ID%u LK angle=%.2fdeg raw=%.2fdeg zero=%.2fdeg speed=%ddps temp=%d pow/iq=%d\r\n",
                        (unsigned)s_dev.slot,
                        (unsigned)cfg->id,
                        (double)angle,
                        (double)raw_angle,
                        (double)((s_dev.motor_zero_valid[s_dev.slot] != 0u) ? s_dev.motor_zero_deg[s_dev.slot] : 0.0f),
                        (int)st.speed,
                        (int)st.temp,
                        (int)st.power_or_torque);
    }
}

#endif /* NZ001_HAS_MOTOR */

void DbgCli_ServiceDev(uint32_t now_ms)
{
    if (s_dev.enabled == 0u || s_dev.slot == DBG_CLI_DEV_SLOT_NONE) {
        return;
    }

#if IMU_AXIS_CAL_ENABLE
    if (s_dev.cal_auto_phase != DEV_CAL_AUTO_OFF) {
#if !NZ001_HAS_MOTOR
        ProtoMotor_MasterPollService(now_ms);
#endif
        dev_cal_auto_service();
        return;
    }
#endif

#if NZ001_HAS_MOTOR
    if ((uint32_t)(now_ms - s_dev.last_motor_log_ms) >=
        (uint32_t)DBG_CLI_DEV_MOTOR_STREAM_MS) {
        s_dev.last_motor_log_ms = now_ms;
        if (s_dev.stream_realtime != 0u) {
            dev_print_motor_status(now_ms);
        }
    }
#else
    ProtoMotor_MasterPollService(now_ms);
#if DBG_CLI_DEV_MOTOR_STREAM_LOG
    if ((uint32_t)(now_ms - s_dev.last_motor_log_ms) >=
        (uint32_t)DBG_CLI_DEV_MOTOR_STREAM_MS) {
        s_dev.last_motor_log_ms = now_ms;
        if (s_dev.stream_realtime != 0u &&
            (s_dev.motor_log_raw != 0u || s_dev.motor_log_cmd != 0u)) {
            dev_print_motor_stream_remote();
        }
    }
#endif
#endif

    if (s_dev.sensor_on == 0u) {
        return;
    }

    if ((uint32_t)(now_ms - s_dev.last_sensor_check_ms) <
        (uint32_t)DBG_CLI_DEV_SENSOR_CHECK_MS) {
        return;
    }
    s_dev.last_sensor_check_ms = now_ms;

    uint32_t sample_now_ms = HAL_GetTick();
    dev_sensor_stream_snap_t stream_snap;
    dev_collect_sensor_stream(s_dev.slot, sample_now_ms, &stream_snap);
#if DBG_CLI_DEV_SENSOR_STREAM
    if (s_dev.sensor_log != 0u && s_dev.stream_realtime != 0u) {
        dev_print_sensor_stream(&stream_snap, "[DEV][SENSOR]");
    }
#endif

    if (dev_sensor_stream_is_fresh(&stream_snap, (uint32_t)DBG_CLI_DEV_SENSOR_STALE_MS) == 0u) {
        dev_reset_sensor_baseline();
        dev_zero_align_abort("sensor_stale");
#if IMU_AXIS_CAL_ENABLE
        dev_cal_auto_abort("sensor_stale");
#endif
        dev_warn_sensor_stale(sample_now_ms, &stream_snap);
        return;
    }

    float sensor_joint = 0.0f;
    if (stream_snap.joint_ok != 0u) {
        sensor_joint = stream_snap.joint_deg;
    } else if (!dev_get_sensor_joint_relative(s_dev.slot, &sensor_joint)) {
        return;
    }

    float motor_deg = 0.0f;
    if (stream_snap.motor_ok != 0u) {
        motor_deg = stream_snap.motor_deg;
    } else if (!dev_get_motor_angle(s_dev.slot, &motor_deg)) {
        return;
    }

#if !NZ001_HAS_MOTOR
    dev_maybe_trigger_fallback_danger(s_dev.slot, sensor_joint, 1u);
#endif

    if (s_dev.prev_valid == 0u) {
        s_dev.prev_motor_deg = motor_deg;
        s_dev.prev_sensor_deg = sensor_joint;
        s_dev.prev_valid = 1u;
        s_dev.warn_count = 0u;
        dev_zero_align_process(now_ms, motor_deg, sensor_joint);
        return;
    }

    float dm = wrap_diff_deg(motor_deg - s_dev.prev_motor_deg);
    float ds = wrap_diff_deg(sensor_joint - s_dev.prev_sensor_deg);
    uint8_t suspicious = 0u;
    const char *reason = "unknown";
    ImuJointCalib_t c;
    memset(&c, 0, sizeof(c));
    (void)ImuBus_GetJointCalib(s_dev.slot, &c);

    if (cli_absf(dm) >= DBG_CLI_DEV_MOTOR_MOVE_MIN_DEG) {
        if (cli_absf(ds) < DBG_CLI_DEV_SENSOR_MOVE_MIN_DEG) {
            suspicious = 1u;
            reason = "sensor_static";
        } else if (stream_snap.skew_ok != 0u &&
                   stream_snap.skew_ms <= (uint32_t)DBG_CLI_DEV_SENSOR_WARN_MAX_SKEW_MS) {
            float ratio = cli_absf(ds / dm);
            if (ratio < 0.30f || ratio > 3.00f) {
                suspicious = 1u;
                reason = "ratio_mismatch";
            }
        }
    }

    if (suspicious != 0u) {
        if (s_dev.warn_count < 255u) {
            s_dev.warn_count++;
        }
        if (s_dev.warn_count >= DBG_CLI_DEV_SENSOR_WARN_COUNT &&
            (uint32_t)(now_ms - s_dev.last_sensor_warn_ms) >=
                (uint32_t)DBG_CLI_DEV_SENSOR_WARN_REPEAT_MS) {
            s_dev.last_sensor_warn_ms = now_ms;
            char skew_text[16];
            if (stream_snap.skew_ok != 0u) {
                (void)snprintf(skew_text, sizeof(skew_text), "%lu",
                               (unsigned long)stream_snap.skew_ms);
            } else {
                (void)snprintf(skew_text, sizeof(skew_text), "-");
            }
#if DBG_CLI_DEV_SENSOR_STREAM
            DBG_UART_Printf("[WARN][DEV_SENSOR] %s slot%u ID%u parent%u child%u dm=%.2fdeg ds=%.2fdeg skew=%s axis=%.2f,%.2f,%.2f sign=%d scale=%.3f rawgain=%.3f\r\n",
                            reason,
                            (unsigned)s_dev.slot,
                            (unsigned)s_dev_slots[s_dev.slot].id,
                            (unsigned)c.parent_ch,
                            (unsigned)c.child_ch,
                            (double)dm,
                            (double)ds,
                            skew_text,
                            (double)c.axis[0],
                            (double)c.axis[1],
                            (double)c.axis[2],
                            (int)c.sign,
                            (double)c.scale,
                            (double)c.raw_per_motor_gain);
#endif
#if DBG_CLI_DEV_SENSOR_STREAM
            if (s_dev.sensor_log != 0u && s_dev.stream_realtime != 0u) {
                dev_print_sensor_stream(&stream_snap, "[DEV][SENSOR]");
            }
#endif
            dev_zero_align_abort(reason);
        }
    } else {
        s_dev.warn_count = 0u;
        dev_zero_align_process(now_ms, motor_deg, sensor_joint);
    }

    s_dev.prev_motor_deg = motor_deg;
    s_dev.prev_sensor_deg = sensor_joint;
}

void DbgCli_ServiceKnobLog(uint32_t now_ms)
{
#if DBG_CLI_KNOB_LOG
    uint8_t deg_log;
    uint8_t raw_log;

    if (s_knob_cli == NULL) {
        return;
    }

    deg_log = DbgLog_IsEnabled(DBG_LOG_KNOB) ? 1u : 0u;
    raw_log = s_knob_raw_stream;
    if (deg_log == 0u && raw_log == 0u) {
        return;
    }

    static uint32_t s_last_ms;
    if ((uint32_t)(now_ms - s_last_ms) < (uint32_t)DBG_CLI_KNOB_STREAM_MS) {
        return;
    }
    s_last_ms = now_ms;

    if (deg_log != 0u) {
        int32_t deg[KNOB_SERVO_N];
        if (!knob_manual_read_rel_deg_signed_x100(s_knob_cli, deg)) {
            return;
        }

        DBG_UART_Printf("[KNOB] ");
        for (int i = 0; i < KNOB_SERVO_N; ++i) {
            char cell[24];
            knob_cli_format_deg(cell, sizeof(cell), deg[i]);
            if (i > 0) {
                DBG_UART_PutChar(' ');
            }
            DBG_UART_PutString(cell);
        }
        DBG_UART_PutString("\r\n");
    } else if (raw_log != 0u) {
        uint16_t rel[KNOB_SERVO_N];
        if (!knob_manual_read_rel(s_knob_cli, rel)) {
            return;
        }
    }

    if (raw_log != 0u) {
        DBG_UART_Printf("[KNOB][RAW] abs_s %d %d %d %d %d %d | zero %u %u %u %u %u %u\r\n",
                        KNOB_POS_S(s_knob_cli->last_abs_raw[0]),
                        KNOB_POS_S(s_knob_cli->last_abs_raw[1]),
                        KNOB_POS_S(s_knob_cli->last_abs_raw[2]),
                        KNOB_POS_S(s_knob_cli->last_abs_raw[3]),
                        KNOB_POS_S(s_knob_cli->last_abs_raw[4]),
                        KNOB_POS_S(s_knob_cli->last_abs_raw[5]),
                        (unsigned)s_knob_cli->zero.zero_raw[0],
                        (unsigned)s_knob_cli->zero.zero_raw[1],
                        (unsigned)s_knob_cli->zero.zero_raw[2],
                        (unsigned)s_knob_cli->zero.zero_raw[3],
                        (unsigned)s_knob_cli->zero.zero_raw[4],
                        (unsigned)s_knob_cli->zero.zero_raw[5]);
    }
#else
    (void)now_ms;
#endif
}

void DbgCli_Service(void)
{
    int c;

    while ((c = DBG_UART_RxDequeue()) >= 0) {
        if (c == '\r' || c == '\n') {
            if (s_line_len > 0u) {
                s_line[s_line_len] = '\0';
                process_line(s_line);
                s_line_len = 0u;
            }
            continue;
        }

        if (c < 32 || c > 126) {
            continue;
        }

        if (s_line_len >= DBG_CLI_LINE_MAX) {
            s_line_len = 0u;
            cli_reply(">ERR line overflow\r\n");
            continue;
        }

        s_line[s_line_len++] = (char)c;
        s_line_idle_ref_ms   = HAL_GetTick();
    }

    try_idle_line_flush();
}
