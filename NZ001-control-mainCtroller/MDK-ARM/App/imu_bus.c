/**
 * @file imu_bus.c
 * @brief 多路 IMU：4051 分时选通。每路切换后丢弃残帧，并在 WAITING 内收齐 0x51/0x52/0x53/0x59 后提交。
 * @note 软串口 log 编译开关 IMU_STREAM_LOG / IMU_AXIS_CAL_ENABLE 见 imu_bus.h 文件头。
 */
#include "imu_bus.h"
#include "app_config_store.h"
#include "dbg_log.h"
#include "debug_softuart.h"
#include "proto_motor_master.h"
#include <string.h>
#include <stdio.h>
#include <math.h>

/* WIT 单次回包命令（参考维特智能协议文档） */
static const uint8_t IMU_CMD_SINGLE_SHOT[5] = {0xFF, 0xAA, 0x27, 0x00, 0x00};

#if IMU_WT901_RSW_INIT
/* WT901 寄存器写保护解锁/保存命令（写寄存器推荐顺序：unlock -> write -> save） */
static const uint8_t IMU_CMD_WT901_UNLOCK[5] = {0xFF, 0xAA, 0x69, 0x88, 0xB5};
static const uint8_t IMU_CMD_WT901_SAVE[5]   = {0xFF, 0xAA, 0x00, 0x00, 0x00};
/* RSW(0x02)：bit1 ACC、bit2 GYRO、bit3 ANGLE、bit9 QUATER（默认 IMU_WT901_RSW_MASK=0x020E） */
static const uint8_t IMU_CMD_WT901_RSW_SET[5] = {
    0xFF, 0xAA, 0x02,
    (uint8_t)(IMU_WT901_RSW_MASK & 0xFFu),
    (uint8_t)((IMU_WT901_RSW_MASK >> 8) & 0xFFu)
};
#endif

#if IMU_WT901_RRATE_SINGLE_INIT
/* WT901CM / WT9011G4K：RRATE(0x03)=0x0C → 单次回传（手册 Note 2） */
static const uint8_t IMU_CMD_WT901_RRATE_SINGLE[5] = {0xFF, 0xAA, 0x03, 0x0C, 0x00};
#endif

/* 当前用于 IMU 通讯的硬件串口 */
static UART_HandleTypeDef *s_imu_huart = NULL;

/* WIT 帧解析器 & 当前通道的 IMU 数据 */
static WitParser  s_wit_parser;
static ImuWitData s_imu_cur;

/* 多路 IMU 数据快照，对外可见 */
ImuWitData g_imu_all[IMU_MUX_CH_NUM];

static ImuJointCalib_t s_joint_calibs[IMU_JOINT_COUNT];
static uint8_t s_joint_calibs_loaded;

#if IMU_AXIS_CAL_ENABLE

#ifndef IMU_AXIS_CAL_MIN_V_NORM
/** delta 向量部分最小范数（过小视为未有效转动） */
#define IMU_AXIS_CAL_MIN_V_NORM  0.02f
#endif
#ifndef IMU_AXIS_CAL_MAX_PAIR_DIRS
/** 全样本两两组合的最大增量数：N*(N-1)/2 */
#define IMU_AXIS_CAL_MAX_PAIR_DIRS  ((IMU_AXIS_CAL_MAX_SAMPLES * (IMU_AXIS_CAL_MAX_SAMPLES - 1u)) / 2u)
#endif
#ifndef IMU_AXIS_CAL_BIN_COUNT
#define IMU_AXIS_CAL_BIN_COUNT  5u
#endif
#ifndef IMU_AXIS_CAL_PAIR_AGREE_DEG
#define IMU_AXIS_CAL_PAIR_AGREE_DEG  10.0f
#endif
#ifndef IMU_AXIS_CAL_PAIR_CLUSTER_DEG
#define IMU_AXIS_CAL_PAIR_CLUSTER_DEG  12.0f
#endif
#ifndef IMU_AXIS_CAL_PAIR_ANGLE_BINS
#define IMU_AXIS_CAL_PAIR_ANGLE_BINS  91u
#endif
#ifndef IMU_AXIS_CAL_WINDOW_MAX
#define IMU_AXIS_CAL_WINDOW_MAX  3u
#endif
#ifndef IMU_AXIS_CAL_WINDOW_CLUSTER_MIN_DIRS
#define IMU_AXIS_CAL_WINDOW_CLUSTER_MIN_DIRS  3u
#endif
#ifndef IMU_AXIS_CAL_WINDOW_FIXED_COUNT
#define IMU_AXIS_CAL_WINDOW_FIXED_COUNT  3u
#endif
#ifndef IMU_AXIS_CAL_WINDOW_TARGET_DIRS
#define IMU_AXIS_CAL_WINDOW_TARGET_DIRS  6u
#endif
#ifndef IMU_AXIS_CAL_FINAL_BIN_MIN_DEG
#define IMU_AXIS_CAL_FINAL_BIN_MIN_DEG  50.0f
#endif
#ifndef IMU_AXIS_CAL_FINAL_BIN_MAX_DEG
#define IMU_AXIS_CAL_FINAL_BIN_MAX_DEG  70.0f
#endif
#ifndef IMU_AXIS_CAL_FINAL_WINDOW_DIRS
#define IMU_AXIS_CAL_FINAL_WINDOW_DIRS  6u
#endif
#ifndef IMU_AXIS_CAL_FINAL_WINDOW_STEP
#define IMU_AXIS_CAL_FINAL_WINDOW_STEP  1u
#endif
#ifndef IMU_AXIS_CAL_FINAL_SELECT_WINDOWS
#define IMU_AXIS_CAL_FINAL_SELECT_WINDOWS  3u
#endif
#ifndef IMU_AXIS_CAL_FINAL_MAX_OVERLAP
#define IMU_AXIS_CAL_FINAL_MAX_OVERLAP  3u
#endif
#ifndef IMU_AXIS_CAL_FINAL_MIN_CLUSTER
#define IMU_AXIS_CAL_FINAL_MIN_CLUSTER  4u
#endif
#ifndef IMU_AXIS_CAL_FINAL_MAX_CLUSTER_P90
#define IMU_AXIS_CAL_FINAL_MAX_CLUSTER_P90  20.0f
#endif
#ifndef IMU_AXIS_CAL_FINAL_WEIGHT_MIN
#define IMU_AXIS_CAL_FINAL_WEIGHT_MIN  0.25f
#endif
#ifndef IMU_AXIS_CAL_FINAL_WEIGHT_MAX
#define IMU_AXIS_CAL_FINAL_WEIGHT_MAX  1.00f
#endif
#ifndef IMU_AXIS_CAL_FIXED_KIND_TAG
#define IMU_AXIS_CAL_FIXED_KIND_TAG  "inc_cp_l"
#endif

typedef struct {
    uint8_t   active;
    uint8_t   joint;
    uint8_t   count;
    uint8_t   max_samples;
    ImuQuat_t rel_pc[IMU_AXIS_CAL_MAX_SAMPLES];
    ImuQuat_t rel_cp[IMU_AXIS_CAL_MAX_SAMPLES];
    uint32_t  sample_ms[IMU_AXIS_CAL_MAX_SAMPLES];
    uint32_t  parent_ts_ms[IMU_AXIS_CAL_MAX_SAMPLES];
    uint32_t  child_ts_ms[IMU_AXIS_CAL_MAX_SAMPLES];
    float     motor_deg[IMU_AXIS_CAL_MAX_SAMPLES];
    uint8_t   motor_valid[IMU_AXIS_CAL_MAX_SAMPLES];
} imu_axis_cal_session_t;

static imu_axis_cal_session_t s_axis_cal;
static float     s_axis_cal_pair_dirs[IMU_AXIS_CAL_MAX_PAIR_DIRS][3];
static uint8_t   s_axis_cal_pair_i[IMU_AXIS_CAL_MAX_PAIR_DIRS];
static uint8_t   s_axis_cal_pair_j[IMU_AXIS_CAL_MAX_PAIR_DIRS];
static float     s_axis_cal_pair_mid[IMU_AXIS_CAL_MAX_PAIR_DIRS];
static uint16_t  s_axis_cal_window_indices[IMU_AXIS_CAL_MAX_PAIR_DIRS];
static uint16_t  s_axis_cal_cluster_indices[IMU_AXIS_CAL_MAX_PAIR_DIRS];

static void imu_quat_copy(ImuQuat_t *dst, const ImuQuat_t *src)
{
    if (dst == NULL || src == NULL) {
        return;
    }
    dst->q[0] = src->q[0];
    dst->q[1] = src->q[1];
    dst->q[2] = src->q[2];
    dst->q[3] = src->q[3];
}

#endif /* IMU_AXIS_CAL_ENABLE */

/* 当前 4051 选中的通道号 */
static uint8_t s_active_ch = 0;

/* 原始字节调试缓冲（可选，用于排查通讯问题） */
#define IMU_RAW_BUF_LEN   64U
static uint8_t  s_raw_buf[IMU_RAW_BUF_LEN];
static uint32_t s_raw_total = 0u;

/* 原始数据统计：验证是否有有效帧头及解析成功数（用于排查 4051 通讯） */
static uint32_t s_raw_0x55_cnt = 0u;   /* 收到的 0x55 帧头字节数 */

/* 轮询状态机 */
typedef enum {
    IMU_POLL_STATE_IDLE = 0,   /* 空闲，等待下一次采样 */
    IMU_POLL_STATE_WAITING     /* 已切到本路，等待本窗口内 0x51/0x52/0x53/0x59（或超时） */
} ImuPollState;

static ImuPollState s_poll_state = IMU_POLL_STATE_IDLE;
static uint8_t      s_poll_next_ch = 0;         /* 下一次要轮询的通道号（0~IMU_USED_CH_NUM-1） */
static uint8_t      s_poll_cur_ch  = 0;         /* 当前正在等待凑齐三类的通道号 */
static uint32_t     s_poll_last_ms = 0;         /* 上一次开始某一路 WAITING 的时间 */
static uint32_t     s_poll_deadline_ms = 0;     /* WAITING 超时时间点 */
static uint8_t      s_poll_seen_51 = 0;
static uint8_t      s_poll_seen_52 = 0;
static uint8_t      s_poll_seen_53 = 0;
static uint8_t      s_poll_seen_59 = 0;
static uint32_t     s_poll_settle_until_ms = 0; /* 4051 切换后的残帧丢弃截止时间 */
static volatile uint8_t s_poll_trio_ready = 0;  /* ISR 置位：本窗口已收齐 51/52/53/59 并已写入 g_imu_all */

/* 超时计数，仅调试用，可按需打印出来 */
static uint32_t     s_timeout_cnt[IMU_MUX_CH_NUM] = {0};

#if IMU_STREAM_LOG
/* 健康监控：各通道最近一次「解析成功并写入 g_imu_all」的时间戳 */
static uint32_t s_h_last_commit_ms[IMU_MUX_CH_NUM];
static uint8_t  s_h_ever_commit[IMU_MUX_CH_NUM];
static uint8_t  s_h_stale_active[IMU_MUX_CH_NUM];
static uint32_t s_h_last_warn_ms[IMU_MUX_CH_NUM];
static uint32_t s_h_t0_ms;

static void imu_h_mark_commit(uint8_t ch, uint32_t now_ms)
{
    if (ch < IMU_MUX_CH_NUM) {
        s_h_last_commit_ms[ch] = now_ms;
        s_h_ever_commit[ch]    = 1u;
    }
}
#endif /* IMU_STREAM_LOG */

#ifndef IMU_PRINT_INTERVAL_MS
#define IMU_PRINT_INTERVAL_MS  1000U   /* 帧打印间隔（毫秒） */
#endif
#if IMU_STREAM_LOG
static uint32_t     s_print_last_ms = 0u;
#endif
static uint8_t      s_print_view = (uint8_t)IMU_PRINT_VIEW_ACC;

#if IMU_STREAM_LOG
#define IMU_PRINT_LINE_BUF_LEN       512U
#endif

#ifndef IMU_GRAVITY_PERP_MIN
/* g 在轴垂平面分量下限；越小越接近重力奇异位姿 */
#define IMU_GRAVITY_PERP_MIN  0.10f
#endif
#ifndef IMU_GRAVITY_ZERO_ACC_TOL_G
/* 捕获零点时静止判定：| |a|-1g | 容差 */
#define IMU_GRAVITY_ZERO_ACC_TOL_G  0.08f
#endif
#ifndef IMU_GRAVITY_ZERO_GYRO_TOL_DPS
/* 捕获零点时静止判定：角速度模长阈值 */
#define IMU_GRAVITY_ZERO_GYRO_TOL_DPS  2.0f
#endif
#ifndef IMU_GRAVITY_ZERO_STALE_MS
#define IMU_GRAVITY_ZERO_STALE_MS  200u
#endif

static float imu_wrap_diff_deg(float diff_deg)
{
    while (diff_deg > 180.0f) {
        diff_deg -= 360.0f;
    }
    while (diff_deg <= -180.0f) {
        diff_deg += 360.0f;
    }
    return diff_deg;
}

static void imu_quat_identity(ImuQuat_t *q)
{
    if (q == NULL) {
        return;
    }
    q->q[0] = 1.0f;
    q->q[1] = 0.0f;
    q->q[2] = 0.0f;
    q->q[3] = 0.0f;
}

static uint8_t imu_quat_normalize(ImuQuat_t *q)
{
    if (q == NULL) {
        return 0u;
    }
    float n2 = q->q[0] * q->q[0] + q->q[1] * q->q[1] +
               q->q[2] * q->q[2] + q->q[3] * q->q[3];
    if (n2 < 0.25f || n2 > 4.0f) {
        return 0u;
    }
    float inv = 1.0f / sqrtf(n2);
    q->q[0] *= inv;
    q->q[1] *= inv;
    q->q[2] *= inv;
    q->q[3] *= inv;
    return 1u;
}

static ImuQuat_t imu_quat_conj(ImuQuat_t q)
{
    q.q[1] = -q.q[1];
    q.q[2] = -q.q[2];
    q.q[3] = -q.q[3];
    return q;
}

static ImuQuat_t imu_quat_mul(ImuQuat_t a, ImuQuat_t b)
{
    ImuQuat_t r;
    r.q[0] = a.q[0] * b.q[0] - a.q[1] * b.q[1] - a.q[2] * b.q[2] - a.q[3] * b.q[3];
    r.q[1] = a.q[0] * b.q[1] + a.q[1] * b.q[0] + a.q[2] * b.q[3] - a.q[3] * b.q[2];
    r.q[2] = a.q[0] * b.q[2] - a.q[1] * b.q[3] + a.q[2] * b.q[0] + a.q[3] * b.q[1];
    r.q[3] = a.q[0] * b.q[3] + a.q[1] * b.q[2] - a.q[2] * b.q[1] + a.q[3] * b.q[0];
    (void)imu_quat_normalize(&r);
    return r;
}

static uint8_t imu_axis_normalize(float axis[3])
{
    if (axis == NULL) {
        return 0u;
    }
    float n2 = axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2];
    if (n2 < 0.0001f) {
        return 0u;
    }
    float inv = 1.0f / sqrtf(n2);
    axis[0] *= inv;
    axis[1] *= inv;
    axis[2] *= inv;
    return 1u;
}

static float imu_g_vec_norm(const float v[3])
{
    return sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

static float imu_g_vec_dot(const float a[3], const float b[3])
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

static void imu_g_vec_cross(const float a[3], const float b[3], float out[3])
{
    out[0] = a[1] * b[2] - a[2] * b[1];
    out[1] = a[2] * b[0] - a[0] * b[2];
    out[2] = a[0] * b[1] - a[1] * b[0];
}

static uint8_t imu_g_vec_normalize(float v[3])
{
    float n = imu_g_vec_norm(v);
    if (n < 0.0001f) {
        return 0u;
    }
    float inv = 1.0f / n;
    v[0] *= inv;
    v[1] *= inv;
    v[2] *= inv;
    return 1u;
}

static uint8_t imu_g_build_plane_basis(const float axis[3], float e1[3], float e2[3])
{
    float ref[3] = {0.0f, 0.0f, 1.0f};
    if (axis == NULL || e1 == NULL || e2 == NULL) {
        return 0u;
    }
    if (fabsf(axis[2]) > 0.9f) {
        ref[0] = 1.0f;
        ref[1] = 0.0f;
        ref[2] = 0.0f;
    }
    float proj = imu_g_vec_dot(ref, axis);
    e1[0] = ref[0] - proj * axis[0];
    e1[1] = ref[1] - proj * axis[1];
    e1[2] = ref[2] - proj * axis[2];
    if (!imu_g_vec_normalize(e1)) {
        return 0u;
    }
    imu_g_vec_cross(axis, e1, e2);
    return imu_g_vec_normalize(e2);
}

static void imu_joint_default(uint8_t joint, ImuJointCalib_t *c)
{
    if (c == NULL) {
        return;
    }
    memset(c, 0, sizeof(*c));
    c->parent_ch = (joint == 0u) ? (uint8_t)IMU_BASE_CH : (uint8_t)(joint - 1u);
    c->child_ch = joint;
    c->zero_valid = 0u;
    c->axis_valid = 0u;
    c->sign = 1;
    c->scale = 1.0f;
    c->raw_per_motor_gain = 1.0f;
    c->parent_axis_id = (uint8_t)IMU_SENSOR_AXIS_PZ;
    c->child_axis_id = (uint8_t)IMU_SENSOR_AXIS_PZ;
    c->axis[0] = 0.0f;
    c->axis[1] = 0.0f;
    c->axis[2] = 1.0f;
    c->zero_offset_deg = 0.0f;
    imu_quat_identity(&c->q_rel_zero);
}

static void imu_joint_sync_child_axis_vec(ImuJointCalib_t *c)
{
    float unit[3];

    if (c == NULL) {
        return;
    }
    if (ImuBus_SensorAxisIdToUnit(c->child_axis_id, unit) != 0u) {
        c->axis[0] = unit[0];
        c->axis[1] = unit[1];
        c->axis[2] = unit[2];
    }
}

static uint8_t imu_joint_calib_valid(const ImuJointCalib_t *c)
{
    if (c == NULL ||
        c->parent_ch >= IMU_USED_CH_NUM ||
        c->child_ch >= IMU_USED_CH_NUM ||
        c->sign == 0 ||
        !(c->zero_offset_deg > -100000.0f && c->zero_offset_deg < 100000.0f) ||
        c->scale < 0.05f ||
        c->scale > 20.0f ||
        c->raw_per_motor_gain < -20.0f ||
        c->raw_per_motor_gain > 20.0f ||
        (c->raw_per_motor_gain > -0.05f && c->raw_per_motor_gain < 0.05f)) {
        return 0u;
    }
    if (c->axis_valid != 0u) {
        if (!ImuBus_SensorAxisIdIsValid(c->parent_axis_id) ||
            !ImuBus_SensorAxisIdIsValid(c->child_axis_id)) {
            return 0u;
        }
    }
    ImuJointCalib_t tmp = *c;
    if (!imu_axis_normalize(tmp.axis)) {
        return 0u;
    }
    return 1u;
}

uint8_t ImuBus_SensorAxisIdIsValid(uint8_t axis_id)
{
    return (axis_id <= (uint8_t)IMU_SENSOR_AXIS_NZ) ? 1u : 0u;
}

uint8_t ImuBus_SensorAxisIdToUnit(uint8_t axis_id, float out[3])
{
    if (out == NULL || ImuBus_SensorAxisIdIsValid(axis_id) == 0u) {
        return 0u;
    }
    out[0] = 0.0f;
    out[1] = 0.0f;
    out[2] = 0.0f;
    switch ((ImuSensorAxisId_t)axis_id) {
    case IMU_SENSOR_AXIS_PX: out[0] =  1.0f; break;
    case IMU_SENSOR_AXIS_NX: out[0] = -1.0f; break;
    case IMU_SENSOR_AXIS_PY: out[1] =  1.0f; break;
    case IMU_SENSOR_AXIS_NY: out[1] = -1.0f; break;
    case IMU_SENSOR_AXIS_PZ: out[2] =  1.0f; break;
    case IMU_SENSOR_AXIS_NZ: out[2] = -1.0f; break;
    default: return 0u;
    }
    return 1u;
}

const char *ImuBus_SensorAxisIdName(uint8_t axis_id)
{
    switch ((ImuSensorAxisId_t)axis_id) {
    case IMU_SENSOR_AXIS_PX: return "+x";
    case IMU_SENSOR_AXIS_NX: return "-x";
    case IMU_SENSOR_AXIS_PY: return "+y";
    case IMU_SENSOR_AXIS_NY: return "-y";
    case IMU_SENSOR_AXIS_PZ: return "+z";
    case IMU_SENSOR_AXIS_NZ: return "-z";
    default: return "?";
    }
}

uint8_t ImuBus_ParseSensorAxisToken(const char *tok, uint8_t *axis_id_out)
{
    char c0;
    char c1;
    int neg = 0;

    if (tok == NULL || tok[0] == '\0' || axis_id_out == NULL) {
        return 0u;
    }
    c0 = (char)tok[0];
    c1 = (char)tok[1];
    if (c0 == '+' || c0 == '-') {
        neg = (c0 == '-') ? 1 : 0;
        c0 = c1;
    }
    if (c0 >= 'A' && c0 <= 'Z') {
        c0 = (char)(c0 + ('a' - 'A'));
    }
    switch (c0) {
    case 'x':
        *axis_id_out = (uint8_t)(neg ? IMU_SENSOR_AXIS_NX : IMU_SENSOR_AXIS_PX);
        return 1u;
    case 'y':
        *axis_id_out = (uint8_t)(neg ? IMU_SENSOR_AXIS_NY : IMU_SENSOR_AXIS_PY);
        return 1u;
    case 'z':
        *axis_id_out = (uint8_t)(neg ? IMU_SENSOR_AXIS_NZ : IMU_SENSOR_AXIS_PZ);
        return 1u;
    default:
        return 0u;
    }
}

uint8_t ImuBus_GetJointParentAxisUnit(uint8_t joint, float out[3])
{
    if (joint >= (uint8_t)IMU_JOINT_COUNT || out == NULL) {
        return 0u;
    }
    const ImuJointCalib_t *c = &s_joint_calibs[joint];
    if (c->axis_valid == 0u) {
        return 0u;
    }
    return ImuBus_SensorAxisIdToUnit(c->parent_axis_id, out);
}

uint8_t ImuBus_GetJointChildAxisUnit(uint8_t joint, float out[3])
{
    if (joint >= (uint8_t)IMU_JOINT_COUNT || out == NULL) {
        return 0u;
    }
    const ImuJointCalib_t *c = &s_joint_calibs[joint];
    if (c->axis_valid == 0u) {
        return 0u;
    }
    return ImuBus_SensorAxisIdToUnit(c->child_axis_id, out);
}

uint8_t ImuBus_SetJointSensorAxes(uint8_t joint, uint8_t parent_axis_id, uint8_t child_axis_id)
{
    if (joint >= (uint8_t)IMU_JOINT_COUNT) {
        return 0u;
    }
    if (!ImuBus_SensorAxisIdIsValid(parent_axis_id) ||
        !ImuBus_SensorAxisIdIsValid(child_axis_id)) {
        return 0u;
    }
    s_joint_calibs[joint].parent_axis_id = parent_axis_id;
    s_joint_calibs[joint].child_axis_id = child_axis_id;
    s_joint_calibs[joint].axis_valid = 1u;
    s_joint_calibs[joint].zero_valid = 0u;
    s_joint_calibs[joint].zero_offset_deg = 0.0f;
    imu_joint_sync_child_axis_vec(&s_joint_calibs[joint]);
    return imu_joint_calib_valid(&s_joint_calibs[joint]);
}

static uint8_t imu_get_acc_fresh(uint8_t ch,
                                 uint32_t now_ms,
                                 uint32_t stale_ms,
                                 const ImuWitData **imu_out,
                                 uint32_t *ts_out)
{
    const ImuWitData *imu = ImuBus_GetImu(ch);
    uint32_t age_ms = 0u;

    if (imu == NULL || imu->ts_acc_ms == 0u) {
        return 0u;
    }
    age_ms = (now_ms >= imu->ts_acc_ms) ? (now_ms - imu->ts_acc_ms) : 0u;
    if (age_ms > stale_ms) {
        return 0u;
    }
    if (imu_out != NULL) {
        *imu_out = imu;
    }
    if (ts_out != NULL) {
        *ts_out = imu->ts_acc_ms;
    }
    return 1u;
}

static uint8_t imu_get_gyro_still(const ImuWitData *imu, uint32_t now_ms, uint32_t stale_ms)
{
    if (imu == NULL || imu->ts_gyro_ms == 0u) {
        return 0u;
    }
    uint32_t age_ms = (now_ms >= imu->ts_gyro_ms) ? (now_ms - imu->ts_gyro_ms) : 0u;
    if (age_ms > stale_ms) {
        return 0u;
    }
    float w = imu_g_vec_norm(imu->gyro_dps);
    return (w <= IMU_GRAVITY_ZERO_GYRO_TOL_DPS) ? 1u : 0u;
}

static uint8_t imu_get_joint_gravity_raw(uint8_t joint,
                                         uint32_t now_ms,
                                         uint32_t stale_ms,
                                         uint8_t require_still,
                                         float *raw_deg)
{
    const ImuJointCalib_t *c;
    const ImuWitData *parent = NULL;
    const ImuWitData *child = NULL;
    float np[3];
    float nc[3];
    float gp[3];
    float gc[3];
    float gp_perp[3];
    float gc_perp[3];
    float e1p[3], e2p[3], e1c[3], e2c[3];

    if (raw_deg == NULL || joint >= (uint8_t)IMU_JOINT_COUNT) {
        return 0u;
    }
    c = &s_joint_calibs[joint];
    if (c->axis_valid == 0u) {
        return 0u;
    }
    if (!ImuBus_SensorAxisIdToUnit(c->parent_axis_id, np) ||
        !ImuBus_SensorAxisIdToUnit(c->child_axis_id, nc)) {
        return 0u;
    }
    if (!imu_get_acc_fresh(c->parent_ch, now_ms, stale_ms, &parent, NULL) ||
        !imu_get_acc_fresh(c->child_ch, now_ms, stale_ms, &child, NULL)) {
        return 0u;
    }

    {
        float ap_norm = imu_g_vec_norm(parent->acc_g);
        float ac_norm = imu_g_vec_norm(child->acc_g);
        if (ap_norm < 0.05f || ac_norm < 0.05f) {
            return 0u;
        }
        gp[0] = parent->acc_g[0] / ap_norm;
        gp[1] = parent->acc_g[1] / ap_norm;
        gp[2] = parent->acc_g[2] / ap_norm;
        gc[0] = child->acc_g[0] / ac_norm;
        gc[1] = child->acc_g[1] / ac_norm;
        gc[2] = child->acc_g[2] / ac_norm;

        if (require_still != 0u) {
            if (fabsf(ap_norm - 1.0f) > IMU_GRAVITY_ZERO_ACC_TOL_G ||
                fabsf(ac_norm - 1.0f) > IMU_GRAVITY_ZERO_ACC_TOL_G) {
                return 0u;
            }
            if (!imu_get_gyro_still(parent, now_ms, stale_ms) ||
                !imu_get_gyro_still(child, now_ms, stale_ms)) {
                return 0u;
            }
        }
    }

    {
        float d = imu_g_vec_dot(gp, np);
        gp_perp[0] = gp[0] - d * np[0];
        gp_perp[1] = gp[1] - d * np[1];
        gp_perp[2] = gp[2] - d * np[2];
    }
    {
        float d = imu_g_vec_dot(gc, nc);
        gc_perp[0] = gc[0] - d * nc[0];
        gc_perp[1] = gc[1] - d * nc[1];
        gc_perp[2] = gc[2] - d * nc[2];
    }
    if (imu_g_vec_norm(gp_perp) < IMU_GRAVITY_PERP_MIN ||
        imu_g_vec_norm(gc_perp) < IMU_GRAVITY_PERP_MIN) {
        return 0u;
    }
    if (!imu_g_build_plane_basis(np, e1p, e2p) ||
        !imu_g_build_plane_basis(nc, e1c, e2c)) {
        return 0u;
    }

    {
        float alpha_p = atan2f(imu_g_vec_dot(gp_perp, e2p), imu_g_vec_dot(gp_perp, e1p));
        float alpha_c = atan2f(imu_g_vec_dot(gc_perp, e2c), imu_g_vec_dot(gc_perp, e1c));
        *raw_deg = imu_wrap_diff_deg((alpha_c - alpha_p) * (180.0f / 3.1415926f));
    }
    return 1u;
}

#if IMU_AXIS_CAL_ENABLE

static uint8_t imu_get_relative_quat(uint8_t parent_ch, uint8_t child_ch, ImuQuat_t *out)
{
    ImuQuat_t parent;
    ImuQuat_t child;
    if (out == NULL ||
        !ImuBus_GetQuat(parent_ch, &parent, NULL) ||
        !ImuBus_GetQuat(child_ch, &child, NULL)) {
        return 0u;
    }
    *out = imu_quat_mul(imu_quat_conj(parent), child);
    return 1u;
}

static float imu_quat_dot(const ImuQuat_t *a, const ImuQuat_t *b)
{
    if (a == NULL || b == NULL) {
        return 0.0f;
    }
    return a->q[0] * b->q[0] +
           a->q[1] * b->q[1] +
           a->q[2] * b->q[2] +
           a->q[3] * b->q[3];
}

#endif /* IMU_AXIS_CAL_ENABLE */

/* 内部：切换当前活动通道（重置解析器并设置 4051 选通信号） */
static void ImuBus_SetActiveChannel(uint8_t ch)
{
    ch %= IMU_MUX_CH_NUM;
    s_active_ch = ch;

    /* 切换通道时，为避免半帧数据干扰，重置 parser 状态 */
    WitParser_Init(&s_wit_parser);
    memset(&s_imu_cur, 0, sizeof(s_imu_cur));

    /* 真正切换 74HC4051 选通信号 */
    ImuMux_Select(ch);
}

/* 内部：选中某路并开始本窗口采集（等待 51/52/53/59，或超时后由 Service 切下一路） */
static void ImuBus_StartSingleShot(uint8_t ch, uint32_t now_ms)
{
    ch %= IMU_USED_CH_NUM;

    /* 1) 先进入 WAITING，再切通道，避免通道切换过渡期按旧状态写错槽位 */
    s_poll_cur_ch = ch;
    s_poll_seen_51 = 0;
    s_poll_seen_52 = 0;
    s_poll_seen_53 = 0;
    s_poll_seen_59 = 0;
    s_poll_trio_ready = 0;
    s_poll_settle_until_ms = now_ms + IMU_MUX_SETTLE_MS;
    s_poll_deadline_ms = s_poll_settle_until_ms + IMU_POLL_TRIO_TIMEOUT_MS;
    s_poll_state = IMU_POLL_STATE_WAITING;

    /* 2) 切换 4051 到这一通道（切换会重置 parser 与 s_imu_cur） */
    ImuBus_SetActiveChannel(ch);

    /* 3) 丢弃通道切换瞬间的半帧/残帧，再重新开始解析本通道响应。 */
    if (IMU_MUX_SETTLE_MS != 0u) {
        HAL_Delay(IMU_MUX_SETTLE_MS);
        WitParser_Init(&s_wit_parser);
        memset(&s_imu_cur, 0, sizeof(s_imu_cur));
    }
    s_poll_settle_until_ms = 0u;

    /* 4. 可选：发单次读命令（TX 未接传感器时无影响；持续发流仍靠监听窗口内帧） */
    if (s_imu_huart != NULL) {
        (void)HAL_UART_Transmit(s_imu_huart,
                                (uint8_t *)IMU_CMD_SINGLE_SHOT,
                                sizeof(IMU_CMD_SINGLE_SHOT),
                                10);
    }
}

void ImuBus_Init(UART_HandleTypeDef *huart)
{
    s_imu_huart = huart;

    /* 初始化两块 4051，默认通道 0 */
    ImuMux_Init();

#if IMU_WT901_RSW_INIT || IMU_WT901_RRATE_SINGLE_INIT
    /* 逐路写配置寄存器：TX 与各传感器单独接线，仅当前选通这一路能收到 */
    if (s_imu_huart != NULL) {
        for (uint8_t ch = 0u; ch < IMU_USED_CH_NUM; ch++) {
            ImuBus_SetActiveChannel(ch);
#if IMU_WT901_RSW_INIT
            /* 显式启用 0x59 所属的四元数输出位，避免仅部分传感器有 quat 输出。 */
            (void)HAL_UART_Transmit(s_imu_huart,
                                    (uint8_t *)IMU_CMD_WT901_UNLOCK,
                                    sizeof(IMU_CMD_WT901_UNLOCK),
                                    50);
            HAL_Delay(IMU_WT901_CFG_CMD_GAP_MS);
            (void)HAL_UART_Transmit(s_imu_huart,
                                    (uint8_t *)IMU_CMD_WT901_RSW_SET,
                                    sizeof(IMU_CMD_WT901_RSW_SET),
                                    50);
            HAL_Delay(IMU_WT901_CFG_CMD_GAP_MS);
            (void)HAL_UART_Transmit(s_imu_huart,
                                    (uint8_t *)IMU_CMD_WT901_SAVE,
                                    sizeof(IMU_CMD_WT901_SAVE),
                                    50);
            HAL_Delay(IMU_WT901_CFG_CMD_GAP_MS);
#endif
#if IMU_WT901_RRATE_SINGLE_INIT
            (void)HAL_UART_Transmit(s_imu_huart,
                                    (uint8_t *)IMU_CMD_WT901_RRATE_SINGLE,
                                    sizeof(IMU_CMD_WT901_RRATE_SINGLE),
                                    50);
            HAL_Delay(IMU_RRATE_WRITE_POST_MS);
#endif
        }
        /* 统一回到通道 0，并清解析器，避免上电配置阶段的字节污染姿态解析 */
        ImuBus_SetActiveChannel(0);
    }
#endif

    /* 初始化解析器和数据结构 */
    WitParser_Init(&s_wit_parser);
    memset(&s_imu_cur, 0, sizeof(s_imu_cur));
    memset(g_imu_all,  0, sizeof(g_imu_all));
    ImuBus_ResetJointCalibsDefault();
    s_joint_calibs_loaded = AppConfig_LoadJointCalibs(s_joint_calibs);
    if (s_joint_calibs_loaded != 0u) {
        for (uint8_t i = 0u; i < (uint8_t)IMU_JOINT_COUNT; i++) {
            if (!imu_joint_calib_valid(&s_joint_calibs[i])) {
                ImuBus_ResetJointCalibsDefault();
                break;
            }
            (void)imu_axis_normalize(s_joint_calibs[i].axis);
        }
    }

    s_active_ch      = 0;
    s_poll_state     = IMU_POLL_STATE_IDLE;
    s_poll_next_ch   = 0;
    s_poll_cur_ch    = 0;
    s_poll_last_ms   = 0;
    s_poll_settle_until_ms = 0;
    s_raw_0x55_cnt   = 0u;
    memset(s_timeout_cnt, 0, sizeof(s_timeout_cnt));

#if IMU_STREAM_LOG
    memset(s_h_last_commit_ms, 0, sizeof(s_h_last_commit_ms));
    memset(s_h_ever_commit, 0, sizeof(s_h_ever_commit));
    memset(s_h_stale_active, 0, sizeof(s_h_stale_active));
    memset(s_h_last_warn_ms, 0, sizeof(s_h_last_warn_ms));
    s_h_t0_ms = HAL_GetTick();
#endif
}

void ImuBus_OnRxByte(uint8_t byte)
{
    /* 调试用途：记录最近收到的原始字节流 */
    uint32_t idx = s_raw_total & (IMU_RAW_BUF_LEN - 1u);
    s_raw_buf[idx] = byte;
    s_raw_total++;

    /* 原始数据统计：0x55 为 WIT 帧头，有则说明传感器数据已到达 */
    if (byte == 0x55u) {
        s_raw_0x55_cnt++;
    }

    if (s_poll_state == IMU_POLL_STATE_WAITING &&
        s_poll_settle_until_ms != 0u &&
        (int32_t)(HAL_GetTick() - s_poll_settle_until_ms) < 0) {
        WitParser_Init(&s_wit_parser);
        memset(&s_imu_cur, 0, sizeof(s_imu_cur));
        return;
    }

    /* 把字节送入 WIT 协议解析器 */
    WitFrame frame;
    if (WitParser_Push(&s_wit_parser, byte, &frame)) {
        uint32_t now = HAL_GetTick();
        ImuWit_UpdateFromFrame(&s_imu_cur, &frame, now);

        if (((frame.type < 0x51u || frame.type > 0x53u) && frame.type != 0x59u) ||
            s_active_ch >= IMU_MUX_CH_NUM) {
            /* 其它类型帧只更新 s_imu_cur，不写 g_imu_all */
        } else if (s_poll_state == IMU_POLL_STATE_WAITING && s_active_ch == s_poll_cur_ch) {
            if (frame.type == 0x51u) {
                s_poll_seen_51 = 1u;
            } else if (frame.type == 0x52u) {
                s_poll_seen_52 = 1u;
            } else if (frame.type == 0x53u) {
                s_poll_seen_53 = 1u;
            } else {
                s_poll_seen_59 = 1u;
            }

            /* 同一窗口收齐 51/52/53/59 后才提交，避免残帧或单帧 59 污染槽位。 */
            if (s_poll_seen_51 && s_poll_seen_52 && s_poll_seen_53 && s_poll_seen_59) {
                g_imu_all[s_poll_cur_ch] = s_imu_cur;
#if IMU_STREAM_LOG
                imu_h_mark_commit(s_poll_cur_ch, now);
#endif
                s_poll_trio_ready = 1u;
            }
        }
    }
}

void ImuBus_Service(uint32_t now_ms)
{
    switch (s_poll_state) {

    case IMU_POLL_STATE_IDLE:
        /* 到了下一个轮询周期，切换到下一路并开始本窗口（收齐 51/52/53/59） */
        if ((uint32_t)(now_ms - s_poll_last_ms) >= IMU_POLL_INTERVAL_MS) {
            uint8_t ch = s_poll_next_ch;

            s_poll_next_ch = (uint8_t)((s_poll_next_ch + 1u) % IMU_USED_CH_NUM);
            s_poll_last_ms = now_ms;

            ImuBus_StartSingleShot(ch, now_ms);
        }
        break;

    case IMU_POLL_STATE_WAITING:
        if (s_poll_trio_ready) {
            s_poll_trio_ready = 0;
            s_poll_state = IMU_POLL_STATE_IDLE;
        } else if ((int32_t)(now_ms - s_poll_deadline_ms) >= 0) {
            if (s_poll_cur_ch < IMU_MUX_CH_NUM) {
                s_timeout_cnt[s_poll_cur_ch]++;
            }
            s_poll_state = IMU_POLL_STATE_IDLE;
            s_poll_settle_until_ms = 0u;
        }
        break;

    default:
        s_poll_state = IMU_POLL_STATE_IDLE;
        break;
    }
}

const ImuWitData *ImuBus_GetImu(uint8_t ch)
{
    if (ch >= IMU_USED_CH_NUM) {
        return NULL;
    }
    return &g_imu_all[ch];
}

uint8_t ImuBus_GetUsedChannelNum(void)
{
    return (uint8_t)IMU_USED_CH_NUM;
}

uint8_t ImuBus_GetSensorPortCount(void)
{
    return (uint8_t)IMU_SENSOR_PORT_COUNT;
}

uint8_t ImuBus_GetQuat(uint8_t ch, ImuQuat_t *out, uint32_t *ts_ms)
{
    const ImuWitData *imu = ImuBus_GetImu(ch);
    if (imu == NULL || imu->ts_quat_ms == 0u) {
        return 0u;
    }
    if (out != NULL) {
        for (uint8_t i = 0u; i < 4u; i++) {
            out->q[i] = imu->quat[i];
        }
        if (!imu_quat_normalize(out)) {
            return 0u;
        }
    }
    if (ts_ms != NULL) {
        *ts_ms = imu->ts_quat_ms;
    }
    return 1u;
}

void ImuBus_SetPrintView(uint8_t view)
{
    if (view <= (uint8_t)IMU_PRINT_VIEW_ANGLE) {
        s_print_view = view;
    }
}

uint8_t ImuBus_GetPrintView(void)
{
    return s_print_view;
}

uint8_t ImuBus_QuatIsFresh(uint8_t ch, uint32_t now_ms, uint32_t stale_ms)
{
    uint32_t ts = 0u;
    if (!ImuBus_GetQuat(ch, NULL, &ts)) {
        return 0u;
    }
    if (now_ms < ts) {
        return 1u;
    }
    return ((now_ms - ts) <= stale_ms) ? 1u : 0u;
}

uint8_t ImuBus_GetJointCalib(uint8_t joint, ImuJointCalib_t *out)
{
    if (joint >= (uint8_t)IMU_JOINT_COUNT || out == NULL) {
        return 0u;
    }
    *out = s_joint_calibs[joint];
    return 1u;
}

uint8_t ImuBus_SetJointCalib(uint8_t joint, const ImuJointCalib_t *calib)
{
    if (joint >= (uint8_t)IMU_JOINT_COUNT || calib == NULL ||
        !imu_joint_calib_valid(calib)) {
        return 0u;
    }
    s_joint_calibs[joint] = *calib;
    (void)imu_axis_normalize(s_joint_calibs[joint].axis);
    if (s_joint_calibs[joint].axis_valid != 0u) {
        imu_joint_sync_child_axis_vec(&s_joint_calibs[joint]);
    }
    return 1u;
}

uint8_t ImuBus_DiagnoseJointZero(uint8_t joint, uint32_t now_ms, ImuJointZeroDiag_t *diag_out)
{
    if (diag_out == NULL) {
        return 0u;
    }

    memset(diag_out, 0, sizeof(*diag_out));
    diag_out->stale_ms = (uint32_t)IMU_GRAVITY_ZERO_STALE_MS;

    if (joint >= (uint8_t)IMU_JOINT_COUNT) {
        diag_out->fail_mask |= IMU_ZERO_DIAG_BAD_JOINT;
        return 0u;
    }

    {
        const ImuJointCalib_t *c = &s_joint_calibs[joint];
        const ImuWitData *parent = NULL;
        const ImuWitData *child = NULL;
        float np[3] = {0.0f, 0.0f, 0.0f};
        float nc[3] = {0.0f, 0.0f, 0.0f};
        float gp[3] = {0.0f, 0.0f, 0.0f};
        float gc[3] = {0.0f, 0.0f, 0.0f};
        float gp_perp[3] = {0.0f, 0.0f, 0.0f};
        float gc_perp[3] = {0.0f, 0.0f, 0.0f};
        uint8_t axis_unit_ok = 1u;

        diag_out->parent_ch = c->parent_ch;
        diag_out->child_ch = c->child_ch;

        if (c->axis_valid == 0u) {
            diag_out->fail_mask |= IMU_ZERO_DIAG_AXIS_NOT_SET;
        }
        if (!ImuBus_SensorAxisIdToUnit(c->parent_axis_id, np) ||
            !ImuBus_SensorAxisIdToUnit(c->child_axis_id, nc)) {
            diag_out->fail_mask |= IMU_ZERO_DIAG_AXIS_ID_INVALID;
            axis_unit_ok = 0u;
        }

        parent = ImuBus_GetImu(c->parent_ch);
        child = ImuBus_GetImu(c->child_ch);

        if (parent == NULL || parent->ts_acc_ms == 0u) {
            diag_out->fail_mask |= IMU_ZERO_DIAG_PARENT_ACC_MISS;
        } else {
            diag_out->parent_acc_age_ms =
                (now_ms >= parent->ts_acc_ms) ? (now_ms - parent->ts_acc_ms) : 0u;
            if (diag_out->parent_acc_age_ms > diag_out->stale_ms) {
                diag_out->fail_mask |= IMU_ZERO_DIAG_PARENT_ACC_STALE;
            }
            diag_out->parent_acc_norm_g = imu_g_vec_norm(parent->acc_g);
            if (diag_out->parent_acc_norm_g < 0.05f ||
                fabsf(diag_out->parent_acc_norm_g - 1.0f) > IMU_GRAVITY_ZERO_ACC_TOL_G) {
                diag_out->fail_mask |= IMU_ZERO_DIAG_PARENT_ACC_NORM;
            }
        }

        if (child == NULL || child->ts_acc_ms == 0u) {
            diag_out->fail_mask |= IMU_ZERO_DIAG_CHILD_ACC_MISS;
        } else {
            diag_out->child_acc_age_ms =
                (now_ms >= child->ts_acc_ms) ? (now_ms - child->ts_acc_ms) : 0u;
            if (diag_out->child_acc_age_ms > diag_out->stale_ms) {
                diag_out->fail_mask |= IMU_ZERO_DIAG_CHILD_ACC_STALE;
            }
            diag_out->child_acc_norm_g = imu_g_vec_norm(child->acc_g);
            if (diag_out->child_acc_norm_g < 0.05f ||
                fabsf(diag_out->child_acc_norm_g - 1.0f) > IMU_GRAVITY_ZERO_ACC_TOL_G) {
                diag_out->fail_mask |= IMU_ZERO_DIAG_CHILD_ACC_NORM;
            }
        }

        if (parent == NULL || parent->ts_gyro_ms == 0u) {
            diag_out->fail_mask |= IMU_ZERO_DIAG_PARENT_GYRO_MISS;
        } else {
            diag_out->parent_gyro_age_ms =
                (now_ms >= parent->ts_gyro_ms) ? (now_ms - parent->ts_gyro_ms) : 0u;
            if (diag_out->parent_gyro_age_ms > diag_out->stale_ms) {
                diag_out->fail_mask |= IMU_ZERO_DIAG_PARENT_GYRO_STALE;
            }
            diag_out->parent_gyro_norm_dps = imu_g_vec_norm(parent->gyro_dps);
            if (diag_out->parent_gyro_norm_dps > IMU_GRAVITY_ZERO_GYRO_TOL_DPS) {
                diag_out->fail_mask |= IMU_ZERO_DIAG_PARENT_GYRO_MOVE;
            }
        }

        if (child == NULL || child->ts_gyro_ms == 0u) {
            diag_out->fail_mask |= IMU_ZERO_DIAG_CHILD_GYRO_MISS;
        } else {
            diag_out->child_gyro_age_ms =
                (now_ms >= child->ts_gyro_ms) ? (now_ms - child->ts_gyro_ms) : 0u;
            if (diag_out->child_gyro_age_ms > diag_out->stale_ms) {
                diag_out->fail_mask |= IMU_ZERO_DIAG_CHILD_GYRO_STALE;
            }
            diag_out->child_gyro_norm_dps = imu_g_vec_norm(child->gyro_dps);
            if (diag_out->child_gyro_norm_dps > IMU_GRAVITY_ZERO_GYRO_TOL_DPS) {
                diag_out->fail_mask |= IMU_ZERO_DIAG_CHILD_GYRO_MOVE;
            }
        }

        if (axis_unit_ok != 0u &&
            parent != NULL && child != NULL &&
            parent->ts_acc_ms != 0u && child->ts_acc_ms != 0u &&
            diag_out->parent_acc_norm_g >= 0.05f && diag_out->child_acc_norm_g >= 0.05f) {
            float d;
            float e1p[3], e2p[3], e1c[3], e2c[3];

            gp[0] = parent->acc_g[0] / diag_out->parent_acc_norm_g;
            gp[1] = parent->acc_g[1] / diag_out->parent_acc_norm_g;
            gp[2] = parent->acc_g[2] / diag_out->parent_acc_norm_g;
            gc[0] = child->acc_g[0] / diag_out->child_acc_norm_g;
            gc[1] = child->acc_g[1] / diag_out->child_acc_norm_g;
            gc[2] = child->acc_g[2] / diag_out->child_acc_norm_g;

            d = imu_g_vec_dot(gp, np);
            gp_perp[0] = gp[0] - d * np[0];
            gp_perp[1] = gp[1] - d * np[1];
            gp_perp[2] = gp[2] - d * np[2];

            d = imu_g_vec_dot(gc, nc);
            gc_perp[0] = gc[0] - d * nc[0];
            gc_perp[1] = gc[1] - d * nc[1];
            gc_perp[2] = gc[2] - d * nc[2];

            diag_out->parent_perp_norm = imu_g_vec_norm(gp_perp);
            diag_out->child_perp_norm = imu_g_vec_norm(gc_perp);

            if (diag_out->parent_perp_norm < IMU_GRAVITY_PERP_MIN) {
                diag_out->fail_mask |= IMU_ZERO_DIAG_PARENT_PERP_SMALL;
            }
            if (diag_out->child_perp_norm < IMU_GRAVITY_PERP_MIN) {
                diag_out->fail_mask |= IMU_ZERO_DIAG_CHILD_PERP_SMALL;
            }

            if ((diag_out->fail_mask & (IMU_ZERO_DIAG_PARENT_PERP_SMALL | IMU_ZERO_DIAG_CHILD_PERP_SMALL)) == 0u) {
                if (!imu_g_build_plane_basis(np, e1p, e2p) ||
                    !imu_g_build_plane_basis(nc, e1c, e2c)) {
                    diag_out->fail_mask |= IMU_ZERO_DIAG_BASIS_FAIL;
                } else {
                    float alpha_p = atan2f(imu_g_vec_dot(gp_perp, e2p), imu_g_vec_dot(gp_perp, e1p));
                    float alpha_c = atan2f(imu_g_vec_dot(gc_perp, e2c), imu_g_vec_dot(gc_perp, e1c));
                    diag_out->raw_deg = imu_wrap_diff_deg((alpha_c - alpha_p) * (180.0f / 3.1415926f));
                }
            }
        }
    }

    return (diag_out->fail_mask == IMU_ZERO_DIAG_NONE) ? 1u : 0u;
}

uint8_t ImuBus_CaptureJointZero(uint8_t joint, ImuJointCalib_t *out)
{
    uint32_t now_ms = HAL_GetTick();
    ImuJointZeroDiag_t diag;

    if (joint >= (uint8_t)IMU_JOINT_COUNT) {
        return 0u;
    }
    if (!ImuBus_DiagnoseJointZero(joint, now_ms, &diag)) {
        return 0u;
    }

    ImuJointCalib_t c = s_joint_calibs[joint];
    c.zero_offset_deg = imu_wrap_diff_deg(-diag.raw_deg);
    c.zero_valid = 1u;
    imu_quat_identity(&c.q_rel_zero);
    s_joint_calibs[joint] = c;
    if (out != NULL) {
        *out = c;
    }
    return 1u;
}

#if IMU_AXIS_CAL_ENABLE

static uint8_t imu_get_joint_rel(uint8_t joint, uint32_t now_ms, uint32_t stale_ms, ImuQuat_t *rel_out)
{
    if (joint >= (uint8_t)IMU_JOINT_COUNT || rel_out == NULL) {
        return 0u;
    }
    const ImuJointCalib_t *c = &s_joint_calibs[joint];
    if (c->zero_valid == 0u ||
        !ImuBus_QuatIsFresh(c->parent_ch, now_ms, stale_ms) ||
        !ImuBus_QuatIsFresh(c->child_ch, now_ms, stale_ms)) {
        return 0u;
    }
    ImuQuat_t rel;
    if (!imu_get_relative_quat(c->parent_ch, c->child_ch, &rel)) {
        return 0u;
    }
    *rel_out = rel;
    return 1u;
}

static void imu_quat_canonicalize(ImuQuat_t *q)
{
    if (q != NULL && q->q[0] < 0.0f) {
        q->q[0] = -q->q[0];
        q->q[1] = -q->q[1];
        q->q[2] = -q->q[2];
        q->q[3] = -q->q[3];
    }
}

static float imu_vec3_norm(const float v[3])
{
    return sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

static void imu_vec3_normalize(float v[3])
{
    float n = imu_vec3_norm(v);
    if (n > 0.0001f) {
        float inv = 1.0f / n;
        v[0] *= inv;
        v[1] *= inv;
        v[2] *= inv;
    }
}

static float imu_vec3_dot(const float a[3], const float b[3])
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

uint8_t ImuBus_AxisCalBegin(uint8_t joint, uint8_t max_samples)
{
    if (joint >= (uint8_t)IMU_JOINT_COUNT) {
        return 0u;
    }
    if (max_samples == 0u || max_samples > IMU_AXIS_CAL_MAX_SAMPLES) {
        max_samples = IMU_AXIS_CAL_MAX_SAMPLES;
    }
    memset(&s_axis_cal, 0, sizeof(s_axis_cal));
    s_axis_cal.active      = 1u;
    s_axis_cal.joint       = joint;
    s_axis_cal.max_samples = max_samples;
    if (!ProtoMotor_MasterAxisCalBegin(joint, max_samples)) {
        memset(&s_axis_cal, 0, sizeof(s_axis_cal));
        return 0u;
    }
    return 1u;
}

void ImuBus_AxisCalAbort(void)
{
    memset(&s_axis_cal, 0, sizeof(s_axis_cal));
}

uint8_t ImuBus_AxisCalIsActive(void)
{
    return s_axis_cal.active;
}

uint8_t ImuBus_AxisCalGetCount(void)
{
    return s_axis_cal.count;
}

uint8_t ImuBus_AxisCalGetMaxSamples(void)
{
    return s_axis_cal.max_samples;
}

uint8_t ImuBus_AxisCalGetJoint(void)
{
    return s_axis_cal.joint;
}

typedef struct {
    uint16_t n_dir;
    uint16_t n_pair;
    float    pair_med_deg;
    float    pair_p90_deg;
    float    pair_mean_deg;
    float    pair_max_deg;
    uint8_t  agree10_pct;
    uint16_t cluster12_count;
    uint8_t  cluster12_pct;
} imu_axis_pair_eval_t;

typedef struct {
    uint8_t valid;
    uint16_t start;
    uint16_t n_win;
    uint16_t n_cluster;
    uint16_t pair_idx[IMU_AXIS_CAL_FINAL_WINDOW_DIRS];
    float mid_lo;
    float mid_hi;
    float med_deg;
    float p90_deg;
    float c_med_deg;
    float c_p90_deg;
    float weight;
    float axis[3];
} imu_axis_window_fit_t;

typedef struct {
    uint8_t valid;
    uint8_t selected_count;
    uint16_t n_dir;
    float axis[3];
    float avg_weight;
    float spread_med_deg;
    float spread_max_deg;
    uint8_t quality_grade;
    imu_axis_window_fit_t selected[IMU_AXIS_CAL_FINAL_SELECT_WINDOWS];
} imu_axis_final_fit_t;

static imu_axis_final_fit_t s_axis_cal_final_fit_last;

enum {
    IMU_AXIS_QUALITY_BAD = 0u,
    IMU_AXIS_QUALITY_WARN = 1u,
    IMU_AXIS_QUALITY_GOOD = 2u
};

static const char *imu_axis_quality_name(uint8_t q)
{
    if (q == IMU_AXIS_QUALITY_GOOD) {
        return "GOOD";
    }
    if (q == IMU_AXIS_QUALITY_WARN) {
        return "WARN";
    }
    return "BAD";
}

static float imu_axis_dir_angle_deg(const float a[3], const float b[3])
{
    float dot = imu_vec3_dot(a, b);
    if (dot < 0.0f) {
        dot = -dot;
    }
    if (dot > 1.0f) {
        dot = 1.0f;
    }
    return acosf(dot) * (180.0f / 3.1415926f);
}

static uint8_t imu_axis_fit_axis_indexed(float dirs[][3],
                                         const uint16_t *indices,
                                         uint16_t n_dir,
                                         float axis_out[3])
{
    if (dirs == NULL || indices == NULL || axis_out == NULL || n_dir < 2u) {
        return 0u;
    }

    float m[3][3] = {{0}};
    for (uint16_t k = 0u; k < n_dir; k++) {
        const float *v = dirs[indices[k]];
        m[0][0] += v[0] * v[0];
        m[0][1] += v[0] * v[1];
        m[0][2] += v[0] * v[2];
        m[1][0] += v[1] * v[0];
        m[1][1] += v[1] * v[1];
        m[1][2] += v[1] * v[2];
        m[2][0] += v[2] * v[0];
        m[2][1] += v[2] * v[1];
        m[2][2] += v[2] * v[2];
    }

    uint8_t seed = 0u;
    float dmax = m[0][0];
    if (m[1][1] > dmax) {
        seed = 1u;
        dmax = m[1][1];
    }
    if (m[2][2] > dmax) {
        seed = 2u;
    }

    float v[3] = {0.0f, 0.0f, 0.0f};
    v[seed] = 1.0f;
    for (uint8_t it = 0u; it < 12u; it++) {
        float w[3];
        w[0] = m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2];
        w[1] = m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2];
        w[2] = m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2];
        if (imu_vec3_norm(w) < 0.0001f) {
            return 0u;
        }
        imu_vec3_normalize(w);
        v[0] = w[0];
        v[1] = w[1];
        v[2] = w[2];
    }
    axis_out[0] = v[0];
    axis_out[1] = v[1];
    axis_out[2] = v[2];
    return 1u;
}

static uint16_t imu_axis_build_cluster_indices(float dirs[][3],
                                               const uint16_t *indices,
                                               uint16_t n_dir,
                                               float cluster_deg,
                                               uint16_t cluster_indices[IMU_AXIS_CAL_MAX_PAIR_DIRS])
{
    if (dirs == NULL || indices == NULL || cluster_indices == NULL || n_dir == 0u) {
        return 0u;
    }

    uint16_t best_center = 0u;
    uint16_t best_count = 0u;
    float best_sum = 1e9f;
    for (uint16_t a = 0u; a < n_dir; a++) {
        uint16_t count = 1u;
        float sum = 0.0f;
        const float *da = dirs[indices[a]];
        for (uint16_t b = 0u; b < n_dir; b++) {
            if (a == b) {
                continue;
            }
            float ang = imu_axis_dir_angle_deg(da, dirs[indices[b]]);
            sum += ang;
            if (ang <= cluster_deg) {
                count++;
            }
        }
        if (count > best_count || (count == best_count && sum < best_sum)) {
            best_count = count;
            best_sum = sum;
            best_center = a;
        }
    }

    uint16_t n_cluster = 0u;
    const float *center = dirs[indices[best_center]];
    for (uint16_t b = 0u; b < n_dir; b++) {
        float ang = imu_axis_dir_angle_deg(center, dirs[indices[b]]);
        if (ang <= cluster_deg) {
            cluster_indices[n_cluster++] = indices[b];
        }
    }
    return n_cluster;
}

static uint8_t imu_axis_pair_eval_indexed(float dirs[][3],
                                          const uint16_t *indices,
                                          uint16_t n_dir,
                                          imu_axis_pair_eval_t *out)
{
    if (dirs == NULL || indices == NULL || out == NULL || n_dir < 2u) {
        return 0u;
    }

    memset(out, 0, sizeof(*out));
    out->n_dir = n_dir;

    uint16_t hist[IMU_AXIS_CAL_PAIR_ANGLE_BINS];
    uint16_t neigh[IMU_AXIS_CAL_MAX_PAIR_DIRS];
    memset(hist, 0, sizeof(hist));
    memset(neigh, 0, sizeof(neigh));

    uint32_t pair_cnt = 0u;
    uint32_t agree_cnt = 0u;
    float sum = 0.0f;
    float max_v = 0.0f;

    for (uint16_t a = 0u; a + 1u < n_dir; a++) {
        const float *da = dirs[indices[a]];
        for (uint16_t b = (uint16_t)(a + 1u); b < n_dir; b++) {
            float ang = imu_axis_dir_angle_deg(da, dirs[indices[b]]);
            sum += ang;
            if (ang > max_v) {
                max_v = ang;
            }
            if (ang <= IMU_AXIS_CAL_PAIR_AGREE_DEG) {
                agree_cnt++;
            }
            if (ang <= IMU_AXIS_CAL_PAIR_CLUSTER_DEG) {
                neigh[a]++;
                neigh[b]++;
            }
            uint8_t bin = (uint8_t)(ang + 0.5f);
            if (bin >= IMU_AXIS_CAL_PAIR_ANGLE_BINS) {
                bin = (uint8_t)(IMU_AXIS_CAL_PAIR_ANGLE_BINS - 1u);
            }
            hist[bin]++;
            pair_cnt++;
        }
    }

    if (pair_cnt == 0u) {
        return 0u;
    }

    uint32_t target50 = (pair_cnt + 1u) / 2u;
    uint32_t target90 = (pair_cnt * 90u + 99u) / 100u;
    uint32_t cum = 0u;
    uint8_t med_bin = 0u;
    uint8_t p90_bin = 0u;
    uint8_t med_found = 0u;
    for (uint8_t b = 0u; b < IMU_AXIS_CAL_PAIR_ANGLE_BINS; b++) {
        cum += hist[b];
        if (med_found == 0u && cum >= target50) {
            med_bin = b;
            med_found = 1u;
        }
        if (cum >= target90) {
            p90_bin = b;
            break;
        }
    }

    uint16_t cluster_cnt = 1u;
    for (uint16_t a = 0u; a < n_dir; a++) {
        uint16_t cnt = (uint16_t)(neigh[a] + 1u);
        if (cnt > cluster_cnt) {
            cluster_cnt = cnt;
        }
    }

    out->n_pair = (pair_cnt > 0xFFFFu) ? 0xFFFFu : (uint16_t)pair_cnt;
    out->pair_mean_deg = sum / (float)pair_cnt;
    out->pair_max_deg = max_v;
    out->pair_med_deg = (float)med_bin;
    out->pair_p90_deg = (float)p90_bin;
    out->agree10_pct = (uint8_t)((agree_cnt * 100u + pair_cnt / 2u) / pair_cnt);
    out->cluster12_count = cluster_cnt;
    out->cluster12_pct = (uint8_t)(((uint32_t)cluster_cnt * 100u + (uint32_t)(n_dir / 2u)) / (uint32_t)n_dir);
    return 1u;
}

static void imu_axis_cal_sort_indices_by_mid(const float mids[],
                                             uint16_t indices[],
                                             uint16_t n)
{
    if (mids == NULL || indices == NULL || n < 2u) {
        return;
    }
    for (uint16_t i = 1u; i < n; i++) {
        uint16_t key = indices[i];
        float key_mid = mids[key];
        uint16_t j = i;
        while (j > 0u && mids[indices[j - 1u]] > key_mid) {
            indices[j] = indices[j - 1u];
            j--;
        }
        indices[j] = key;
    }
}

static uint16_t imu_axis_cal_build_fixed_window(const uint16_t sorted_indices[],
                                                uint16_t n_dir,
                                                uint8_t w,
                                                uint8_t win_count,
                                                uint16_t target_n,
                                                uint16_t out_indices[])
{
    if (sorted_indices == NULL || out_indices == NULL || n_dir == 0u || target_n == 0u || win_count == 0u) {
        return 0u;
    }

    uint16_t n_win = (n_dir < target_n) ? n_dir : target_n;
    uint16_t start = 0u;
    if (n_dir > n_win && win_count > 1u) {
        uint32_t center = ((uint32_t)w * (uint32_t)(n_dir - 1u)) / (uint32_t)(win_count - 1u);
        int32_t s = (int32_t)center - (int32_t)(n_win / 2u);
        int32_t max_start = (int32_t)(n_dir - n_win);
        if (s < 0) {
            s = 0;
        }
        if (s > max_start) {
            s = max_start;
        }
        start = (uint16_t)s;
    }

    for (uint16_t k = 0u; k < n_win; k++) {
        out_indices[k] = sorted_indices[start + k];
    }
    return n_win;
}

static uint8_t imu_axis_cal_build_pair_dirs_motor_bin(const ImuQuat_t *rels,
                                                      const float *motor_deg,
                                                      const uint8_t *motor_valid,
                                                      uint8_t n_rel,
                                                      uint8_t right_mul,
                                                      float bin_min_deg,
                                                      float bin_max_deg,
                                                      float dirs[IMU_AXIS_CAL_MAX_PAIR_DIRS][3],
                                                      uint8_t pair_i[IMU_AXIS_CAL_MAX_PAIR_DIRS],
                                                      uint8_t pair_j[IMU_AXIS_CAL_MAX_PAIR_DIRS],
                                                      uint16_t *n_dir_out)
{
    if (rels == NULL || motor_deg == NULL || motor_valid == NULL ||
        dirs == NULL || pair_i == NULL || pair_j == NULL || n_dir_out == NULL || n_rel < 2u) {
        return 0u;
    }

    uint16_t n_dir = 0u;
    for (uint8_t i = 0u; i + 1u < n_rel; i++) {
        if (motor_valid[i] == 0u) {
            continue;
        }
        ImuQuat_t prev = rels[i];
        (void)imu_quat_normalize(&prev);
        for (uint8_t j = (uint8_t)(i + 1u); j < n_rel; j++) {
            if (motor_valid[j] == 0u) {
                continue;
            }
            float delta = imu_wrap_diff_deg(motor_deg[j] - motor_deg[i]);
            if (delta < 0.0f) {
                delta = -delta;
            }
            if (delta < bin_min_deg || delta >= bin_max_deg) {
                continue;
            }

            ImuQuat_t curr = rels[j];
            (void)imu_quat_normalize(&curr);
            if (imu_quat_dot(&prev, &curr) < 0.0f) {
                curr.q[0] = -curr.q[0];
                curr.q[1] = -curr.q[1];
                curr.q[2] = -curr.q[2];
                curr.q[3] = -curr.q[3];
            }

            ImuQuat_t d = right_mul != 0u
                        ? imu_quat_mul(curr, imu_quat_conj(prev))
                        : imu_quat_mul(imu_quat_conj(prev), curr);
            imu_quat_canonicalize(&d);

            float v[3] = {d.q[1], d.q[2], d.q[3]};
            float n = imu_vec3_norm(v);
            if (n < IMU_AXIS_CAL_MIN_V_NORM) {
                continue;
            }
            v[0] /= n;
            v[1] /= n;
            v[2] /= n;
            if (n_dir > 0u && imu_vec3_dot(v, dirs[0]) < 0.0f) {
                v[0] = -v[0];
                v[1] = -v[1];
                v[2] = -v[2];
            }
            if (n_dir >= IMU_AXIS_CAL_MAX_PAIR_DIRS) {
                break;
            }
            dirs[n_dir][0] = v[0];
            dirs[n_dir][1] = v[1];
            dirs[n_dir][2] = v[2];
            pair_i[n_dir] = i;
            pair_j[n_dir] = j;
            n_dir++;
        }
        if (n_dir >= IMU_AXIS_CAL_MAX_PAIR_DIRS) {
            break;
        }
    }

    *n_dir_out = n_dir;
    return (n_dir >= IMU_AXIS_CAL_MIN_SAMPLES) ? 1u : 0u;
}

static float imu_axis_clampf(float v, float lo, float hi)
{
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

static uint8_t imu_axis_fit_axis_cov(const float m[3][3], float axis_out[3])
{
    if (m == NULL || axis_out == NULL) {
        return 0u;
    }
    uint8_t seed = 0u;
    float dmax = m[0][0];
    if (m[1][1] > dmax) {
        seed = 1u;
        dmax = m[1][1];
    }
    if (m[2][2] > dmax) {
        seed = 2u;
    }

    float v[3] = {0.0f, 0.0f, 0.0f};
    v[seed] = 1.0f;
    for (uint8_t it = 0u; it < 12u; it++) {
        float w[3];
        w[0] = m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2];
        w[1] = m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2];
        w[2] = m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2];
        if (imu_vec3_norm(w) < 0.0001f) {
            return 0u;
        }
        imu_vec3_normalize(w);
        v[0] = w[0];
        v[1] = w[1];
        v[2] = w[2];
    }
    axis_out[0] = v[0];
    axis_out[1] = v[1];
    axis_out[2] = v[2];
    return 1u;
}

static uint8_t imu_axis_window_is_better(const imu_axis_window_fit_t *a, const imu_axis_window_fit_t *b)
{
    if (a == NULL || b == NULL) {
        return 0u;
    }
    if (a->n_cluster != b->n_cluster) {
        return (a->n_cluster > b->n_cluster) ? 1u : 0u;
    }
    if (a->c_p90_deg != b->c_p90_deg) {
        return (a->c_p90_deg < b->c_p90_deg) ? 1u : 0u;
    }
    if (a->c_med_deg != b->c_med_deg) {
        return (a->c_med_deg < b->c_med_deg) ? 1u : 0u;
    }
    if (a->p90_deg != b->p90_deg) {
        return (a->p90_deg < b->p90_deg) ? 1u : 0u;
    }
    if (a->med_deg != b->med_deg) {
        return (a->med_deg < b->med_deg) ? 1u : 0u;
    }
    return (a->weight > b->weight) ? 1u : 0u;
}

static uint16_t imu_axis_window_overlap_count(const imu_axis_window_fit_t *a, const imu_axis_window_fit_t *b)
{
    if (a == NULL || b == NULL) {
        return 0u;
    }
    uint16_t overlap = 0u;
    for (uint16_t i = 0u; i < a->n_win; i++) {
        for (uint16_t j = 0u; j < b->n_win; j++) {
            if (a->pair_idx[i] == b->pair_idx[j]) {
                overlap++;
                break;
            }
        }
    }
    return overlap;
}

static void imu_axis_window_score(imu_axis_window_fit_t *w)
{
    if (w == NULL || w->n_win == 0u) {
        return;
    }
    float ratio = (float)w->n_cluster / (float)w->n_win;
    float compact = 1.0f - imu_axis_clampf(w->c_p90_deg / IMU_AXIS_CAL_FINAL_MAX_CLUSTER_P90, 0.0f, 1.0f);
    float base = 0.65f * ratio + 0.35f * compact;
    w->weight = imu_axis_clampf(base, IMU_AXIS_CAL_FINAL_WEIGHT_MIN, IMU_AXIS_CAL_FINAL_WEIGHT_MAX);
}

static uint8_t imu_axis_eval_sliding_window(const uint16_t sorted_indices[],
                                            uint16_t n_dir,
                                            uint16_t start,
                                            imu_axis_window_fit_t *out)
{
    if (sorted_indices == NULL || out == NULL || n_dir < IMU_AXIS_CAL_FINAL_WINDOW_DIRS) {
        return 0u;
    }
    uint16_t win_n = IMU_AXIS_CAL_FINAL_WINDOW_DIRS;
    if ((uint32_t)start + (uint32_t)win_n > (uint32_t)n_dir) {
        return 0u;
    }

    uint16_t win_indices[IMU_AXIS_CAL_FINAL_WINDOW_DIRS];
    for (uint16_t k = 0u; k < win_n; k++) {
        win_indices[k] = sorted_indices[start + k];
    }

    imu_axis_pair_eval_t win_eval;
    memset(&win_eval, 0, sizeof(win_eval));
    if (imu_axis_pair_eval_indexed(s_axis_cal_pair_dirs, win_indices, win_n, &win_eval) == 0u) {
        return 0u;
    }

    uint16_t n_cluster = imu_axis_build_cluster_indices(s_axis_cal_pair_dirs,
                                                        win_indices,
                                                        win_n,
                                                        IMU_AXIS_CAL_PAIR_CLUSTER_DEG,
                                                        s_axis_cal_cluster_indices);
    if (n_cluster < IMU_AXIS_CAL_FINAL_MIN_CLUSTER) {
        return 0u;
    }

    float axis[3] = {0.0f, 0.0f, 1.0f};
    if (imu_axis_fit_axis_indexed(s_axis_cal_pair_dirs, s_axis_cal_cluster_indices, n_cluster, axis) == 0u) {
        return 0u;
    }

    imu_axis_pair_eval_t clu_eval;
    memset(&clu_eval, 0, sizeof(clu_eval));
    if (imu_axis_pair_eval_indexed(s_axis_cal_pair_dirs, s_axis_cal_cluster_indices, n_cluster, &clu_eval) == 0u) {
        return 0u;
    }
    if (clu_eval.pair_p90_deg > IMU_AXIS_CAL_FINAL_MAX_CLUSTER_P90) {
        return 0u;
    }

    memset(out, 0, sizeof(*out));
    out->valid = 1u;
    out->start = start;
    out->n_win = win_n;
    out->n_cluster = n_cluster;
    out->mid_lo = s_axis_cal_pair_mid[win_indices[0]];
    out->mid_hi = s_axis_cal_pair_mid[win_indices[win_n - 1u]];
    out->med_deg = win_eval.pair_med_deg;
    out->p90_deg = win_eval.pair_p90_deg;
    out->c_med_deg = clu_eval.pair_med_deg;
    out->c_p90_deg = clu_eval.pair_p90_deg;
    out->axis[0] = axis[0];
    out->axis[1] = axis[1];
    out->axis[2] = axis[2];
    for (uint16_t k = 0u; k < win_n; k++) {
        out->pair_idx[k] = win_indices[k];
    }
    imu_axis_window_score(out);
    return 1u;
}

static void imu_axis_calc_axis_spread(imu_axis_window_fit_t selected[],
                                      uint8_t n_sel,
                                      float *med_deg,
                                      float *max_deg)
{
    if (med_deg != NULL) {
        *med_deg = 0.0f;
    }
    if (max_deg != NULL) {
        *max_deg = 0.0f;
    }
    if (selected == NULL || n_sel < 2u) {
        return;
    }

    float vals[(IMU_AXIS_CAL_FINAL_SELECT_WINDOWS * (IMU_AXIS_CAL_FINAL_SELECT_WINDOWS - 1u)) / 2u];
    uint8_t n = 0u;
    for (uint8_t i = 0u; i + 1u < n_sel; i++) {
        for (uint8_t j = (uint8_t)(i + 1u); j < n_sel; j++) {
            vals[n++] = imu_axis_dir_angle_deg(selected[i].axis, selected[j].axis);
        }
    }
    if (n == 0u) {
        return;
    }
    for (uint8_t i = 1u; i < n; i++) {
        float key = vals[i];
        uint8_t j = i;
        while (j > 0u && vals[j - 1u] > key) {
            vals[j] = vals[j - 1u];
            j--;
        }
        vals[j] = key;
    }
    if (med_deg != NULL) {
        *med_deg = vals[n / 2u];
    }
    if (max_deg != NULL) {
        *max_deg = vals[n - 1u];
    }
}

static uint8_t imu_axis_final_quality_grade(uint8_t n_sel, float avg_weight, float spread_max_deg)
{
    if (n_sel >= 3u && avg_weight >= 0.60f && spread_max_deg <= 15.0f) {
        return IMU_AXIS_QUALITY_GOOD;
    }
    if (n_sel >= 2u && avg_weight >= 0.40f && spread_max_deg <= 28.0f) {
        return IMU_AXIS_QUALITY_WARN;
    }
    return IMU_AXIS_QUALITY_BAD;
}

static uint8_t imu_axis_final_fit_kind(imu_axis_final_fit_t *out)
{
    if (out == NULL) {
        return 0u;
    }
    memset(out, 0, sizeof(*out));

    const ImuQuat_t *rels = s_axis_cal.rel_cp;
    uint8_t right_mul = 0u;
    uint16_t n_dir = 0u;
    (void)imu_axis_cal_build_pair_dirs_motor_bin(rels,
                                                 s_axis_cal.motor_deg,
                                                 s_axis_cal.motor_valid,
                                                 s_axis_cal.count,
                                                 right_mul,
                                                 IMU_AXIS_CAL_FINAL_BIN_MIN_DEG,
                                                 IMU_AXIS_CAL_FINAL_BIN_MAX_DEG,
                                                 s_axis_cal_pair_dirs,
                                                 s_axis_cal_pair_i,
                                                 s_axis_cal_pair_j,
                                                 &n_dir);
    if (n_dir < IMU_AXIS_CAL_FINAL_WINDOW_DIRS) {
        return 0u;
    }

    for (uint16_t k = 0u; k < n_dir; k++) {
        s_axis_cal_pair_mid[k] = 0.5f * (s_axis_cal.motor_deg[s_axis_cal_pair_i[k]] + s_axis_cal.motor_deg[s_axis_cal_pair_j[k]]);
        s_axis_cal_window_indices[k] = k;
    }
    imu_axis_cal_sort_indices_by_mid(s_axis_cal_pair_mid, s_axis_cal_window_indices, n_dir);

    const uint16_t step = (IMU_AXIS_CAL_FINAL_WINDOW_STEP == 0u) ? 1u : IMU_AXIS_CAL_FINAL_WINDOW_STEP;
    uint8_t n_sel = 0u;
    for (uint8_t pass = 0u; pass < 2u && n_sel < IMU_AXIS_CAL_FINAL_SELECT_WINDOWS; pass++) {
        uint16_t overlap_cap = (pass == 0u) ? IMU_AXIS_CAL_FINAL_MAX_OVERLAP : IMU_AXIS_CAL_FINAL_WINDOW_DIRS;
        for (;;) {
            if (n_sel >= IMU_AXIS_CAL_FINAL_SELECT_WINDOWS) {
                break;
            }
            imu_axis_window_fit_t best;
            memset(&best, 0, sizeof(best));
            uint8_t found = 0u;

            for (uint16_t start = 0u; start + IMU_AXIS_CAL_FINAL_WINDOW_DIRS <= n_dir; start = (uint16_t)(start + step)) {
                imu_axis_window_fit_t cand;
                if (imu_axis_eval_sliding_window(s_axis_cal_window_indices, n_dir, start, &cand) == 0u) {
                    continue;
                }

                uint8_t reject = 0u;
                for (uint8_t s = 0u; s < n_sel; s++) {
                    if (out->selected[s].start == cand.start) {
                        reject = 1u;
                        break;
                    }
                    if (imu_axis_window_overlap_count(&out->selected[s], &cand) > overlap_cap) {
                        reject = 1u;
                        break;
                    }
                }
                if (reject != 0u) {
                    continue;
                }

                if (found == 0u || imu_axis_window_is_better(&cand, &best) != 0u) {
                    best = cand;
                    found = 1u;
                }
            }

            if (found == 0u) {
                break;
            }
            out->selected[n_sel++] = best;
        }
    }
    if (n_sel < 2u) {
        return 0u;
    }

    float m[3][3] = {{0}};
    float ref_axis[3] = {out->selected[0].axis[0], out->selected[0].axis[1], out->selected[0].axis[2]};
    float sum_w = 0.0f;
    for (uint8_t i = 0u; i < n_sel; i++) {
        float a[3] = {out->selected[i].axis[0], out->selected[i].axis[1], out->selected[i].axis[2]};
        if (imu_vec3_dot(a, ref_axis) < 0.0f) {
            a[0] = -a[0];
            a[1] = -a[1];
            a[2] = -a[2];
        }
        out->selected[i].axis[0] = a[0];
        out->selected[i].axis[1] = a[1];
        out->selected[i].axis[2] = a[2];

        float w = out->selected[i].weight;
        m[0][0] += w * a[0] * a[0];
        m[0][1] += w * a[0] * a[1];
        m[0][2] += w * a[0] * a[2];
        m[1][0] += w * a[1] * a[0];
        m[1][1] += w * a[1] * a[1];
        m[1][2] += w * a[1] * a[2];
        m[2][0] += w * a[2] * a[0];
        m[2][1] += w * a[2] * a[1];
        m[2][2] += w * a[2] * a[2];
        sum_w += w;
    }
    if (sum_w <= 0.0f || imu_axis_fit_axis_cov(m, out->axis) == 0u) {
        return 0u;
    }
    if (imu_vec3_dot(out->axis, ref_axis) < 0.0f) {
        out->axis[0] = -out->axis[0];
        out->axis[1] = -out->axis[1];
        out->axis[2] = -out->axis[2];
    }

    out->valid = 1u;
    out->n_dir = n_dir;
    out->selected_count = n_sel;
    out->avg_weight = sum_w / (float)n_sel;
    imu_axis_calc_axis_spread(out->selected, n_sel, &out->spread_med_deg, &out->spread_max_deg);
    out->quality_grade = imu_axis_final_quality_grade(out->selected_count, out->avg_weight, out->spread_max_deg);
    return 1u;
}

static uint8_t imu_axis_cal_run_final_fit(uint8_t joint, float axis_out[3], float *spread_out)
{
    if (axis_out == NULL || joint >= (uint8_t)IMU_JOINT_COUNT) {
        return 0u;
    }
    memset(&s_axis_cal_final_fit_last, 0, sizeof(s_axis_cal_final_fit_last));

    imu_axis_final_fit_t best;
    memset(&best, 0, sizeof(best));
    if (imu_axis_final_fit_kind(&best) == 0u) {
        DBG_UART_Printf("[CALDBG][FIT] no valid windows in %.0f~%.0fdeg\r\n",
                        (double)IMU_AXIS_CAL_FINAL_BIN_MIN_DEG,
                        (double)IMU_AXIS_CAL_FINAL_BIN_MAX_DEG);
        return 0u;
    }

    float old_axis[3] = {
        s_joint_calibs[joint].axis[0],
        s_joint_calibs[joint].axis[1],
        s_joint_calibs[joint].axis[2]
    };
    if (imu_axis_normalize(old_axis) != 0u && imu_vec3_dot(best.axis, old_axis) < 0.0f) {
        best.axis[0] = -best.axis[0];
        best.axis[1] = -best.axis[1];
        best.axis[2] = -best.axis[2];
    }

    axis_out[0] = best.axis[0];
    axis_out[1] = best.axis[1];
    axis_out[2] = best.axis[2];
    if (spread_out != NULL) {
        *spread_out = best.spread_max_deg;
    }
    s_axis_cal_final_fit_last = best;

    DBG_UART_Printf("[CALDBG][FIT] SELECT %s q=%s n=%u s=%u sm=%.2f sx=%.2f axis=%.5f,%.5f,%.5f\r\n",
                    IMU_AXIS_CAL_FIXED_KIND_TAG,
                    imu_axis_quality_name(best.quality_grade),
                    (unsigned)best.n_dir,
                    (unsigned)best.selected_count,
                    (double)best.spread_med_deg,
                    (double)best.spread_max_deg,
                    (double)best.axis[0],
                    (double)best.axis[1],
                    (double)best.axis[2]);
    return 1u;
}

static uint8_t imu_axis_cal_print_motor_bins(void)
{
    static const float k_bins[IMU_AXIS_CAL_BIN_COUNT + 1u] = {
        50.0f, 60.0f, 70.0f, 80.0f, 90.0f, 100.0f
    };

    uint8_t best_valid = 0u;
    uint8_t best_bin = 0u;
    uint16_t best_n = 0u;
    uint16_t best_n_pair = 0u;
    float best_med = 999.0f;
    float best_p90 = 999.0f;
    float best_mean = 999.0f;
    float best_max = 999.0f;
    uint8_t best_agree = 0u;
    uint16_t best_cluster_count = 0u;
    uint8_t best_cluster_pct = 0u;
    const ImuQuat_t *rels = s_axis_cal.rel_cp;
    const uint8_t right_mul = 0u;

    uint8_t any_motor = 0u;
    for (uint8_t i = 0u; i < s_axis_cal.count; i++) {
        if (s_axis_cal.motor_valid[i] != 0u) {
            any_motor = 1u;
            break;
        }
    }
    if (any_motor == 0u) {
        DBG_UART_Printf("[CALDBG][BIN] no motor angle samples; skip motor-delta bin analysis\r\n");
        return 0u;
    }

    DBG_UART_Printf("[CALDBG][BIN] motor-delta bin analysis (pair-only + window fit)\r\n");

    for (uint8_t b = 0u; b < IMU_AXIS_CAL_BIN_COUNT; b++) {
        uint16_t n_dir = 0u;
        imu_axis_pair_eval_t eval;
        memset(&eval, 0, sizeof(eval));
        if (imu_axis_cal_build_pair_dirs_motor_bin(rels,
                                                   s_axis_cal.motor_deg,
                                                   s_axis_cal.motor_valid,
                                                   s_axis_cal.count,
                                                   right_mul,
                                                   k_bins[b],
                                                   k_bins[b + 1u],
                                                   s_axis_cal_pair_dirs,
                                                   s_axis_cal_pair_i,
                                                   s_axis_cal_pair_j,
                                                   &n_dir) == 0u) {
            DBG_UART_Printf("[CALDBG][BIN] %s %.0f-%.0fdeg n=%u insufficient\r\n",
                            IMU_AXIS_CAL_FIXED_KIND_TAG,
                            (double)k_bins[b],
                            (double)k_bins[b + 1u],
                            (unsigned)n_dir);
            continue;
        }
        for (uint16_t k = 0u; k < n_dir; k++) {
            s_axis_cal_window_indices[k] = k;
        }
        if (n_dir < IMU_AXIS_CAL_MIN_SAMPLES ||
            imu_axis_pair_eval_indexed(s_axis_cal_pair_dirs, s_axis_cal_window_indices, n_dir, &eval) == 0u) {
            DBG_UART_Printf("[CALDBG][BIN] %s %.0f-%.0fdeg n=%u insufficient\r\n",
                            IMU_AXIS_CAL_FIXED_KIND_TAG,
                            (double)k_bins[b],
                            (double)k_bins[b + 1u],
                            (unsigned)n_dir);
            continue;
        }

        DBG_UART_Printf("[CALDBG][BIN] %s %.0f-%.0fdeg n=%u pair_n=%u med=%.2f p90=%.2f mean=%.2f max=%.2f agree10=%u%% cluster12=%u/%u(%u%%)\r\n",
                        IMU_AXIS_CAL_FIXED_KIND_TAG,
                        (double)k_bins[b],
                        (double)k_bins[b + 1u],
                        (unsigned)eval.n_dir,
                        (unsigned)eval.n_pair,
                        (double)eval.pair_med_deg,
                        (double)eval.pair_p90_deg,
                        (double)eval.pair_mean_deg,
                        (double)eval.pair_max_deg,
                        (unsigned)eval.agree10_pct,
                        (unsigned)eval.cluster12_count,
                        (unsigned)eval.n_dir,
                        (unsigned)eval.cluster12_pct);

        for (uint16_t k = 0u; k < n_dir; k++) {
            float mid = 0.5f * (s_axis_cal.motor_deg[s_axis_cal_pair_i[k]] + s_axis_cal.motor_deg[s_axis_cal_pair_j[k]]);
            s_axis_cal_pair_mid[k] = mid;
            s_axis_cal_window_indices[k] = k;
        }
        uint8_t win_count = IMU_AXIS_CAL_WINDOW_FIXED_COUNT;
        if (win_count == 0u) {
            win_count = 1u;
        }
        if (win_count > IMU_AXIS_CAL_WINDOW_MAX) {
            win_count = IMU_AXIS_CAL_WINDOW_MAX;
        }
        imu_axis_cal_sort_indices_by_mid(s_axis_cal_pair_mid, s_axis_cal_window_indices, n_dir);
        for (uint8_t w = 0u; w < win_count; w++) {
            uint16_t win_indices[IMU_AXIS_CAL_WINDOW_TARGET_DIRS];
            uint16_t n_win = imu_axis_cal_build_fixed_window(s_axis_cal_window_indices,
                                                             n_dir,
                                                             w,
                                                             win_count,
                                                             IMU_AXIS_CAL_WINDOW_TARGET_DIRS,
                                                             win_indices);
            float w_lo = (n_win > 0u) ? s_axis_cal_pair_mid[win_indices[0]] : 0.0f;
            float w_hi = (n_win > 0u) ? s_axis_cal_pair_mid[win_indices[n_win - 1u]] : 0.0f;
            if (n_win < IMU_AXIS_CAL_WINDOW_CLUSTER_MIN_DIRS) {
                DBG_UART_Printf("[CALDBG][WIN] %s %.0f-%.0fdeg W%u mid=%.2f~%.2f n=%u insufficient\r\n",
                                IMU_AXIS_CAL_FIXED_KIND_TAG,
                                (double)k_bins[b],
                                (double)k_bins[b + 1u],
                                (unsigned)(w + 1u),
                                (double)w_lo,
                                (double)w_hi,
                                (unsigned)n_win);
                continue;
            }

            imu_axis_pair_eval_t win_eval;
            memset(&win_eval, 0, sizeof(win_eval));
            if (imu_axis_pair_eval_indexed(s_axis_cal_pair_dirs, win_indices, n_win, &win_eval) == 0u) {
                DBG_UART_Printf("[CALDBG][WIN] %s %.0f-%.0fdeg W%u n=%u eval_failed\r\n",
                                IMU_AXIS_CAL_FIXED_KIND_TAG,
                                (double)k_bins[b],
                                (double)k_bins[b + 1u],
                                (unsigned)(w + 1u),
                                (unsigned)n_win);
                continue;
            }

            uint16_t n_cluster = imu_axis_build_cluster_indices(s_axis_cal_pair_dirs,
                                                                win_indices,
                                                                n_win,
                                                                IMU_AXIS_CAL_PAIR_CLUSTER_DEG,
                                                                s_axis_cal_cluster_indices);
            if (n_cluster < IMU_AXIS_CAL_WINDOW_CLUSTER_MIN_DIRS) {
                DBG_UART_Printf("[CALDBG][WIN] %s %.0f-%.0fdeg W%u n=%u cluster=%u unstable\r\n",
                                IMU_AXIS_CAL_FIXED_KIND_TAG,
                                (double)k_bins[b],
                                (double)k_bins[b + 1u],
                                (unsigned)(w + 1u),
                                (unsigned)n_win,
                                (unsigned)n_cluster);
                continue;
            }

            float axis[3] = {0.0f, 0.0f, 1.0f};
            if (imu_axis_fit_axis_indexed(s_axis_cal_pair_dirs, s_axis_cal_cluster_indices, n_cluster, axis) == 0u) {
                DBG_UART_Printf("[CALDBG][WIN] %s %.0f-%.0fdeg W%u n=%u cluster=%u axis_fit_failed\r\n",
                                IMU_AXIS_CAL_FIXED_KIND_TAG,
                                (double)k_bins[b],
                                (double)k_bins[b + 1u],
                                (unsigned)(w + 1u),
                                (unsigned)n_win,
                                (unsigned)n_cluster);
                continue;
            }

            imu_axis_pair_eval_t clu_eval;
            memset(&clu_eval, 0, sizeof(clu_eval));
            (void)imu_axis_pair_eval_indexed(s_axis_cal_pair_dirs, s_axis_cal_cluster_indices, n_cluster, &clu_eval);
            DBG_UART_Printf("[CALDBG][WIN] %s %.0f-%.0fdeg W%u mid=%.2f~%.2f n=%u cluster=%u med=%.2f p90=%.2f c_med=%.2f c_p90=%.2f axis=%.5f,%.5f,%.5f\r\n",
                            IMU_AXIS_CAL_FIXED_KIND_TAG,
                            (double)k_bins[b],
                            (double)k_bins[b + 1u],
                            (unsigned)(w + 1u),
                            (double)w_lo,
                            (double)w_hi,
                            (unsigned)n_win,
                            (unsigned)n_cluster,
                            (double)win_eval.pair_med_deg,
                            (double)win_eval.pair_p90_deg,
                            (double)clu_eval.pair_med_deg,
                            (double)clu_eval.pair_p90_deg,
                            (double)axis[0],
                            (double)axis[1],
                            (double)axis[2]);
        }

        if (best_valid == 0u ||
            eval.cluster12_pct > best_cluster_pct ||
            (eval.cluster12_pct == best_cluster_pct && eval.pair_p90_deg < best_p90) ||
            (eval.cluster12_pct == best_cluster_pct && eval.pair_p90_deg == best_p90 && eval.pair_med_deg < best_med) ||
            (eval.cluster12_pct == best_cluster_pct && eval.pair_p90_deg == best_p90 && eval.pair_med_deg == best_med && eval.pair_mean_deg < best_mean)) {
            best_valid = 1u;
            best_bin = b;
            best_n = eval.n_dir;
            best_n_pair = eval.n_pair;
            best_med = eval.pair_med_deg;
            best_p90 = eval.pair_p90_deg;
            best_mean = eval.pair_mean_deg;
            best_max = eval.pair_max_deg;
            best_agree = eval.agree10_pct;
            best_cluster_count = eval.cluster12_count;
            best_cluster_pct = eval.cluster12_pct;
        }
    }

    if (best_valid != 0u) {
        DBG_UART_Printf("[CALDBG][BIN] SELECT %s %.0f-%.0fdeg n=%u pair_n=%u med=%.2f p90=%.2f mean=%.2f max=%.2f agree10=%u%% cluster12=%u/%u(%u%%)\r\n",
                        IMU_AXIS_CAL_FIXED_KIND_TAG,
                        (double)k_bins[best_bin],
                        (double)k_bins[best_bin + 1u],
                        (unsigned)best_n,
                        (unsigned)best_n_pair,
                        (double)best_med,
                        (double)best_p90,
                        (double)best_mean,
                        (double)best_max,
                        (unsigned)best_agree,
                        (unsigned)best_cluster_count,
                        (unsigned)best_n,
                        (unsigned)best_cluster_pct);
        return 1u;
    }
    return 0u;
}

void ImuBus_AxisCalPrintVariantReport(void)
{
    if (s_axis_cal.active == 0u || s_axis_cal.count < IMU_AXIS_CAL_MIN_SAMPLES) {
        DBG_UART_Printf("[CALDBG][VAR] need active session with >=%u samples\r\n",
                        (unsigned)IMU_AXIS_CAL_MIN_SAMPLES);
        return;
    }
    DBG_UART_Printf("[CALDBG][VAR] remote fitter on slave (bin details omitted)\r\n");
}

uint8_t ImuBus_AxisCalAddSample(uint8_t joint,
                                uint32_t now_ms,
                                uint32_t stale_ms,
                                float motor_deg,
                                uint8_t motor_valid)
{
    if (s_axis_cal.active == 0u || joint != s_axis_cal.joint) {
        return 0u;
    }
    if (s_axis_cal.count >= s_axis_cal.max_samples) {
        return 0u;
    }

    const ImuJointCalib_t *c = &s_joint_calibs[joint];
    if (!ImuBus_QuatIsFresh(c->parent_ch, now_ms, stale_ms) ||
        !ImuBus_QuatIsFresh(c->child_ch, now_ms, stale_ms)) {
        return 0u;
    }

    ImuQuat_t parent;
    ImuQuat_t child;
    uint32_t parent_ts = 0u;
    uint32_t child_ts = 0u;
    if (!ImuBus_GetQuat(c->parent_ch, &parent, &parent_ts) ||
        !ImuBus_GetQuat(c->child_ch, &child, &child_ts)) {
        return 0u;
    }

    ImuQuat_t rel_pc = imu_quat_mul(imu_quat_conj(parent), child);
    ImuQuat_t rel_cp = imu_quat_mul(child, imu_quat_conj(parent));

    uint8_t idx = s_axis_cal.count;
    imu_quat_copy(&s_axis_cal.rel_pc[idx], &rel_pc);
    imu_quat_copy(&s_axis_cal.rel_cp[idx], &rel_cp);
    s_axis_cal.sample_ms[idx] = now_ms;
    s_axis_cal.parent_ts_ms[idx] = parent_ts;
    s_axis_cal.child_ts_ms[idx] = child_ts;
    s_axis_cal.motor_deg[idx] = motor_deg;
    s_axis_cal.motor_valid[idx] = (motor_valid != 0u) ? 1u : 0u;
    if (!ProtoMotor_MasterAxisCalSample(joint, idx, motor_deg, rel_cp.q)) {
        return 0u;
    }
    s_axis_cal.count++;
    return 1u;
}

uint8_t ImuBus_AxisCalFinish(uint8_t joint, float *max_tilt_deg_out)
{
    Nz001ImuAxisCalResultPayload res;

    if (s_axis_cal.active == 0u) {
        return 0u;
    }
    if (joint != s_axis_cal.joint) {
        return 0u;
    }
    if (s_axis_cal.count < IMU_AXIS_CAL_MIN_SAMPLES) {
        ImuBus_AxisCalAbort();
        return 0u;
    }

    if (!ProtoMotor_MasterAxisCalFinish(joint,
                                        (uint32_t)PROTO_MOTOR_AXIS_CAL_FETCH_MS,
                                        &res) ||
        res.status == 0u ||
        !imu_axis_normalize(res.axis)) {
        ImuBus_AxisCalAbort();
        return 0u;
    }

    s_joint_calibs[joint].axis[0] = res.axis[0];
    s_joint_calibs[joint].axis[1] = res.axis[1];
    s_joint_calibs[joint].axis[2] = res.axis[2];
    s_joint_calibs[joint].axis_valid = 1u;
    if (max_tilt_deg_out != NULL) {
        *max_tilt_deg_out = res.spread_max_deg;
    }
    memset(&s_axis_cal_final_fit_last, 0, sizeof(s_axis_cal_final_fit_last));
    s_axis_cal_final_fit_last.valid = 1u;
    s_axis_cal_final_fit_last.axis[0] = res.axis[0];
    s_axis_cal_final_fit_last.axis[1] = res.axis[1];
    s_axis_cal_final_fit_last.axis[2] = res.axis[2];
    s_axis_cal_final_fit_last.spread_max_deg = res.spread_max_deg;
    s_axis_cal_final_fit_last.quality_grade = res.quality_grade;
    s_axis_cal_final_fit_last.n_dir = res.pair_count;
    DBG_UART_Printf("[CALDBG][FIT] APPLY joint%u axis=%.5f,%.5f,%.5f spread_max=%.2f q=%s\r\n",
                    (unsigned)joint,
                    (double)s_joint_calibs[joint].axis[0],
                    (double)s_joint_calibs[joint].axis[1],
                    (double)s_joint_calibs[joint].axis[2],
                    (double)res.spread_max_deg,
                    imu_axis_quality_name(s_axis_cal_final_fit_last.quality_grade));

    ImuBus_AxisCalAbort();
    return 1u;
}

uint8_t ImuBus_AxisCalGetLastFit(float axis[3],
                                 float *spread_max_deg,
                                 uint8_t *quality_grade)
{
    if (s_axis_cal_final_fit_last.valid == 0u) {
        return 0u;
    }
    if (axis != NULL) {
        axis[0] = s_axis_cal_final_fit_last.axis[0];
        axis[1] = s_axis_cal_final_fit_last.axis[1];
        axis[2] = s_axis_cal_final_fit_last.axis[2];
    }
    if (spread_max_deg != NULL) {
        *spread_max_deg = s_axis_cal_final_fit_last.spread_max_deg;
    }
    if (quality_grade != NULL) {
        *quality_grade = s_axis_cal_final_fit_last.quality_grade;
    }
    return 1u;
}

uint8_t ImuBus_AxisCalGetSampleDebug(uint8_t idx,
                                     ImuQuat_t *parent_q,
                                     ImuQuat_t *child_q,
                                     ImuQuat_t *rel_pc,
                                     ImuQuat_t *delta_pc_left,
                                     ImuQuat_t *delta_pc_right,
                                     ImuQuat_t *rel_cp,
                                     ImuQuat_t *delta_cp_left,
                                     ImuQuat_t *delta_cp_right)
{
    if (idx >= s_axis_cal.count) {
        return 0u;
    }
    const ImuJointCalib_t *c = &s_joint_calibs[s_axis_cal.joint];
    ImuQuat_t parent;
    ImuQuat_t child;
    uint32_t parent_ts = 0u;
    uint32_t child_ts = 0u;
    if (!ImuBus_GetQuat(c->parent_ch, &parent, &parent_ts) ||
        !ImuBus_GetQuat(c->child_ch, &child, &child_ts)) {
        memset(&parent, 0, sizeof(parent));
        memset(&child, 0, sizeof(child));
    }
    if (parent_q != NULL) {
        imu_quat_copy(parent_q, &parent);
    }
    if (child_q != NULL) {
        imu_quat_copy(child_q, &child);
    }
    if (rel_pc != NULL) {
        imu_quat_copy(rel_pc, &s_axis_cal.rel_pc[idx]);
    }
    if (delta_pc_left != NULL) {
        ImuQuat_t dpc_l = imu_quat_mul(imu_quat_conj(c->q_rel_zero), s_axis_cal.rel_pc[idx]);
        imu_quat_copy(delta_pc_left, &dpc_l);
    }
    if (delta_pc_right != NULL) {
        ImuQuat_t dpc_r = imu_quat_mul(s_axis_cal.rel_pc[idx], imu_quat_conj(c->q_rel_zero));
        imu_quat_copy(delta_pc_right, &dpc_r);
    }
    if (rel_cp != NULL) {
        imu_quat_copy(rel_cp, &s_axis_cal.rel_cp[idx]);
    }
    if (delta_cp_left != NULL) {
        ImuQuat_t dcp_l = imu_quat_mul(imu_quat_conj(c->q_rel_zero), s_axis_cal.rel_cp[idx]);
        imu_quat_copy(delta_cp_left, &dcp_l);
    }
    if (delta_cp_right != NULL) {
        ImuQuat_t dcp_r = imu_quat_mul(s_axis_cal.rel_cp[idx], imu_quat_conj(c->q_rel_zero));
        imu_quat_copy(delta_cp_right, &dcp_r);
    }
    return 1u;
}

uint8_t ImuBus_AxisCalGetSampleTiming(uint8_t idx,
                                      uint32_t *sample_ms,
                                      uint32_t *parent_ts_ms,
                                      uint32_t *child_ts_ms)
{
    if (idx >= s_axis_cal.count) {
        return 0u;
    }
    if (sample_ms != NULL) {
        *sample_ms = s_axis_cal.sample_ms[idx];
    }
    if (parent_ts_ms != NULL) {
        *parent_ts_ms = s_axis_cal.parent_ts_ms[idx];
    }
    if (child_ts_ms != NULL) {
        *child_ts_ms = s_axis_cal.child_ts_ms[idx];
    }
    return 1u;
}

#else /* !IMU_AXIS_CAL_ENABLE */

uint8_t ImuBus_AxisCalBegin(uint8_t joint, uint8_t max_samples)
{
    (void)joint;
    (void)max_samples;
    return 0u;
}

void ImuBus_AxisCalAbort(void) {}

uint8_t ImuBus_AxisCalIsActive(void) { return 0u; }

uint8_t ImuBus_AxisCalGetCount(void) { return 0u; }

uint8_t ImuBus_AxisCalGetMaxSamples(void) { return 0u; }

uint8_t ImuBus_AxisCalGetJoint(void) { return 0u; }

uint8_t ImuBus_AxisCalAddSample(uint8_t joint,
                                uint32_t now_ms,
                                uint32_t stale_ms,
                                float motor_deg,
                                uint8_t motor_valid)
{
    (void)joint;
    (void)now_ms;
    (void)stale_ms;
    (void)motor_deg;
    (void)motor_valid;
    return 0u;
}

uint8_t ImuBus_AxisCalFinish(uint8_t joint, float *max_tilt_deg_out)
{
    (void)joint;
    if (max_tilt_deg_out != NULL) {
        *max_tilt_deg_out = 0.0f;
    }
    return 0u;
}

uint8_t ImuBus_AxisCalGetSampleDebug(uint8_t idx,
                                     ImuQuat_t *parent_q,
                                     ImuQuat_t *child_q,
                                     ImuQuat_t *rel_pc,
                                     ImuQuat_t *delta_pc_left,
                                     ImuQuat_t *delta_pc_right,
                                     ImuQuat_t *rel_cp,
                                     ImuQuat_t *delta_cp_left,
                                     ImuQuat_t *delta_cp_right)
{
    (void)idx;
    (void)parent_q;
    (void)child_q;
    (void)rel_pc;
    (void)delta_pc_left;
    (void)delta_pc_right;
    (void)rel_cp;
    (void)delta_cp_left;
    (void)delta_cp_right;
    return 0u;
}

uint8_t ImuBus_AxisCalGetSampleTiming(uint8_t idx,
                                      uint32_t *sample_ms,
                                      uint32_t *parent_ts_ms,
                                      uint32_t *child_ts_ms)
{
    (void)idx;
    (void)sample_ms;
    (void)parent_ts_ms;
    (void)child_ts_ms;
    return 0u;
}

void ImuBus_AxisCalPrintVariantReport(void) {}

uint8_t ImuBus_AxisCalGetLastFit(float axis[3],
                                 float *spread_max_deg,
                                 uint8_t *quality_grade)
{
    (void)axis;
    (void)spread_max_deg;
    (void)quality_grade;
    return 0u;
}

#endif /* IMU_AXIS_CAL_ENABLE */

uint8_t ImuBus_GetJointGravityRaw(uint8_t joint, uint32_t now_ms, uint32_t stale_ms, float *raw_deg)
{
    if (joint >= (uint8_t)IMU_JOINT_COUNT || raw_deg == NULL) {
        return 0u;
    }
    return imu_get_joint_gravity_raw(joint, now_ms, stale_ms, 0u, raw_deg);
}

uint8_t ImuBus_GetJointAngle(uint8_t joint, uint32_t now_ms, uint32_t stale_ms, float *angle_deg)
{
    if (joint >= (uint8_t)IMU_JOINT_COUNT || angle_deg == NULL) {
        return 0u;
    }
    const ImuJointCalib_t *c = &s_joint_calibs[joint];
    if (c->zero_valid == 0u || c->axis_valid == 0u) {
        return 0u;
    }
    float raw_deg = 0.0f;
    if (!imu_get_joint_gravity_raw(joint, now_ms, stale_ms, 0u, &raw_deg)) {
        return 0u;
    }
    float diff = imu_wrap_diff_deg(raw_deg + c->zero_offset_deg);
    *angle_deg = (float)c->sign * c->scale * diff;
    return 1u;
}

void ImuBus_ResetJointCalibsDefault(void)
{
    for (uint8_t i = 0u; i < (uint8_t)IMU_JOINT_COUNT; i++) {
        imu_joint_default(i, &s_joint_calibs[i]);
    }
    s_joint_calibs_loaded = 0u;
}

uint8_t ImuBus_GetAllJointCalibs(ImuJointCalib_t calibs[IMU_JOINT_COUNT])
{
    if (calibs == NULL) {
        return 0u;
    }
    memcpy(calibs, s_joint_calibs, sizeof(s_joint_calibs));
    return 1u;
}

uint8_t ImuBus_JointCalibsLoadedFromFlash(void)
{
    return s_joint_calibs_loaded;
}

uint8_t ImuBus_JointAxisReady(uint8_t joint)
{
    if (joint >= (uint8_t)IMU_JOINT_COUNT) {
        return 0u;
    }
    const ImuJointCalib_t *c = &s_joint_calibs[joint];
    if (c->axis_valid == 0u) {
        return 0u;
    }
    return imu_joint_calib_valid(c);
}

uint8_t ImuBus_JointZeroReady(uint8_t joint)
{
    if (joint >= (uint8_t)IMU_JOINT_COUNT) {
        return 0u;
    }
    return (s_joint_calibs[joint].zero_valid != 0u) ? 1u : 0u;
}

uint8_t ImuBus_JointHomingReady(uint8_t joint)
{
    return (ImuBus_JointAxisReady(joint) != 0u &&
            ImuBus_JointZeroReady(joint) != 0u) ? 1u : 0u;
}

#if IMU_STREAM_LOG

void ImuBus_PrintFrame(uint32_t now_ms)
{
    if (!DbgLog_IsEnabled(DBG_LOG_IMU)) {
        return;
    }

    if ((uint32_t)(now_ms - s_print_last_ms) < IMU_PRINT_INTERVAL_MS) {
        return;
    }

    ImuWitData snap[IMU_USED_CH_NUM];
    for (uint8_t i = 0u; i < IMU_USED_CH_NUM; i++) {
        snap[i] = g_imu_all[i];
    }

    s_print_last_ms = now_ms;

    static char buf[IMU_PRINT_LINE_BUF_LEN];
    int n = 0;

    n += (int)snprintf(buf + n, sizeof(buf) - (size_t)n, "[IMU]");
    if (n >= (int)sizeof(buf)) {
        return;
    }

    char view_ch = 'q';
    switch (s_print_view) {
    case IMU_PRINT_VIEW_ACC:   view_ch = 'a'; break;
    case IMU_PRINT_VIEW_GYRO:  view_ch = 'g'; break;
    case IMU_PRINT_VIEW_ANGLE: view_ch = 'e'; break;
    default:                   view_ch = 'q'; break;
    }

    n += (int)snprintf(buf + n, sizeof(buf) - (size_t)n,
                       " raw:0x55=%lu tot=%lu 51=%lu 52=%lu 53=%lu 59=%lu view=%c",
                       (unsigned long)s_raw_0x55_cnt,
                       (unsigned long)s_raw_total,
                       (unsigned long)g_imu_type_cnt[0x51],
                       (unsigned long)g_imu_type_cnt[0x52],
                       (unsigned long)g_imu_type_cnt[0x53],
                       (unsigned long)g_imu_type_cnt[0x59],
                       view_ch);
    if (n >= (int)sizeof(buf)) {
        return;
    }

    for (uint8_t ch = 0u; ch < IMU_USED_CH_NUM; ch++) {
        const ImuWitData *d = &snap[ch];
        uint8_t ok = 0u;
        switch (s_print_view) {
        case IMU_PRINT_VIEW_ACC:   ok = (d->ts_acc_ms != 0u); break;
        case IMU_PRINT_VIEW_GYRO:  ok = (d->ts_gyro_ms != 0u); break;
        case IMU_PRINT_VIEW_ANGLE: ok = (d->ts_angle_ms != 0u); break;
        default:                   ok = (d->ts_quat_ms != 0u); break;
        }

        n += (int)snprintf(buf + n, sizeof(buf) - (size_t)n,
                           (ch == 0u) ? " %u:" : " | %u:",
                           (unsigned)ch);
        if (n >= (int)sizeof(buf)) {
            return;
        }

        int add;
        if (ok) {
            switch (s_print_view) {
            case IMU_PRINT_VIEW_ACC:
                add = snprintf(buf + n, sizeof(buf) - (size_t)n,
                               " a=%.3f,%.3f,%.3f",
                               (double)d->acc_g[0],
                               (double)d->acc_g[1],
                               (double)d->acc_g[2]);
                break;
            case IMU_PRINT_VIEW_GYRO:
                add = snprintf(buf + n, sizeof(buf) - (size_t)n,
                               " g=%.3f,%.3f,%.3f",
                               (double)d->gyro_dps[0],
                               (double)d->gyro_dps[1],
                               (double)d->gyro_dps[2]);
                break;
            case IMU_PRINT_VIEW_ANGLE:
                add = snprintf(buf + n, sizeof(buf) - (size_t)n,
                               " e=%.3f,%.3f,%.3f",
                               (double)d->angle_deg[0],
                               (double)d->angle_deg[1],
                               (double)d->angle_deg[2]);
                break;
            default:
                add = snprintf(buf + n, sizeof(buf) - (size_t)n,
                               " q=%.3f,%.3f,%.3f,%.3f",
                               (double)d->quat[0],
                               (double)d->quat[1],
                               (double)d->quat[2],
                               (double)d->quat[3]);
                break;
            }
        } else {
            switch (s_print_view) {
            case IMU_PRINT_VIEW_ACC:   add = snprintf(buf + n, sizeof(buf) - (size_t)n, " a=---"); break;
            case IMU_PRINT_VIEW_GYRO:  add = snprintf(buf + n, sizeof(buf) - (size_t)n, " g=---"); break;
            case IMU_PRINT_VIEW_ANGLE: add = snprintf(buf + n, sizeof(buf) - (size_t)n, " e=---"); break;
            default:                   add = snprintf(buf + n, sizeof(buf) - (size_t)n, " q=---"); break;
            }
        }
        if (add <= 0 || (size_t)(n + add) >= sizeof(buf)) {
            return;
        }
        n += add;
    }

    n += (int)snprintf(buf + n, sizeof(buf) - (size_t)n, "\r\n");
    if (n >= (int)sizeof(buf)) {
        return;
    }
    DBG_UART_PutString(buf);
}

/** 单调 tick 下安全年龄；若 t_now < t_mark（同 tick 内 ISR 略超前），返回 0 避免无符号下溢 */
static uint32_t imu_h_safe_age_ms(uint32_t t_now, uint32_t t_mark)
{
    if (t_mark == 0u) {
        return 0u;
    }
    if (t_now >= t_mark) {
        return t_now - t_mark;
    }
    return 0u;
}

void ImuBus_HealthService(uint32_t now_ms)
{
    (void)now_ms;

    if (!DbgLog_IsEnabled(DBG_LOG_SENSOR_WARN)) {
        return;
    }

    const uint32_t t = HAL_GetTick();

    if (imu_h_safe_age_ms(t, s_h_t0_ms) < (uint32_t)IMU_HEALTH_GRACE_MS) {
        return;
    }

    const uint32_t recover_below_ms =
        ((uint32_t)IMU_HEALTH_STALE_MS > (uint32_t)IMU_HEALTH_HYSTERESIS_MS)
            ? ((uint32_t)IMU_HEALTH_STALE_MS - (uint32_t)IMU_HEALTH_HYSTERESIS_MS)
            : 0u;

    for (uint8_t ch = 0u; ch < IMU_USED_CH_NUM; ch++) {
        if (s_h_ever_commit[ch] == 0u) {
            continue;
        }

        uint32_t age_ms;
        if (s_h_last_commit_ms[ch] == 0u) {
            age_ms = imu_h_safe_age_ms(t, s_h_t0_ms);
        } else {
            age_ms = imu_h_safe_age_ms(t, s_h_last_commit_ms[ch]);
        }

        if (s_h_stale_active[ch] == 0u) {
            /* 未 latch：超过 STALE 才进入 */
            if (age_ms > (uint32_t)IMU_HEALTH_STALE_MS) {
                DBG_UART_Printf("[WARN][IMU] ch%u stale: no parser commit for %lums (th=%u)\r\n",
                                (unsigned)ch,
                                (unsigned long)age_ms,
                                (unsigned)IMU_HEALTH_STALE_MS);
                s_h_stale_active[ch] = 1u;
                s_h_last_warn_ms[ch] = t;
            }
        } else {
            /* 已 latch：低于 (STALE - HYST) 才 recovered，减少贴边抖动 */
            if (age_ms < recover_below_ms) {
                DBG_UART_Printf("[WARN][IMU] ch%u link OK (recovered)\r\n", (unsigned)ch);
                s_h_stale_active[ch] = 0u;
            } else if (age_ms > (uint32_t)IMU_HEALTH_STALE_MS &&
                       imu_h_safe_age_ms(t, s_h_last_warn_ms[ch]) >= (uint32_t)IMU_HEALTH_WARN_REPEAT_MS) {
                DBG_UART_Printf("[WARN][IMU] ch%u stale: no parser commit for %lums (th=%u)\r\n",
                                (unsigned)ch,
                                (unsigned long)age_ms,
                                (unsigned)IMU_HEALTH_STALE_MS);
                s_h_last_warn_ms[ch] = t;
            }
        }
    }
}

#else /* !IMU_STREAM_LOG */

void ImuBus_PrintFrame(uint32_t now_ms)
{
    (void)now_ms;
}

void ImuBus_HealthService(uint32_t now_ms)
{
    (void)now_ms;
}

#endif /* IMU_STREAM_LOG */
