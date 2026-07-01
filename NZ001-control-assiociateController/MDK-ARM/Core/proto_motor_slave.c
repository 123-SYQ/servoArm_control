#include "motor_bus_ctrl.h"
#include "proto_motor_slave.h"
#include "mcu_proto.h"
#include "app_config_store.h"
#include "GO-M8010-6.h"
#include "lk_motor.h"
#include "stm32f1xx_hal.h"
#include <string.h>
#include <math.h>

static uint8_t s_session_id;
static uint8_t s_session_owner;
static uint8_t s_estop_applied;
static uint8_t s_last_estop_reason;
static uint8_t s_danger_latched;
static uint8_t s_danger_joint_mask;
static uint16_t s_danger_detail;
static uint8_t s_limit_joint_mask;
static Nz001DangerReportPayload s_danger_report;

typedef struct {
    uint8_t enabled;
    float min_deg;
    float max_deg;
    uint8_t ref_valid;
    float ref_zero_deg;
    float ref_axis[3];
    uint8_t ref_stale;
    uint8_t ref_hint;
    float last_zero_delta_deg;
    float last_axis_delta_deg;
} SlaveSoftLimit_t;

static SlaveSoftLimit_t s_soft_limits[NZ001_JOINT_COUNT];
static AppJointCalibCfg s_joint_calibs[NZ001_JOINT_COUNT];
static uint8_t s_joint_calibs_loaded;
static float s_last_effort_abs[NZ001_JOINT_COUNT];
static float s_danger_hold_raw[NZ001_JOINT_COUNT];
static uint8_t s_danger_hold_valid[NZ001_JOINT_COUNT];
static float s_danger_peer_hold_raw[NZ001_JOINT_COUNT];
static uint8_t s_danger_peer_hold_valid[NZ001_JOINT_COUNT];
static uint8_t s_danger_unload_mask;

typedef struct {
    uint16_t fault_code;
    float raw_deg;
    float rel_deg;
    float limit_min_deg;
    float limit_max_deg;
    float ref_zero_deg;
    float effort_value;
    float effort_prev;
    float effort_limit;
    float temp_c;
    float temp_limit_c;
} SlaveDangerContext_t;

#ifndef AXIS_CAL_MAX_SAMPLES
#define AXIS_CAL_MAX_SAMPLES  20u
#endif
#ifndef AXIS_CAL_MIN_SAMPLES
#define AXIS_CAL_MIN_SAMPLES  3u
#endif
#ifndef AXIS_CAL_PAIR_MIN_DEG
#define AXIS_CAL_PAIR_MIN_DEG  50.0f
#endif
#ifndef AXIS_CAL_PAIR_MAX_DEG
#define AXIS_CAL_PAIR_MAX_DEG  100.0f
#endif
#ifndef AXIS_CAL_MIN_VNORM
#define AXIS_CAL_MIN_VNORM  0.02f
#endif

typedef struct {
    uint8_t active;
    uint8_t joint;
    uint8_t count;
    uint8_t max_samples;
    float motor_deg[AXIS_CAL_MAX_SAMPLES];
    float rel_cp[AXIS_CAL_MAX_SAMPLES][4];
    uint8_t valid[AXIS_CAL_MAX_SAMPLES];
} SlaveAxisCalSession_t;

static SlaveAxisCalSession_t s_axis_cal;

#ifndef HOME_SAMPLE_MAX_AGE_MS
#define HOME_SAMPLE_MAX_AGE_MS      300u
#endif
#ifndef HOME_SAMPLE_MAX_SKEW_MS
#define HOME_SAMPLE_MAX_SKEW_MS      100u
#endif
#ifndef HOME_MOVE_TIMEOUT_MS
#define HOME_MOVE_TIMEOUT_MS       20000u
#endif
#ifndef HOME_VERIFY_TIMEOUT_MS
#define HOME_VERIFY_TIMEOUT_MS     3000u
#endif
#ifndef HOME_SETTLE_MS
#define HOME_SETTLE_MS              300u
#endif
#ifndef HOME_TARGET_ERR_DEG
#define HOME_TARGET_ERR_DEG         4.0f
#endif
#ifndef HOME_CORRECTION_LIMIT_DEG
#define HOME_CORRECTION_LIMIT_DEG  25.0f
#endif
#ifndef HOME_MAX_CORRECTIONS
#define HOME_MAX_CORRECTIONS         2u
#endif

typedef struct {
    uint8_t active;
    uint8_t joint;
    uint8_t state;
    uint8_t reason;
    uint8_t correction_count;
    uint8_t home_mode;
    uint8_t flags;
    uint8_t reserved0;
    float tol_deg;
    float target_raw_deg;
    float current_raw_deg;
    float last_joint_deg;
    uint32_t start_ms;
    uint32_t settle_enter_ms;
    uint32_t verify_deadline_ms;
    uint32_t update_ms;
} SlaveHomeSession_t;

static SlaveHomeSession_t s_home;

static float axis_absf(float x)
{
    return (x >= 0.0f) ? x : -x;
}

static float axis_wrap_diff_deg(float d)
{
    while (d > 180.0f) {
        d -= 360.0f;
    }
    while (d <= -180.0f) {
        d += 360.0f;
    }
    return d;
}

static float axis_vec_norm3(const float v[3])
{
    return sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

static uint8_t axis_vec_normalize3(float v[3])
{
    float n = axis_vec_norm3(v);
    if (n <= 0.000001f) {
        return 0u;
    }
    v[0] /= n;
    v[1] /= n;
    v[2] /= n;
    return 1u;
}

static void axis_quat_conj(const float q[4], float out[4])
{
    out[0] = q[0];
    out[1] = -q[1];
    out[2] = -q[2];
    out[3] = -q[3];
}

static void axis_quat_mul(const float a[4], const float b[4], float out[4])
{
    out[0] = a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3];
    out[1] = a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2];
    out[2] = a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1];
    out[3] = a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0];
}

static uint8_t axis_fit_from_samples(float axis_out[3], float *spread_max_deg, uint8_t *pair_count_out)
{
    float cov[3][3] = {{0.0f}};
    float dirs[(AXIS_CAL_MAX_SAMPLES * (AXIS_CAL_MAX_SAMPLES - 1u)) / 2u][3];
    uint8_t n_dir = 0u;

    for (uint8_t i = 0u; i < s_axis_cal.count; i++) {
        if (s_axis_cal.valid[i] == 0u) {
            continue;
        }
        for (uint8_t j = (uint8_t)(i + 1u); j < s_axis_cal.count; j++) {
            if (s_axis_cal.valid[j] == 0u) {
                continue;
            }
            float dm = axis_absf(axis_wrap_diff_deg(s_axis_cal.motor_deg[j] - s_axis_cal.motor_deg[i]));
            if (dm < AXIS_CAL_PAIR_MIN_DEG || dm > AXIS_CAL_PAIR_MAX_DEG) {
                continue;
            }
            float qi_conj[4];
            float dq[4];
            float v[3];
            float vn;

            axis_quat_conj(s_axis_cal.rel_cp[i], qi_conj);
            axis_quat_mul(s_axis_cal.rel_cp[j], qi_conj, dq);
            v[0] = dq[1];
            v[1] = dq[2];
            v[2] = dq[3];
            vn = axis_vec_norm3(v);
            if (vn < AXIS_CAL_MIN_VNORM || n_dir >= (uint8_t)(sizeof(dirs) / sizeof(dirs[0]))) {
                continue;
            }
            v[0] /= vn;
            v[1] /= vn;
            v[2] /= vn;
            dirs[n_dir][0] = v[0];
            dirs[n_dir][1] = v[1];
            dirs[n_dir][2] = v[2];
            n_dir++;
        }
    }

    if (pair_count_out != NULL) {
        *pair_count_out = n_dir;
    }
    if (n_dir < AXIS_CAL_MIN_SAMPLES) {
        return 0u;
    }

    for (uint8_t k = 0u; k < n_dir; k++) {
        const float *v = dirs[k];
        cov[0][0] += v[0] * v[0];
        cov[0][1] += v[0] * v[1];
        cov[0][2] += v[0] * v[2];
        cov[1][0] += v[1] * v[0];
        cov[1][1] += v[1] * v[1];
        cov[1][2] += v[1] * v[2];
        cov[2][0] += v[2] * v[0];
        cov[2][1] += v[2] * v[1];
        cov[2][2] += v[2] * v[2];
    }

    float axis[3] = {0.0f, 0.0f, 1.0f};
    for (uint8_t it = 0u; it < 8u; it++) {
        float next[3];
        next[0] = cov[0][0] * axis[0] + cov[0][1] * axis[1] + cov[0][2] * axis[2];
        next[1] = cov[1][0] * axis[0] + cov[1][1] * axis[1] + cov[1][2] * axis[2];
        next[2] = cov[2][0] * axis[0] + cov[2][1] * axis[1] + cov[2][2] * axis[2];
        if (!axis_vec_normalize3(next)) {
            return 0u;
        }
        axis[0] = next[0];
        axis[1] = next[1];
        axis[2] = next[2];
    }

    if (axis_out != NULL) {
        axis_out[0] = axis[0];
        axis_out[1] = axis[1];
        axis_out[2] = axis[2];
    }
    if (spread_max_deg != NULL) {
        float spread = 0.0f;
        for (uint8_t k = 0u; k < n_dir; k++) {
            float dot = dirs[k][0] * axis[0] + dirs[k][1] * axis[1] + dirs[k][2] * axis[2];
            if (dot < 0.0f) {
                dot = -dot;
            }
            if (dot > 1.0f) {
                dot = 1.0f;
            }
            float ang = acosf(dot) * (180.0f / 3.1415926f);
            if (ang > spread) {
                spread = ang;
            }
        }
        *spread_max_deg = spread;
    }
    return 1u;
}

static uint8_t axis_quality_grade(uint8_t pair_count, float spread_max_deg)
{
    if (pair_count >= 6u && spread_max_deg <= 15.0f) {
        return 2u;
    }
    if (pair_count >= 3u && spread_max_deg <= 28.0f) {
        return 1u;
    }
    return 0u;
}

#ifndef SOFT_LIMIT_REF_ZERO_WARN_DEG
#define SOFT_LIMIT_REF_ZERO_WARN_DEG   3.0f
#endif
#ifndef SOFT_LIMIT_REF_ZERO_STALE_DEG
#define SOFT_LIMIT_REF_ZERO_STALE_DEG  12.0f
#endif
#ifndef SOFT_LIMIT_REF_AXIS_WARN_DEG
#define SOFT_LIMIT_REF_AXIS_WARN_DEG   8.0f
#endif
#ifndef SOFT_LIMIT_REF_AXIS_STALE_DEG
#define SOFT_LIMIT_REF_AXIS_STALE_DEG  20.0f
#endif

#ifndef DANGER_GO_TORQUE_ABS_NM
#define DANGER_GO_TORQUE_ABS_NM  0.40f
#endif
#ifndef DANGER_GO_TORQUE_SPIKE_NM
#define DANGER_GO_TORQUE_SPIKE_NM 0.35f
#endif
#ifndef DANGER_LK_IQ_ABS_A
#define DANGER_LK_IQ_ABS_A  4.0f
#endif
#ifndef DANGER_LK_IQ_SPIKE_A
#define DANGER_LK_IQ_SPIKE_A  2.0f
#endif
#ifndef DANGER_LK_BUS_CURRENT_MS_A
#define DANGER_LK_BUS_CURRENT_MS_A  6.0f
#endif
#ifndef DANGER_LK_BUS_CURRENT_MS_SPIKE_A
#define DANGER_LK_BUS_CURRENT_MS_SPIKE_A  4.0f
#endif
#ifndef DANGER_SOFT_LIMIT_HOLD_MARGIN_DEG
#define DANGER_SOFT_LIMIT_HOLD_MARGIN_DEG  3.0f
#endif
#ifndef DANGER_EFFORT_RETREAT_DEG
#define DANGER_EFFORT_RETREAT_DEG  5.0f
#endif
#ifndef DANGER_MOTOR_TEMP_LATCH_C
#define DANGER_MOTOR_TEMP_LATCH_C  60.0f
#endif
#ifndef DANGER_TEMP_MIN_VALID_C
#define DANGER_TEMP_MIN_VALID_C   (-10.0f)
#endif

static void normalize_axis3(float axis[3])
{
    float n = axis_vec_norm3(axis);
    if (n <= 1e-6f) {
        return;
    }
    axis[0] /= n;
    axis[1] /= n;
    axis[2] /= n;
}

static float axis_delta_deg_between(const float a[3], const float b[3])
{
    float na[3] = {a[0], a[1], a[2]};
    float nb[3] = {b[0], b[1], b[2]};
    normalize_axis3(na);
    normalize_axis3(nb);
    float dot = na[0] * nb[0] + na[1] * nb[1] + na[2] * nb[2];
    if (dot < 0.0f) {
        dot = -dot;
    }
    if (dot > 1.0f) {
        dot = 1.0f;
    }
    return acosf(dot) * (180.0f / 3.1415926f);
}

static uint8_t soft_limit_status_flags(const SlaveSoftLimit_t *sl)
{
    uint8_t flags = 0u;
    if (sl->enabled != 0u) {
        flags |= NZ001_LIMIT_STATUS_HAS_LIMIT;
    }
    if (sl->ref_stale != 0u) {
        flags |= NZ001_LIMIT_STATUS_REF_STALE;
    } else if (sl->ref_hint != 0u) {
        flags |= NZ001_LIMIT_STATUS_REF_HINT;
    }
    return flags;
}

static void soft_limit_refresh_ref_delta(uint8_t joint,
                                         uint8_t ref_flags,
                                         float ref_zero_deg,
                                         const float ref_axis[3])
{
    SlaveSoftLimit_t *sl;

    if (joint >= NZ001_JOINT_COUNT) {
        return;
    }
    sl = &s_soft_limits[joint];
    sl->ref_hint = 0u;
    sl->ref_stale = 0u;
    sl->last_zero_delta_deg = 0.0f;
    sl->last_axis_delta_deg = 0.0f;

    if (sl->ref_valid == 0u) {
        return;
    }

    if ((ref_flags & NZ001_LIMIT_REF_ZERO_VALID) != 0u) {
        float dz = axis_absf(axis_wrap_diff_deg(ref_zero_deg - sl->ref_zero_deg));
        sl->last_zero_delta_deg = dz;
        if (dz >= SOFT_LIMIT_REF_ZERO_STALE_DEG) {
            sl->ref_stale = 1u;
        } else if (dz >= SOFT_LIMIT_REF_ZERO_WARN_DEG) {
            sl->ref_hint = 1u;
        }
    }

    if ((ref_flags & NZ001_LIMIT_REF_AXIS_VALID) != 0u) {
        float da = axis_delta_deg_between(ref_axis, sl->ref_axis);
        sl->last_axis_delta_deg = da;
        if (da >= SOFT_LIMIT_REF_AXIS_STALE_DEG) {
            sl->ref_stale = 1u;
        } else if (da >= SOFT_LIMIT_REF_AXIS_WARN_DEG) {
            sl->ref_hint = 1u;
        }
    }
}

static void soft_limit_update_reference(uint8_t joint,
                                        uint8_t ref_flags,
                                        float ref_zero_deg,
                                        const float ref_axis[3])
{
    SlaveSoftLimit_t *sl;

    if (joint >= NZ001_JOINT_COUNT) {
        return;
    }
    sl = &s_soft_limits[joint];
    sl->ref_valid = ((ref_flags & (NZ001_LIMIT_REF_AXIS_VALID | NZ001_LIMIT_REF_ZERO_VALID)) != 0u) ? 1u : 0u;
    sl->ref_zero_deg = ref_zero_deg;
    if (ref_axis != NULL) {
        sl->ref_axis[0] = ref_axis[0];
        sl->ref_axis[1] = ref_axis[1];
        sl->ref_axis[2] = ref_axis[2];
    }
    sl->ref_hint = 0u;
    sl->ref_stale = 0u;
    sl->last_zero_delta_deg = 0.0f;
    sl->last_axis_delta_deg = 0.0f;
}

static void soft_limit_reset_runtime_flags(SlaveSoftLimit_t *sl)
{
    if (sl == NULL) {
        return;
    }
    sl->ref_hint = 0u;
    sl->ref_stale = 0u;
    sl->last_axis_delta_deg = 0.0f;
    sl->last_zero_delta_deg = 0.0f;
}

static void soft_limit_suspend_mask(uint8_t joint_mask)
{
    for (uint8_t j = 0u; j < NZ001_JOINT_COUNT; j++) {
        if ((joint_mask & (uint8_t)(1u << j)) == 0u) {
            continue;
        }
        s_soft_limits[j].enabled = NZ001_SOFT_LIMIT_ENABLED_DISABLE;
        soft_limit_reset_runtime_flags(&s_soft_limits[j]);
    }
}

static float soft_limit_motor_rel_deg(const SlaveSoftLimit_t *sl, float motor_raw_deg)
{
    if (sl == NULL || sl->ref_valid == 0u) {
        return motor_raw_deg;
    }
    return axis_wrap_diff_deg(motor_raw_deg - sl->ref_zero_deg);
}

static void danger_report_reset(void)
{
    memset(&s_danger_report, 0, sizeof(s_danger_report));
}

static uint8_t danger_joint_from_mask(uint8_t joint_mask)
{
    for (uint8_t j = 0u; j < NZ001_JOINT_COUNT; j++) {
        if ((joint_mask & (uint8_t)(1u << j)) != 0u) {
            return j;
        }
    }
    return 0xFFu;
}

static float danger_capture_hold_raw(uint8_t joint)
{
    float pos_deg = 0.0f;
    uint8_t valid = 0u;
    uint32_t age_ms = 0u;

    if (joint >= NZ001_JOINT_COUNT) {
        return 0.0f;
    }
    if (MotorBusCtrl_GetFeedbackDegByJoint(joint, &pos_deg, &valid, &age_ms) != 0u &&
        valid != 0u) {
        (void)age_ms;
        return pos_deg;
    }
    return 0.0f;
}

static uint8_t motor_type_in_range(uint8_t type)
{
    return (type >= NZ001_MSG_MOTOR_SET_ONE && type <= NZ001_MSG_MOTOR_DANGER_CLEAR) ||
           (type >= NZ001_MSG_MOTOR_GO_TRAJ_TRACE_SET &&
            type <= NZ001_MSG_MOTOR_GO_TRAJ_TRACE_GET) ||
           (type >= NZ001_MSG_MOTOR_HOME_START &&
            type <= NZ001_MSG_MOTOR_HOME_GET) ||
           (type == NZ001_MSG_ESTOP);
}

static uint8_t state_type_is_query(uint8_t type)
{
    return (type == NZ001_MSG_ROBOT_STATE_GET) ||
           (type == NZ001_MSG_MOTOR_STATE_GET) ||
           (type == NZ001_MSG_MOTOR_PROFILE_GET) ||
           (type == NZ001_MSG_MOTOR_SOFT_LIMIT_GET) ||
           (type == NZ001_MSG_MOTOR_DANGER_REPORT) ||
           (type == NZ001_MSG_IMU_CALIB_GET) ||
           (type == NZ001_MSG_MOTOR_GO_TRAJ_TRACE_GET) ||
           (type == NZ001_MSG_MOTOR_HOME_GET);
}

static uint8_t session_allows(const Nz001Frame *frame)
{
    if (frame->type == NZ001_MSG_ESTOP) {
        return 1u;
    }
    if (s_session_id == 0u) {
        return 1u;
    }
    if (frame->session == 0u || frame->session == s_session_id) {
        return 1u;
    }
    return 0u;
}

static void reply_error(const Nz001Frame *frame, uint16_t err_code, uint16_t detail)
{
    (void)McuProto_SendError(frame->src, frame->type, frame->seq, err_code, detail);
}

static uint8_t guard_motor_cmd(const Nz001Frame *frame, uint16_t expect_len)
{
    if (McuProto_IsEstopLatched() != 0u && frame->type != NZ001_MSG_ESTOP) {
        reply_error(frame, NZ001_ERR_ESTOP_ACTIVE, 0u);
        return 0u;
    }
    if (s_danger_latched != 0u &&
        frame->type != NZ001_MSG_ESTOP &&
        frame->type != NZ001_MSG_MOTOR_DANGER_CLEAR &&
        frame->type != NZ001_MSG_MOTOR_PROFILE_GET &&
        frame->type != NZ001_MSG_MOTOR_SOFT_LIMIT_GET &&
        frame->type != NZ001_MSG_MOTOR_DANGER_REPORT &&
        frame->type != NZ001_MSG_MOTOR_GO_TRAJ_TRACE_SET &&
        frame->type != NZ001_MSG_MOTOR_GO_TRAJ_TRACE_GET) {
        reply_error(frame, NZ001_ERR_DANGER_ACTIVE, s_danger_detail);
        return 0u;
    }
    if (session_allows(frame) == 0u) {
        reply_error(frame, NZ001_ERR_BAD_SESSION, 0u);
        return 0u;
    }
    if (frame->len < expect_len) {
        reply_error(frame, NZ001_ERR_BAD_LEN, expect_len);
        return 0u;
    }
    return 1u;
}

static void apply_estop_all(uint8_t reason)
{
    for (uint8_t j = 0u; j < NZ001_JOINT_COUNT; j++) {
        uint8_t id = Nz001_JointToMotorId(j);
        (void)MotorBusCtrl_SetHoldEnabledById(id, 0u);
    }
    s_estop_applied = 1u;
    s_last_estop_reason = reason;
}

static float danger_wrap_deg_0_360(float deg)
{
    float d = deg;

    while (d < 0.0f) {
        d += 360.0f;
    }
    while (d >= 360.0f) {
        d -= 360.0f;
    }
    return d;
}

static uint8_t danger_sub_is_effort(uint8_t sub_reason)
{
    return (sub_reason >= NZ001_DANGER_SUB_GO_TORQUE_ABS &&
            sub_reason <= NZ001_DANGER_SUB_LK_BUS_CURRENT_SPIKE) ? 1u : 0u;
}

static uint8_t danger_sub_is_temp(uint8_t sub_reason)
{
    return (sub_reason == NZ001_DANGER_SUB_MOTOR_OVERTEMP ||
            sub_reason == NZ001_DANGER_SUB_DRIVER_OVERTEMP) ? 1u : 0u;
}

static uint8_t danger_joint_already_latched(uint8_t joint)
{
    return (s_danger_latched != 0u &&
            (s_danger_joint_mask & (uint8_t)(1u << joint)) != 0u) ? 1u : 0u;
}

static uint8_t danger_read_joint_temp_c(uint8_t joint, int8_t *temp_out)
{
    uint8_t id = Nz001_JointToMotorId(joint);

    if (temp_out == NULL || joint >= NZ001_JOINT_COUNT) {
        return 0u;
    }

    if (joint <= 1u) {
        M8010_Status_t st;
        if (M8010_GetLastStatus(id, &st) != 0u && st.valid != 0u) {
            *temp_out = st.temp_c;
            return 1u;
        }
        return 0u;
    }

    {
        LK_Status_t st;
        if (LK_GetLastStatus(id, &st) == 0u) {
            return 0u;
        }
        if (st.valid != 0u) {
            *temp_out = st.temp;
            return 1u;
        }
        if (st.status1_valid != 0u) {
            *temp_out = st.temp;
            return 1u;
        }
    }
    return 0u;
}

static uint8_t lk_status1_fresh(const LK_Status_t *st, uint32_t now_ms)
{
    if (st == NULL || st->status1_valid == 0u) {
        return 0u;
    }
    if (st->status1_tick_ms > now_ms) {
        return 0u;
    }
    return ((now_ms - st->status1_tick_ms) <= (uint32_t)NZ001_MOTOR_FEEDBACK_STALE_MS) ? 1u : 0u;
}

static float danger_clamp_hold_raw(uint8_t joint, float raw_deg);

static float danger_read_effort_abs(uint8_t joint)
{
    MotorEffortKind_t kind;
    uint8_t fresh = 0u;
    float effort = MotorEffort_ReadSigned(joint, &kind, &fresh);

    (void)kind;
    if (fresh != 0u) {
        return axis_absf(effort);
    }
    return s_last_effort_abs[joint];
}

static float danger_rel_to_raw(float ref_zero_deg, float rel_deg)
{
    return danger_wrap_deg_0_360(ref_zero_deg + rel_deg);
}

static float danger_clamp_hold_raw(uint8_t joint, float raw_deg)
{
    const SlaveSoftLimit_t *sl;
    float rel;
    float lo;
    float hi;
    float margin = DANGER_SOFT_LIMIT_HOLD_MARGIN_DEG;

    if (joint >= NZ001_JOINT_COUNT) {
        return danger_wrap_deg_0_360(raw_deg);
    }
    sl = &s_soft_limits[joint];
    if (sl->enabled == 0u || sl->ref_valid == 0u) {
        return danger_wrap_deg_0_360(raw_deg);
    }

    rel = soft_limit_motor_rel_deg(sl, raw_deg);
    lo = sl->min_deg + margin;
    hi = sl->max_deg - margin;
    if (hi < lo) {
        return danger_wrap_deg_0_360(raw_deg);
    }
    if (rel < lo) {
        rel = lo;
    }
    if (rel > hi) {
        rel = hi;
    }
    return danger_rel_to_raw(sl->ref_zero_deg, rel);
}

static void danger_apply_ctx_to_report(const SlaveDangerContext_t *ctx)
{
    if (ctx == NULL) {
        return;
    }
    s_danger_report.fault_code = ctx->fault_code;
    s_danger_report.raw_deg = ctx->raw_deg;
    s_danger_report.rel_deg = ctx->rel_deg;
    s_danger_report.limit_min_deg = ctx->limit_min_deg;
    s_danger_report.limit_max_deg = ctx->limit_max_deg;
    s_danger_report.ref_zero_deg = ctx->ref_zero_deg;
    s_danger_report.effort_value = ctx->effort_value;
    s_danger_report.effort_prev = ctx->effort_prev;
    s_danger_report.effort_limit = ctx->effort_limit;
    s_danger_report.temp_c = ctx->temp_c;
    s_danger_report.temp_limit_c = ctx->temp_limit_c;
}

static void danger_fill_report_meta(uint8_t joint)
{
    uint8_t action = NZ001_DANGER_ACT_NONE;

    s_danger_report.report_ver = NZ001_DANGER_REPORT_VER;
    s_danger_report.motion_dir = MOTOR_MOTION_DIR_UNKNOWN;
    s_danger_report.reserved0 = 0u;

    if (joint < NZ001_JOINT_COUNT) {
        s_danger_report.motion_dir = MotorBusCtrl_MotionEffectiveDir(joint);
    }

    if (joint < NZ001_JOINT_COUNT &&
        (s_danger_unload_mask & (uint8_t)(1u << joint)) != 0u) {
        action = NZ001_DANGER_ACT_UNLOAD;
        s_danger_report.hold_target_raw_deg = s_danger_report.hold_raw_deg;
    } else if (joint < NZ001_JOINT_COUNT && s_danger_hold_valid[joint] != 0u) {
        action = NZ001_DANGER_ACT_HOLD;
        if (danger_sub_is_effort(s_danger_report.sub_reason) != 0u &&
            axis_absf(s_danger_report.hold_target_raw_deg - s_danger_report.hold_raw_deg) >= 0.05f) {
            action = (uint8_t)(action | NZ001_DANGER_ACT_RETREAT);
        }
    }

    s_danger_report.action_flags = action;
}

static void danger_build_ctx_for_joint(uint8_t joint, SlaveDangerContext_t *out)
{
    const SlaveSoftLimit_t *sl;
    float pos_deg = 0.0f;
    uint8_t valid = 0u;
    uint32_t age_ms = 0u;

    if (out == NULL || joint >= NZ001_JOINT_COUNT) {
        return;
    }

    memset(out, 0, sizeof(*out));
    sl = &s_soft_limits[joint];
    (void)MotorBusCtrl_GetFeedbackDegByJoint(joint, &pos_deg, &valid, &age_ms);
    (void)age_ms;
    out->raw_deg = pos_deg;
    out->limit_min_deg = sl->min_deg;
    out->limit_max_deg = sl->max_deg;
    out->ref_zero_deg = sl->ref_zero_deg;
    if (sl->ref_valid != 0u) {
        out->rel_deg = soft_limit_motor_rel_deg(sl, pos_deg);
    } else {
        out->rel_deg = pos_deg;
    }
}

static uint8_t danger_infer_limit_sub_reason(const SlaveDangerContext_t *ctx)
{
    if (ctx == NULL) {
        return NZ001_DANGER_SUB_LIMIT_REF_STALE;
    }
    if (ctx->rel_deg > ctx->limit_max_deg) {
        return NZ001_DANGER_SUB_LIMIT_RUNTIME_MAX;
    }
    if (ctx->rel_deg < ctx->limit_min_deg) {
        return NZ001_DANGER_SUB_LIMIT_RUNTIME_MIN;
    }
    return NZ001_DANGER_SUB_LIMIT_REF_STALE;
}

static float danger_compute_hold_raw(uint8_t joint,
                                     uint8_t reason,
                                     uint8_t sub_reason,
                                     const SlaveDangerContext_t *ctx)
{
    float margin = DANGER_SOFT_LIMIT_HOLD_MARGIN_DEG;
    float rel_target;
    float lo;
    float hi;
    const SlaveSoftLimit_t *sl;

    if (joint >= NZ001_JOINT_COUNT) {
        return 0.0f;
    }

    sl = &s_soft_limits[joint];

    if (reason == NZ001_ESTOP_SOFT_LIMIT) {
        if (sub_reason == NZ001_DANGER_SUB_LIMIT_RUNTIME_MAX ||
            sub_reason == NZ001_DANGER_SUB_LIMIT_CMD_MAX) {
            rel_target = (ctx != NULL) ? (ctx->limit_max_deg - margin) : (sl->max_deg - margin);
            lo = (ctx != NULL) ? (ctx->limit_min_deg + margin) : (sl->min_deg + margin);
            hi = (ctx != NULL) ? (ctx->limit_max_deg - margin) : (sl->max_deg - margin);
        } else if (sub_reason == NZ001_DANGER_SUB_LIMIT_RUNTIME_MIN ||
                   sub_reason == NZ001_DANGER_SUB_LIMIT_CMD_MIN) {
            rel_target = (ctx != NULL) ? (ctx->limit_min_deg + margin) : (sl->min_deg + margin);
            lo = (ctx != NULL) ? (ctx->limit_min_deg + margin) : (sl->min_deg + margin);
            hi = (ctx != NULL) ? (ctx->limit_max_deg - margin) : (sl->max_deg - margin);
        } else {
            if (ctx != NULL) {
                return danger_wrap_deg_0_360(ctx->raw_deg);
            }
            return danger_wrap_deg_0_360(danger_capture_hold_raw(joint));
        }

        if (hi < lo) {
            rel_target = (ctx != NULL)
                             ? ((ctx->limit_min_deg + ctx->limit_max_deg) * 0.5f)
                             : ((sl->min_deg + sl->max_deg) * 0.5f);
        } else {
            if (rel_target < lo) {
                rel_target = lo;
            }
            if (rel_target > hi) {
                rel_target = hi;
            }
        }

        if (ctx != NULL) {
            return danger_rel_to_raw(ctx->ref_zero_deg, rel_target);
        }
        if (sl->ref_valid != 0u) {
            return danger_rel_to_raw(sl->ref_zero_deg, rel_target);
        }
        if (ctx != NULL) {
            return danger_wrap_deg_0_360(ctx->raw_deg);
        }
        return danger_wrap_deg_0_360(danger_capture_hold_raw(joint));
    }

    if (danger_sub_is_effort(sub_reason) != 0u) {
        float raw = (ctx != NULL) ? ctx->raw_deg : danger_capture_hold_raw(joint);
        int8_t dir = MotorBusCtrl_MotionEffectiveDir(joint);

        if (dir != MOTOR_MOTION_DIR_UNKNOWN) {
            float retreat = raw - ((float)dir * DANGER_EFFORT_RETREAT_DEG);
            return danger_clamp_hold_raw(joint, danger_wrap_deg_0_360(retreat));
        }
        return danger_wrap_deg_0_360(raw);
    }

    if (ctx != NULL) {
        return danger_wrap_deg_0_360(ctx->raw_deg);
    }
    return danger_wrap_deg_0_360(danger_capture_hold_raw(joint));
}

static void danger_plan_hold_for_joint(uint8_t joint,
                                       uint8_t reason,
                                       uint8_t sub_reason,
                                       const SlaveDangerContext_t *ctx)
{
    if (joint >= NZ001_JOINT_COUNT || s_danger_hold_valid[joint] != 0u) {
        return;
    }

    if (danger_sub_is_effort(sub_reason) != 0u &&
        MotorBusCtrl_MotionShouldUnloadOnEffort(joint) != 0u) {
        s_danger_unload_mask |= (uint8_t)(1u << joint);
        return;
    }

    if (danger_sub_is_temp(sub_reason) != 0u) {
        s_danger_unload_mask |= (uint8_t)(1u << joint);
        return;
    }

    s_danger_hold_raw[joint] = danger_compute_hold_raw(joint, reason, sub_reason, ctx);
    s_danger_hold_valid[joint] = 1u;
}

static void danger_plan_hold_mask(uint8_t joint_mask,
                                  uint8_t primary_joint,
                                  uint8_t reason,
                                  uint8_t sub_reason,
                                  const SlaveDangerContext_t *ctx)
{
    SlaveDangerContext_t local;
    uint8_t j;
    uint8_t sub_j;

    for (j = 0u; j < NZ001_JOINT_COUNT; j++) {
        if ((joint_mask & (uint8_t)(1u << j)) == 0u) {
            continue;
        }
        if (j == primary_joint && ctx != NULL) {
            danger_plan_hold_for_joint(j, reason, sub_reason, ctx);
        } else {
            danger_build_ctx_for_joint(j, &local);
            sub_j = sub_reason;
            if (reason == NZ001_ESTOP_SOFT_LIMIT) {
                sub_j = danger_infer_limit_sub_reason(&local);
            }
            danger_plan_hold_for_joint(j, reason, sub_j, &local);
        }
    }
}

static void danger_snapshot_peer_holds(uint8_t joint_mask)
{
    for (uint8_t j = 0u; j < NZ001_JOINT_COUNT; j++) {
        uint8_t id = Nz001_JointToMotorId(j);
        float pos_deg = 0.0f;
        float target_deg = 0.0f;
        uint8_t fb_valid = 0u;
        uint32_t age_ms = 0u;

        if ((joint_mask & (uint8_t)(1u << j)) != 0u ||
            s_danger_peer_hold_valid[j] != 0u) {
            continue;
        }

        if (MotorBusCtrl_GetFeedbackDegByJoint(j, &pos_deg, &fb_valid, &age_ms) != 0u &&
            fb_valid != 0u) {
            s_danger_peer_hold_raw[j] = danger_wrap_deg_0_360(pos_deg);
        } else if (MotorBusCtrl_GetTargetDegById(id, &target_deg) != 0u) {
            s_danger_peer_hold_raw[j] = danger_wrap_deg_0_360(target_deg);
        } else {
            s_danger_peer_hold_raw[j] = 0.0f;
        }
        (void)age_ms;
        s_danger_peer_hold_valid[j] = 1u;
        (void)MotorBusCtrl_SetTargetDegById(id, s_danger_peer_hold_raw[j]);
    }
}

static void danger_push_notify_main(void)
{
    if (s_danger_report.valid == 0u) {
        return;
    }
    (void)McuProto_Send(NZ001_NODE_MAIN,
                        NZ001_MSG_MOTOR_DANGER_REPORT,
                        (uint8_t)(NZ001_FLG_URGENT | NZ001_FLG_STREAM),
                        0u,
                        &s_danger_report,
                        (uint16_t)sizeof(s_danger_report));
}

static void apply_danger_hold_fixed(void)
{
    for (uint8_t j = 0u; j < NZ001_JOINT_COUNT; j++) {
        uint8_t id = Nz001_JointToMotorId(j);

        if ((s_danger_joint_mask & (uint8_t)(1u << j)) == 0u) {
            continue;
        }

        if ((s_danger_unload_mask & (uint8_t)(1u << j)) != 0u) {
            (void)MotorBusCtrl_SetHoldEnabledById(id, 0u);
            MotorBusCtrl_ClearMotionIntent(j);
            continue;
        }

        if (s_danger_hold_valid[j] != 0u) {
            (void)MotorBusCtrl_SetTargetDegById(id, s_danger_hold_raw[j]);
        }
        (void)MotorBusCtrl_SetHoldEnabledById(id, 1u);
    }
}

static void latch_danger_ex(uint8_t reason,
                            uint8_t joint_mask,
                            uint8_t joint,
                            uint8_t sub_reason,
                            uint16_t detail,
                            const SlaveDangerContext_t *ctx)
{
    if (joint >= NZ001_JOINT_COUNT) {
        joint = danger_joint_from_mask(joint_mask);
    }
    if (detail == 0u && joint < NZ001_JOINT_COUNT) {
        detail = NZ001_DANGER_DETAIL_MAKE(joint, sub_reason);
    }

    if (s_danger_latched != 0u) {
        s_danger_joint_mask |= joint_mask;
        s_danger_detail = detail;
        s_last_estop_reason = reason;
        danger_plan_hold_mask(joint_mask, joint, reason, sub_reason, ctx);
        s_danger_report.joint = joint;
        s_danger_report.reason = reason;
        s_danger_report.sub_reason = sub_reason;
        s_danger_report.detail = detail;
        danger_apply_ctx_to_report(ctx);
        if (joint < NZ001_JOINT_COUNT && s_danger_hold_valid[joint] != 0u) {
            s_danger_report.hold_target_raw_deg = s_danger_hold_raw[joint];
        } else if (joint < NZ001_JOINT_COUNT &&
                   (s_danger_unload_mask & (uint8_t)(1u << joint)) != 0u) {
            s_danger_report.hold_target_raw_deg = s_danger_report.hold_raw_deg;
        }
        danger_fill_report_meta(joint);
        apply_danger_hold_fixed();
        return;
    }

    s_danger_latched = 1u;
    s_danger_joint_mask = joint_mask;
    s_danger_detail = detail;
    s_danger_unload_mask = 0u;
    s_last_estop_reason = reason;

    danger_report_reset();
    s_danger_report.valid = 1u;
    s_danger_report.reason = reason;
    s_danger_report.joint = joint;
    s_danger_report.sub_reason = sub_reason;
    s_danger_report.detail = detail;
    s_danger_report.tick_ms = HAL_GetTick();
    if (ctx != NULL) {
        s_danger_report.fault_code = ctx->fault_code;
        s_danger_report.raw_deg = ctx->raw_deg;
        s_danger_report.rel_deg = ctx->rel_deg;
        s_danger_report.limit_min_deg = ctx->limit_min_deg;
        s_danger_report.limit_max_deg = ctx->limit_max_deg;
        s_danger_report.ref_zero_deg = ctx->ref_zero_deg;
        s_danger_report.effort_value = ctx->effort_value;
        s_danger_report.effort_prev = ctx->effort_prev;
        s_danger_report.effort_limit = ctx->effort_limit;
        s_danger_report.temp_c = ctx->temp_c;
        s_danger_report.temp_limit_c = ctx->temp_limit_c;
    }
    danger_snapshot_peer_holds(joint_mask);
    danger_plan_hold_mask(joint_mask, joint, reason, sub_reason, ctx);
    s_danger_report.hold_raw_deg = danger_capture_hold_raw(joint);
    if (joint < NZ001_JOINT_COUNT && s_danger_hold_valid[joint] != 0u) {
        s_danger_report.hold_target_raw_deg = s_danger_hold_raw[joint];
    } else {
        s_danger_report.hold_target_raw_deg = s_danger_report.hold_raw_deg;
    }
    danger_fill_report_meta(joint);

    apply_danger_hold_fixed();
    danger_push_notify_main();
}

static void clear_danger(uint8_t suspend_limits)
{
    uint8_t suspend_mask = s_limit_joint_mask;
    if (s_danger_report.valid != 0u &&
        s_danger_report.reason == NZ001_ESTOP_SOFT_LIMIT) {
        suspend_mask |= s_danger_joint_mask;
    }
    if (suspend_limits != 0u && suspend_mask != 0u) {
        soft_limit_suspend_mask(suspend_mask);
    }
    s_danger_latched = 0u;
    s_danger_joint_mask = 0u;
    s_danger_detail = 0u;
    s_danger_unload_mask = 0u;
    s_limit_joint_mask = 0u;
    memset(s_danger_hold_raw, 0, sizeof(s_danger_hold_raw));
    memset(s_danger_hold_valid, 0, sizeof(s_danger_hold_valid));
    memset(s_danger_peer_hold_raw, 0, sizeof(s_danger_peer_hold_raw));
    memset(s_danger_peer_hold_valid, 0, sizeof(s_danger_peer_hold_valid));
    danger_report_reset();
    for (uint8_t j = 0u; j < NZ001_JOINT_COUNT; j++) {
        s_last_effort_abs[j] = danger_read_effort_abs(j);
    }
}

static void soft_limit_fill_report(uint8_t joint, Nz001SoftLimitReportPayload *out)
{
    const SlaveSoftLimit_t *sl;

    if (out == NULL || joint >= NZ001_JOINT_COUNT) {
        return;
    }
    sl = &s_soft_limits[joint];
    memset(out, 0, sizeof(*out));
    out->joint = joint;
    out->enabled = sl->enabled;
    out->status_flags = soft_limit_status_flags(sl);
    out->min_deg = sl->min_deg;
    out->max_deg = sl->max_deg;
    out->ref_zero_deg = sl->ref_zero_deg;
    out->ref_axis[0] = sl->ref_axis[0];
    out->ref_axis[1] = sl->ref_axis[1];
    out->ref_axis[2] = sl->ref_axis[2];
    out->zero_delta_deg = sl->last_zero_delta_deg;
    out->axis_delta_deg = sl->last_axis_delta_deg;
}

static uint8_t soft_limit_persist_save(void)
{
    AppSoftLimitJointCfg cfg[NZ001_JOINT_COUNT];
    for (uint8_t j = 0u; j < NZ001_JOINT_COUNT; j++) {
        cfg[j].enabled = s_soft_limits[j].enabled;
        cfg[j].ref_valid = s_soft_limits[j].ref_valid;
        cfg[j].reserved[0] = 0u;
        cfg[j].reserved[1] = 0u;
        cfg[j].min_deg = s_soft_limits[j].min_deg;
        cfg[j].max_deg = s_soft_limits[j].max_deg;
        cfg[j].ref_zero_deg = s_soft_limits[j].ref_zero_deg;
        cfg[j].ref_axis[0] = s_soft_limits[j].ref_axis[0];
        cfg[j].ref_axis[1] = s_soft_limits[j].ref_axis[1];
        cfg[j].ref_axis[2] = s_soft_limits[j].ref_axis[2];
    }
    return AppConfig_SaveSoftLimitConfig(cfg);
}

static void soft_limit_persist_load(void)
{
    AppSoftLimitJointCfg cfg[NZ001_JOINT_COUNT];
    if (AppConfig_LoadSoftLimitConfig(cfg) == 0u) {
        return;
    }
    for (uint8_t j = 0u; j < NZ001_JOINT_COUNT; j++) {
        s_soft_limits[j].enabled = cfg[j].enabled ? 1u : 0u;
        s_soft_limits[j].min_deg = cfg[j].min_deg;
        s_soft_limits[j].max_deg = cfg[j].max_deg;
        s_soft_limits[j].ref_valid = cfg[j].ref_valid ? 1u : 0u;
        s_soft_limits[j].ref_zero_deg = cfg[j].ref_zero_deg;
        s_soft_limits[j].ref_axis[0] = cfg[j].ref_axis[0];
        s_soft_limits[j].ref_axis[1] = cfg[j].ref_axis[1];
        s_soft_limits[j].ref_axis[2] = cfg[j].ref_axis[2];
        s_soft_limits[j].ref_stale = 0u;
        s_soft_limits[j].ref_hint = 0u;
    }
}

static uint8_t handle_soft_limit_set(const Nz001Frame *frame)
{
    const Nz001SoftLimitSetPayload *p;
    Nz001SoftLimitReportPayload rep;

    if (guard_motor_cmd(frame, (uint16_t)sizeof(Nz001SoftLimitSetPayload)) == 0u) {
        return 1u;
    }
    p = (const Nz001SoftLimitSetPayload *)frame->payload;
    if (p->joint >= NZ001_JOINT_COUNT) {
        reply_error(frame, NZ001_ERR_JOINT_RANGE, p->joint);
        return 1u;
    }

    if (p->enabled == NZ001_SOFT_LIMIT_ENABLED_REF_UPDATE) {
        soft_limit_refresh_ref_delta(p->joint, p->ref_flags, p->ref_zero_deg, p->ref_axis);
    } else if (p->enabled == NZ001_SOFT_LIMIT_ENABLED_RESUME) {
        SlaveSoftLimit_t *sl = &s_soft_limits[p->joint];
        if (sl->max_deg <= sl->min_deg || sl->ref_valid == 0u) {
            reply_error(frame, NZ001_ERR_SOFT_LIMIT, p->joint);
            return 1u;
        }
        sl->enabled = NZ001_SOFT_LIMIT_ENABLED_ENABLE;
        if ((p->ref_flags & NZ001_LIMIT_REF_ZERO_VALID) != 0u) {
            soft_limit_update_reference(p->joint, p->ref_flags, p->ref_zero_deg, p->ref_axis);
        } else {
            soft_limit_reset_runtime_flags(sl);
        }
    } else if (p->enabled == NZ001_SOFT_LIMIT_ENABLED_SAMPLE) {
        SlaveSoftLimit_t *sl = &s_soft_limits[p->joint];
        uint8_t prev_en = sl->enabled;

        if (p->max_deg <= p->min_deg) {
            reply_error(frame, NZ001_ERR_SOFT_LIMIT, p->joint);
            return 1u;
        }
        if ((p->ref_flags & NZ001_LIMIT_REF_ZERO_VALID) == 0u) {
            reply_error(frame, NZ001_ERR_SOFT_LIMIT, p->joint);
            return 1u;
        }
        sl->min_deg = p->min_deg;
        sl->max_deg = p->max_deg;
        soft_limit_update_reference(p->joint, p->ref_flags, p->ref_zero_deg, p->ref_axis);
        sl->enabled = prev_en;
    } else {
        if (p->enabled == NZ001_SOFT_LIMIT_ENABLED_ENABLE) {
            if (p->max_deg <= p->min_deg) {
                reply_error(frame, NZ001_ERR_SOFT_LIMIT, p->joint);
                return 1u;
            }
            if ((p->ref_flags & NZ001_LIMIT_REF_ZERO_VALID) == 0u) {
                reply_error(frame, NZ001_ERR_SOFT_LIMIT, p->joint);
                return 1u;
            }
            s_soft_limits[p->joint].enabled = NZ001_SOFT_LIMIT_ENABLED_ENABLE;
            s_soft_limits[p->joint].min_deg = p->min_deg;
            s_soft_limits[p->joint].max_deg = p->max_deg;
            soft_limit_update_reference(p->joint, p->ref_flags, p->ref_zero_deg, p->ref_axis);
        } else if (p->enabled == NZ001_SOFT_LIMIT_ENABLED_DISABLE) {
            s_soft_limits[p->joint].enabled = NZ001_SOFT_LIMIT_ENABLED_DISABLE;
            soft_limit_reset_runtime_flags(&s_soft_limits[p->joint]);
        } else {
            reply_error(frame, NZ001_ERR_SOFT_LIMIT, p->enabled);
            return 1u;
        }
    }

    soft_limit_fill_report(p->joint, &rep);
    (void)McuProto_Send(frame->src,
                        NZ001_MSG_MOTOR_SOFT_LIMIT_REPORT,
                        NZ001_FLG_RESP,
                        0u,
                        &rep,
                        (uint16_t)sizeof(rep));
    return 1u;
}

static uint8_t handle_soft_limit_get(const Nz001Frame *frame)
{
    const Nz001SoftLimitGetPayload *p;
    Nz001SoftLimitReportPayload rep;

    if (guard_motor_cmd(frame, (uint16_t)sizeof(Nz001SoftLimitGetPayload)) == 0u) {
        return 1u;
    }
    p = (const Nz001SoftLimitGetPayload *)frame->payload;
    if (p->joint >= NZ001_JOINT_COUNT) {
        reply_error(frame, NZ001_ERR_JOINT_RANGE, p->joint);
        return 1u;
    }
    soft_limit_fill_report(p->joint, &rep);
    (void)McuProto_Send(frame->src,
                        NZ001_MSG_MOTOR_SOFT_LIMIT_REPORT,
                        NZ001_FLG_RESP,
                        0u,
                        &rep,
                        (uint16_t)sizeof(rep));
    return 1u;
}

static uint8_t handle_soft_limit_save(const Nz001Frame *frame)
{
    if (guard_motor_cmd(frame, 0u) == 0u) {
        return 1u;
    }
    if (soft_limit_persist_save() == 0u) {
        reply_error(frame, NZ001_ERR_UNSUPPORTED, 0u);
        return 1u;
    }
    return 1u;
}

static uint8_t handle_danger_get(const Nz001Frame *frame)
{
    if (guard_motor_cmd(frame, 0u) == 0u) {
        return 1u;
    }
    (void)McuProto_Send(frame->src,
                        NZ001_MSG_MOTOR_DANGER_REPORT,
                        NZ001_FLG_RESP,
                        0u,
                        &s_danger_report,
                        (uint16_t)sizeof(s_danger_report));
    return 1u;
}

static uint8_t handle_danger_set(const Nz001Frame *frame)
{
    uint8_t reason = NZ001_ESTOP_SLAVE_PROTECT;
    uint8_t joint = 0xFFu;
    uint16_t detail = 0u;
    uint8_t sub_reason = NZ001_DANGER_SUB_MANUAL_SET;
    if (frame->len >= sizeof(Nz001DangerSetPayload)) {
        const Nz001DangerSetPayload *p = (const Nz001DangerSetPayload *)frame->payload;
        reason = p->reason;
        joint = p->joint;
        detail = p->detail;
        sub_reason = NZ001_DANGER_DETAIL_SUB(detail);
        if (sub_reason == NZ001_DANGER_SUB_NONE) {
            sub_reason = NZ001_DANGER_SUB_MANUAL_SET;
        }
    }
    if (joint < NZ001_JOINT_COUNT) {
        latch_danger_ex(reason, (uint8_t)(1u << joint), joint, sub_reason, detail, NULL);
    } else {
        latch_danger_ex(reason, 0x3Fu, joint, sub_reason, detail, NULL);
    }
    return 1u;
}

static uint8_t handle_danger_clear(const Nz001Frame *frame)
{
    if (guard_motor_cmd(frame, 0u) == 0u) {
        return 1u;
    }
    clear_danger(1u);
    return 1u;
}

static float home_wrap_deg_0_360(float deg)
{
    float d = deg;

    while (d < 0.0f) {
        d += 360.0f;
    }
    while (d >= 360.0f) {
        d -= 360.0f;
    }
    return d;
}

static uint8_t home_sample_fresh(uint16_t parent_age_ms,
                                 uint16_t child_age_ms,
                                 uint16_t skew_ms)
{
    if (parent_age_ms > (uint16_t)HOME_SAMPLE_MAX_AGE_MS ||
        child_age_ms > (uint16_t)HOME_SAMPLE_MAX_AGE_MS) {
        return 0u;
    }
    if (skew_ms > (uint16_t)HOME_SAMPLE_MAX_SKEW_MS) {
        return 0u;
    }
    return 1u;
}

static uint8_t home_get_motor_raw(uint8_t joint, float *raw_out)
{
    float pos_deg = 0.0f;
    uint8_t valid = 0u;
    uint32_t age_ms = 0u;

    if (raw_out == NULL || joint >= NZ001_JOINT_COUNT) {
        return 0u;
    }
    if (MotorBusCtrl_GetFeedbackDegByJoint(joint, &pos_deg, &valid, &age_ms) == 0u ||
        valid == 0u ||
        age_ms > (uint32_t)NZ001_MOTOR_FEEDBACK_STALE_MS) {
        return 0u;
    }
    *raw_out = pos_deg;
    return 1u;
}

static uint8_t home_joint_step_to_motor_delta(uint8_t joint,
                                              float joint_step_deg,
                                              float *motor_delta_out)
{
    float display_gain;
    float raw_step_deg;
    const AppJointCalibCfg *c;

    if (motor_delta_out == NULL || joint >= NZ001_JOINT_COUNT || s_joint_calibs_loaded == 0u) {
        return 0u;
    }
    c = &s_joint_calibs[joint];
    if (c->axis_valid == 0u || c->zero_valid == 0u || c->sign == 0) {
        return 0u;
    }
    display_gain = ((float)c->sign) * c->scale;
    if (axis_absf(display_gain) < 0.05f ||
        axis_absf(c->raw_per_motor_gain) < 0.05f) {
        return 0u;
    }
    raw_step_deg = joint_step_deg / display_gain;
    *motor_delta_out = raw_step_deg / c->raw_per_motor_gain;
    return 1u;
}

static void home_set_terminal(uint8_t state, uint8_t reason)
{
    s_home.active = 0u;
    s_home.state = state;
    s_home.reason = reason;
    s_home.update_ms = HAL_GetTick();
}

static void home_emit_report(const Nz001Frame *frame)
{
    Nz001MotorHomeReportPayload rep;

    memset(&rep, 0, sizeof(rep));
    rep.joint = s_home.joint;
    rep.state = s_home.state;
    rep.reason = s_home.reason;
    rep.correction_count = s_home.correction_count;
    rep.flags = s_home.flags;
    rep.home_mode = s_home.home_mode;
    rep.tol_deg = s_home.tol_deg;
    rep.target_raw_deg = s_home.target_raw_deg;
    rep.current_raw_deg = s_home.current_raw_deg;
    rep.last_joint_deg = s_home.last_joint_deg;
    rep.start_ms = s_home.start_ms;
    rep.update_ms = s_home.update_ms;

    (void)McuProto_Send(frame->src,
                        NZ001_MSG_MOTOR_HOME_REPORT,
                        NZ001_FLG_RESP,
                        0u,
                        &rep,
                        (uint16_t)sizeof(rep));
}

static uint8_t handle_home_start(const Nz001Frame *frame)
{
    const Nz001MotorHomeStartPayload *p;
    uint8_t motor_id;
    float motor_raw;
    float motor_delta;
    float target_raw;
    uint8_t mode;

    if (guard_motor_cmd(frame, (uint16_t)sizeof(Nz001MotorHomeStartPayload)) == 0u) {
        return 1u;
    }
    p = (const Nz001MotorHomeStartPayload *)frame->payload;
    if (p->joint >= NZ001_JOINT_COUNT ||
        Nz001_ResolveMotorId(p->joint, 0u, &motor_id) == 0u) {
        reply_error(frame, NZ001_ERR_JOINT_RANGE, p->joint);
        return 1u;
    }
    if (p->tol_deg <= 0.0f || p->tol_deg > 10.0f) {
        reply_error(frame, NZ001_ERR_UNSUPPORTED, 1u);
        return 1u;
    }
    if (home_sample_fresh(p->parent_age_ms, p->child_age_ms, p->skew_ms) == 0u) {
        reply_error(frame, NZ001_ERR_IMU_STALE, p->joint);
        return 1u;
    }
    if (home_joint_step_to_motor_delta(p->joint, -p->joint_deg, &motor_delta) == 0u) {
        reply_error(frame, NZ001_ERR_UNSUPPORTED, p->joint);
        return 1u;
    }
    if (home_get_motor_raw(p->joint, &motor_raw) == 0u) {
        reply_error(frame, NZ001_ERR_MOTOR_OFFLINE, motor_id);
        return 1u;
    }

    mode = p->mode;
    if (mode >= MOTOR_MODE_PROFILE_COUNT) {
        mode = (uint8_t)(MOTOR_MODE_PROFILE_COUNT - 1u);
    }
    target_raw = home_wrap_deg_0_360(motor_raw + motor_delta);
    if (MotorBusCtrl_SetCommandById(motor_id, target_raw, mode) == 0u) {
        reply_error(frame, NZ001_ERR_MOTOR_OFFLINE, motor_id);
        return 1u;
    }

    memset(&s_home, 0, sizeof(s_home));
    s_home.active = 1u;
    s_home.joint = p->joint;
    s_home.state = NZ001_HOME_STATE_MOVING;
    s_home.reason = NZ001_HOME_REASON_NONE;
    s_home.home_mode = mode;
    s_home.flags = NZ001_HOME_FLAG_TARGET_VALID | NZ001_HOME_FLAG_SAMPLE_FRESH;
    if (p->skew_ms <= (uint16_t)HOME_SAMPLE_MAX_SKEW_MS) {
        s_home.flags |= NZ001_HOME_FLAG_SAMPLE_SKEW_OK;
    }
    s_home.tol_deg = p->tol_deg;
    s_home.target_raw_deg = target_raw;
    s_home.current_raw_deg = motor_raw;
    s_home.last_joint_deg = p->joint_deg;
    s_home.start_ms = HAL_GetTick();
    s_home.update_ms = s_home.start_ms;
    return 1u;
}

static uint8_t handle_home_sample(const Nz001Frame *frame)
{
    const Nz001MotorHomeSamplePayload *p;
    float motor_raw;
    float motor_delta;
    float target_raw;
    uint8_t motor_id;

    if (guard_motor_cmd(frame, (uint16_t)sizeof(Nz001MotorHomeSamplePayload)) == 0u) {
        return 1u;
    }
    p = (const Nz001MotorHomeSamplePayload *)frame->payload;
    if (p->joint >= NZ001_JOINT_COUNT) {
        reply_error(frame, NZ001_ERR_JOINT_RANGE, p->joint);
        return 1u;
    }
    if (s_home.state != NZ001_HOME_STATE_VERIFY_WAIT_SAMPLE ||
        s_home.active == 0u ||
        s_home.joint != p->joint) {
        reply_error(frame, NZ001_ERR_DEV_NOT_ACTIVE, p->joint);
        return 1u;
    }
    if (home_sample_fresh(p->parent_age_ms, p->child_age_ms, p->skew_ms) == 0u) {
        s_home.flags &= (uint8_t)~NZ001_HOME_FLAG_SAMPLE_FRESH;
        reply_error(frame, NZ001_ERR_IMU_STALE, p->joint);
        return 1u;
    }
    s_home.flags |= NZ001_HOME_FLAG_SAMPLE_FRESH;
    if (p->skew_ms <= (uint16_t)HOME_SAMPLE_MAX_SKEW_MS) {
        s_home.flags |= NZ001_HOME_FLAG_SAMPLE_SKEW_OK;
    }
    s_home.last_joint_deg = p->joint_deg;
    s_home.state = NZ001_HOME_STATE_VERIFY;
    s_home.update_ms = HAL_GetTick();

    if (axis_absf(p->joint_deg) <= s_home.tol_deg) {
        if (home_get_motor_raw(p->joint, &motor_raw) != 0u) {
            s_home.current_raw_deg = motor_raw;
            (void)Nz001_ResolveMotorId(p->joint, 0u, &motor_id);
            (void)MotorBusCtrl_SetCommandById(motor_id, motor_raw, s_home.home_mode);
        }
        home_set_terminal(NZ001_HOME_STATE_SUCCESS, NZ001_HOME_REASON_NONE);
        return 1u;
    }
    if (axis_absf(p->joint_deg) > (float)HOME_CORRECTION_LIMIT_DEG) {
        home_set_terminal(NZ001_HOME_STATE_ABORT, NZ001_HOME_REASON_VERIFY_LARGE_ERROR);
        return 1u;
    }
    if (s_home.correction_count >= (uint8_t)HOME_MAX_CORRECTIONS) {
        home_set_terminal(NZ001_HOME_STATE_ABORT, NZ001_HOME_REASON_CORRECTION_LIMIT);
        return 1u;
    }
    if (home_joint_step_to_motor_delta(p->joint, -p->joint_deg, &motor_delta) == 0u ||
        home_get_motor_raw(p->joint, &motor_raw) == 0u ||
        Nz001_ResolveMotorId(p->joint, 0u, &motor_id) == 0u) {
        home_set_terminal(NZ001_HOME_STATE_ABORT, NZ001_HOME_REASON_BAD_CALIB);
        return 1u;
    }
    target_raw = home_wrap_deg_0_360(motor_raw + motor_delta);
    if (MotorBusCtrl_SetCommandById(motor_id, target_raw, s_home.home_mode) == 0u) {
        home_set_terminal(NZ001_HOME_STATE_ABORT, NZ001_HOME_REASON_COMMAND_REJECTED);
        return 1u;
    }
    s_home.correction_count++;
    s_home.target_raw_deg = target_raw;
    s_home.current_raw_deg = motor_raw;
    s_home.state = NZ001_HOME_STATE_MOVING;
    s_home.settle_enter_ms = 0u;
    s_home.verify_deadline_ms = 0u;
    s_home.update_ms = HAL_GetTick();
    return 1u;
}

static uint8_t handle_home_stop(const Nz001Frame *frame)
{
    const Nz001JointOnlyPayload *p;

    if (guard_motor_cmd(frame, (uint16_t)sizeof(Nz001JointOnlyPayload)) == 0u) {
        return 1u;
    }
    p = (const Nz001JointOnlyPayload *)frame->payload;
    if (p->joint >= NZ001_JOINT_COUNT) {
        reply_error(frame, NZ001_ERR_JOINT_RANGE, p->joint);
        return 1u;
    }
    if (s_home.joint == p->joint &&
        (s_home.active != 0u || s_home.state == NZ001_HOME_STATE_VERIFY_WAIT_SAMPLE)) {
        home_set_terminal(NZ001_HOME_STATE_ABORT, NZ001_HOME_REASON_USER_STOP);
    }
    return 1u;
}

static uint8_t handle_home_get(const Nz001Frame *frame)
{
    const Nz001MotorHomeGetPayload *p;

    if (session_allows(frame) == 0u) {
        reply_error(frame, NZ001_ERR_BAD_SESSION, 0u);
        return 1u;
    }
    if (frame->len < (uint16_t)sizeof(Nz001MotorHomeGetPayload)) {
        reply_error(frame, NZ001_ERR_BAD_LEN, (uint16_t)sizeof(Nz001MotorHomeGetPayload));
        return 1u;
    }
    p = (const Nz001MotorHomeGetPayload *)frame->payload;
    if (p->joint >= NZ001_JOINT_COUNT) {
        reply_error(frame, NZ001_ERR_JOINT_RANGE, p->joint);
        return 1u;
    }
    if (s_home.joint != p->joint) {
        memset(&s_home, 0, sizeof(s_home));
        s_home.joint = p->joint;
        s_home.state = NZ001_HOME_STATE_IDLE;
        s_home.reason = NZ001_HOME_REASON_NONE;
    }
    home_emit_report(frame);
    return 1u;
}

static void home_service(uint32_t now_ms)
{
    float raw_deg = 0.0f;
    float err_deg;

    if (s_home.active == 0u) {
        return;
    }
    if (s_danger_latched != 0u || McuProto_IsEstopLatched() != 0u) {
        home_set_terminal(NZ001_HOME_STATE_ABORT, NZ001_HOME_REASON_DANGER_ACTIVE);
        return;
    }
    if (home_get_motor_raw(s_home.joint, &raw_deg) == 0u) {
        home_set_terminal(NZ001_HOME_STATE_ABORT, NZ001_HOME_REASON_MOTOR_STALE);
        return;
    }
    s_home.current_raw_deg = raw_deg;
    s_home.update_ms = now_ms;

    if ((uint32_t)(now_ms - s_home.start_ms) > (uint32_t)HOME_MOVE_TIMEOUT_MS) {
        home_set_terminal(NZ001_HOME_STATE_ABORT, NZ001_HOME_REASON_MOVE_TIMEOUT);
        return;
    }

    if (s_home.state == NZ001_HOME_STATE_VERIFY_WAIT_SAMPLE) {
        if (s_home.verify_deadline_ms != 0u && now_ms >= s_home.verify_deadline_ms) {
            home_set_terminal(NZ001_HOME_STATE_ABORT, NZ001_HOME_REASON_VERIFY_TIMEOUT);
        }
        return;
    }
    if (s_home.state != NZ001_HOME_STATE_MOVING &&
        s_home.state != NZ001_HOME_STATE_SETTLING) {
        return;
    }

    err_deg = axis_absf(axis_wrap_diff_deg(raw_deg - s_home.target_raw_deg));
    if (err_deg > (float)HOME_TARGET_ERR_DEG) {
        s_home.state = NZ001_HOME_STATE_MOVING;
        s_home.settle_enter_ms = 0u;
        return;
    }
    if (s_home.state != NZ001_HOME_STATE_SETTLING) {
        s_home.state = NZ001_HOME_STATE_SETTLING;
        s_home.settle_enter_ms = now_ms;
        return;
    }
    if ((uint32_t)(now_ms - s_home.settle_enter_ms) < (uint32_t)HOME_SETTLE_MS) {
        return;
    }
    s_home.state = NZ001_HOME_STATE_VERIFY_WAIT_SAMPLE;
    s_home.verify_deadline_ms = now_ms + (uint32_t)HOME_VERIFY_TIMEOUT_MS;
}

static uint8_t handle_set_one(const Nz001Frame *frame)
{
    const Nz001MotorSetOnePayload *p;
    uint8_t motor_id;

    if (guard_motor_cmd(frame, (uint16_t)sizeof(Nz001MotorSetOnePayload)) == 0u) {
        return 1u;
    }

    p = (const Nz001MotorSetOnePayload *)frame->payload;
    if (p->joint >= NZ001_JOINT_COUNT ||
        p->mode >= MOTOR_MODE_PROFILE_COUNT ||
        Nz001_ResolveMotorId(p->joint, p->motor_id, &motor_id) == 0u) {
        reply_error(frame, NZ001_ERR_JOINT_RANGE, p->joint);
        return 1u;
    }

    if ((p->flags & NZ001_MOTOR_FLAG_HOLD_EN) != 0u) {
        (void)MotorBusCtrl_SetHoldEnabledById(motor_id, 1u);
    }

    if (s_soft_limits[p->joint].enabled != 0u) {
        SlaveDangerContext_t dctx;
        memset(&dctx, 0, sizeof(dctx));
        dctx.raw_deg = p->target_deg;
        dctx.limit_min_deg = s_soft_limits[p->joint].min_deg;
        dctx.limit_max_deg = s_soft_limits[p->joint].max_deg;
        dctx.ref_zero_deg = s_soft_limits[p->joint].ref_zero_deg;

        /* 主从对齐：仅在 motor_rel 参考有效时执行从控命令前软限位拦截。
         * ref_stale/ref_invalid 场景交由主控退化到 joint 参考做危险判定。 */
        if (s_soft_limits[p->joint].ref_valid != 0u &&
            s_soft_limits[p->joint].ref_stale == 0u) {
            float rel_target = soft_limit_motor_rel_deg(&s_soft_limits[p->joint], p->target_deg);
            dctx.rel_deg = rel_target;
            if (rel_target < s_soft_limits[p->joint].min_deg ||
                rel_target > s_soft_limits[p->joint].max_deg) {
                uint8_t sub_reason =
                    (rel_target < s_soft_limits[p->joint].min_deg)
                        ? NZ001_DANGER_SUB_LIMIT_CMD_MIN
                        : NZ001_DANGER_SUB_LIMIT_CMD_MAX;
                s_limit_joint_mask |= (uint8_t)(1u << p->joint);
                latch_danger_ex(NZ001_ESTOP_SOFT_LIMIT,
                                (uint8_t)(1u << p->joint),
                                p->joint,
                                sub_reason,
                                0u,
                                &dctx);
                reply_error(frame,
                            NZ001_ERR_SOFT_LIMIT,
                            NZ001_DANGER_DETAIL_MAKE(p->joint, sub_reason));
                return 1u;
            }
        }
    }

    if (!MotorBusCtrl_SetCommandById(motor_id, p->target_deg, p->mode)) {
        reply_error(frame, NZ001_ERR_MOTOR_OFFLINE, motor_id);
        return 1u;
    }
    return 1u;
}

static uint8_t handle_set_all(const Nz001Frame *frame)
{
    const Nz001MotorSetAllPayload *p;

    if (guard_motor_cmd(frame, (uint16_t)sizeof(Nz001MotorSetAllPayload)) == 0u) {
        return 1u;
    }

    p = (const Nz001MotorSetAllPayload *)frame->payload;
    for (uint8_t j = 0u; j < NZ001_JOINT_COUNT; j++) {
        if ((p->mask & (uint8_t)(1u << j)) == 0u) {
            continue;
        }
        if (p->mode[j] >= MOTOR_MODE_PROFILE_COUNT) {
            reply_error(frame, NZ001_ERR_JOINT_RANGE, j);
            return 1u;
        }
        if (s_soft_limits[j].enabled != 0u) {
            SlaveDangerContext_t dctx;
            memset(&dctx, 0, sizeof(dctx));
            dctx.raw_deg = p->target_deg[j];
            dctx.limit_min_deg = s_soft_limits[j].min_deg;
            dctx.limit_max_deg = s_soft_limits[j].max_deg;
            dctx.ref_zero_deg = s_soft_limits[j].ref_zero_deg;

            if (s_soft_limits[j].ref_valid != 0u &&
                s_soft_limits[j].ref_stale == 0u) {
                float rel_target = soft_limit_motor_rel_deg(&s_soft_limits[j], p->target_deg[j]);
                dctx.rel_deg = rel_target;
                if (rel_target < s_soft_limits[j].min_deg ||
                    rel_target > s_soft_limits[j].max_deg) {
                    uint8_t sub_reason =
                        (rel_target < s_soft_limits[j].min_deg)
                            ? NZ001_DANGER_SUB_LIMIT_CMD_MIN
                            : NZ001_DANGER_SUB_LIMIT_CMD_MAX;
                    s_limit_joint_mask |= (uint8_t)(1u << j);
                    latch_danger_ex(NZ001_ESTOP_SOFT_LIMIT,
                                    (uint8_t)(1u << j),
                                    j,
                                    sub_reason,
                                    0u,
                                    &dctx);
                    reply_error(frame, NZ001_ERR_SOFT_LIMIT, NZ001_DANGER_DETAIL_MAKE(j, sub_reason));
                    return 1u;
                }
            }
        }
        if (!MotorBusCtrl_SetCommandById(Nz001_JointToMotorId(j), p->target_deg[j], p->mode[j])) {
            reply_error(frame, NZ001_ERR_MOTOR_OFFLINE, Nz001_JointToMotorId(j));
            return 1u;
        }
    }
    return 1u;
}

static uint8_t handle_hold_set(const Nz001Frame *frame)
{
    const Nz001MotorHoldPayload *p;
    uint8_t motor_id;

    if (guard_motor_cmd(frame, (uint16_t)sizeof(Nz001MotorHoldPayload)) == 0u) {
        return 1u;
    }

    p = (const Nz001MotorHoldPayload *)frame->payload;
    if (p->joint >= NZ001_JOINT_COUNT ||
        Nz001_ResolveMotorId(p->joint, 0u, &motor_id) == 0u) {
        reply_error(frame, NZ001_ERR_JOINT_RANGE, p->joint);
        return 1u;
    }

    if (!MotorBusCtrl_SetHoldEnabledById(motor_id, (p->enabled != 0u) ? 1u : 0u)) {
        reply_error(frame, NZ001_ERR_MOTOR_OFFLINE, motor_id);
        return 1u;
    }
    return 1u;
}

static uint8_t handle_mode_set(const Nz001Frame *frame)
{
    const Nz001MotorModeSetPayload *p;
    uint8_t motor_id;

    if (guard_motor_cmd(frame, (uint16_t)sizeof(Nz001MotorModeSetPayload)) == 0u) {
        return 1u;
    }

    p = (const Nz001MotorModeSetPayload *)frame->payload;
    if (p->mode >= MOTOR_MODE_PROFILE_COUNT) {
        reply_error(frame, NZ001_ERR_JOINT_RANGE, p->mode);
        return 1u;
    }

    if (p->scope == NZ001_MOTOR_MODE_SCOPE_GLOBAL) {
        MotorBusCtrl_SetGlobalMode(p->mode);
        return 1u;
    }

    if (p->joint >= NZ001_JOINT_COUNT ||
        Nz001_ResolveMotorId(p->joint, 0u, &motor_id) == 0u) {
        reply_error(frame, NZ001_ERR_JOINT_RANGE, p->joint);
        return 1u;
    }

    if (!MotorBusCtrl_SetModeById(motor_id, p->mode)) {
        reply_error(frame, NZ001_ERR_MOTOR_OFFLINE, motor_id);
        return 1u;
    }
    return 1u;
}

static uint8_t handle_profile_set(const Nz001Frame *frame)
{
    const Nz001MotorProfileSetPayload *p;
    MotorModeProfile_t profile;

    if (guard_motor_cmd(frame, (uint16_t)sizeof(Nz001MotorProfileSetPayload)) == 0u) {
        return 1u;
    }

    p = (const Nz001MotorProfileSetPayload *)frame->payload;
    if (p->mode_idx >= MOTOR_MODE_PROFILE_COUNT) {
        reply_error(frame, NZ001_ERR_JOINT_RANGE, p->mode_idx);
        return 1u;
    }

    profile.go_torque_nm = p->profile.go_torque_nm;
    profile.go_w_rad_s = p->profile.go_w_rad_s;
    profile.go_kp = p->profile.go_kp;
    profile.go_kw = p->profile.go_kw;
    profile.lk_max_speed_dps_x100 = p->profile.lk_max_speed_dps_x100;

    if (!MotorBusCtrl_SetModeProfile(p->mode_idx, &profile)) {
        reply_error(frame, NZ001_ERR_UNSUPPORTED, p->mode_idx);
        return 1u;
    }
    return 1u;
}

static uint8_t handle_profile_save(const Nz001Frame *frame)
{
    Nz001MotorProfileSavePayload req;

    if (guard_motor_cmd(frame, 0u) == 0u) {
        return 1u;
    }

    if (frame->len == 0u) {
        if (!MotorBusCtrl_SaveModeProfiles()) {
            reply_error(frame, NZ001_ERR_UNSUPPORTED, 0u);
            return 1u;
        }
        return 1u;
    }

    if (frame->len < (uint16_t)sizeof(req)) {
        reply_error(frame, NZ001_ERR_BAD_LEN, (uint16_t)sizeof(req));
        return 1u;
    }

    memcpy(&req, frame->payload, sizeof(req));
    if (req.mode_idx >= MOTOR_MODE_PROFILE_COUNT) {
        reply_error(frame, NZ001_ERR_JOINT_RANGE, req.mode_idx);
        return 1u;
    }

    if (!MotorBusCtrl_SaveModeProfile(req.mode_idx)) {
        reply_error(frame, NZ001_ERR_UNSUPPORTED, req.mode_idx);
        return 1u;
    }
    return 1u;
}

static uint8_t handle_profile_get(const Nz001Frame *frame)
{
    const Nz001MotorProfileGetPayload *p;
    Nz001MotorProfileReportPayload rep;
    MotorModeProfile_t profile;

    if (guard_motor_cmd(frame, (uint16_t)sizeof(Nz001MotorProfileGetPayload)) == 0u) {
        return 1u;
    }

    p = (const Nz001MotorProfileGetPayload *)frame->payload;
    if (p->mode_idx >= MOTOR_MODE_PROFILE_COUNT) {
        reply_error(frame, NZ001_ERR_JOINT_RANGE, p->mode_idx);
        return 1u;
    }

    if (!MotorBusCtrl_GetModeProfile(p->mode_idx, &profile)) {
        reply_error(frame, NZ001_ERR_UNSUPPORTED, p->mode_idx);
        return 1u;
    }

    memset(&rep, 0, sizeof(rep));
    rep.mode_idx = p->mode_idx;
    rep.profile.go_torque_nm = profile.go_torque_nm;
    rep.profile.go_w_rad_s = profile.go_w_rad_s;
    rep.profile.go_kp = profile.go_kp;
    rep.profile.go_kw = profile.go_kw;
    rep.profile.lk_max_speed_dps_x100 = profile.lk_max_speed_dps_x100;
    (void)McuProto_Send(frame->src,
                        NZ001_MSG_MOTOR_PROFILE_REPORT,
                        NZ001_FLG_RESP,
                        0u,
                        &rep,
                        (uint16_t)sizeof(rep));
    return 1u;
}

#if MOTOR_GO_TRAJ_TRACE

static uint8_t handle_trace_set(const Nz001Frame *frame)
{
    const Nz001MotorGoTrajTraceSetPayload *p;

    if (guard_motor_cmd(frame, (uint16_t)sizeof(Nz001MotorGoTrajTraceSetPayload)) == 0u) {
        return 1u;
    }

    p = (const Nz001MotorGoTrajTraceSetPayload *)frame->payload;
    if (p->joint >= NZ001_JOINT_COUNT) {
        reply_error(frame, NZ001_ERR_JOINT_RANGE, p->joint);
        return 1u;
    }

    MotorBusCtrl_TraceSetJoint(p->joint, p->enable, p->clear);
    return 1u;
}

static uint8_t handle_trace_get(const Nz001Frame *frame)
{
    const Nz001MotorGoTrajTraceGetPayload *p;
    Nz001MotorGoTrajTraceReportPayload hdr;
    Nz001GoTrajTraceItem items[NZ001_GO_TRAJ_TRACE_MAX_ITEMS_PER_REPORT];
    uint8_t out_buf[sizeof(Nz001MotorGoTrajTraceReportPayload) +
                     (uint16_t)NZ001_GO_TRAJ_TRACE_MAX_ITEMS_PER_REPORT *
                     (uint16_t)sizeof(Nz001GoTrajTraceItem)];
    uint16_t out_len;

    if (guard_motor_cmd(frame, (uint16_t)sizeof(Nz001MotorGoTrajTraceGetPayload)) == 0u) {
        return 1u;
    }

    p = (const Nz001MotorGoTrajTraceGetPayload *)frame->payload;
    if (p->joint >= NZ001_JOINT_COUNT) {
        reply_error(frame, NZ001_ERR_JOINT_RANGE, p->joint);
        return 1u;
    }

    if (MotorBusCtrl_TracePull(p->joint, p->max_items, &hdr, items) == 0u) {
        reply_error(frame, NZ001_ERR_UNSUPPORTED, p->joint);
        return 1u;
    }

    memcpy(out_buf, &hdr, sizeof(hdr));
    out_len = (uint16_t)sizeof(hdr);
    if (hdr.count > 0u) {
        uint16_t item_bytes =
            (uint16_t)hdr.count * (uint16_t)sizeof(Nz001GoTrajTraceItem);
        memcpy(out_buf + sizeof(hdr), items, item_bytes);
        out_len = (uint16_t)(out_len + item_bytes);
    }

    if (McuProto_Send(frame->src,
                      NZ001_MSG_MOTOR_GO_TRAJ_TRACE_REPORT,
                      NZ001_FLG_RESP,
                      0u,
                      out_buf,
                      out_len) == 0u) {
        reply_error(frame, NZ001_ERR_UNSUPPORTED, 0u);
    }
    return 1u;
}

#else /* MOTOR_GO_TRAJ_TRACE */

static uint8_t handle_trace_set(const Nz001Frame *frame)
{
    reply_error(frame, NZ001_ERR_UNSUPPORTED, 0u);
    return 1u;
}

static uint8_t handle_trace_get(const Nz001Frame *frame)
{
    reply_error(frame, NZ001_ERR_UNSUPPORTED, 0u);
    return 1u;
}

#endif /* MOTOR_GO_TRAJ_TRACE */

static uint8_t handle_stop(const Nz001Frame *frame)
{
    const Nz001JointOnlyPayload *p;
    uint8_t motor_id;

    if (guard_motor_cmd(frame, (uint16_t)sizeof(Nz001JointOnlyPayload)) == 0u) {
        return 1u;
    }

    p = (const Nz001JointOnlyPayload *)frame->payload;
    if (p->joint >= NZ001_JOINT_COUNT ||
        Nz001_ResolveMotorId(p->joint, 0u, &motor_id) == 0u) {
        reply_error(frame, NZ001_ERR_JOINT_RANGE, p->joint);
        return 1u;
    }

    if (!MotorBusCtrl_SetHoldEnabledById(motor_id, 0u)) {
        reply_error(frame, NZ001_ERR_MOTOR_OFFLINE, motor_id);
        return 1u;
    }
    return 1u;
}

static uint8_t handle_estop(const Nz001Frame *frame)
{
    uint8_t reason = NZ001_ESTOP_SLAVE_PROTECT;

    if (frame->len >= sizeof(Nz001EstopPayload)) {
        const Nz001EstopPayload *p = (const Nz001EstopPayload *)frame->payload;
        reason = p->reason;
    }

    apply_estop_all(reason);
    return 1u;
}

static uint8_t guard_cal_cmd(const Nz001Frame *frame, uint16_t expect_len)
{
    if (session_allows(frame) == 0u) {
        reply_error(frame, NZ001_ERR_BAD_SESSION, 0u);
        return 0u;
    }
    if (frame->len < expect_len) {
        reply_error(frame, NZ001_ERR_BAD_LEN, expect_len);
        return 0u;
    }
    return 1u;
}

static uint8_t handle_axis_cal_begin(const Nz001Frame *frame)
{
    const Nz001ImuAxisCalBeginPayload *p;

    if (guard_cal_cmd(frame, (uint16_t)sizeof(Nz001ImuAxisCalBeginPayload)) == 0u) {
        return 1u;
    }
    p = (const Nz001ImuAxisCalBeginPayload *)frame->payload;
    if (p->joint >= NZ001_JOINT_COUNT || p->max_samples == 0u) {
        reply_error(frame, NZ001_ERR_JOINT_RANGE, p->joint);
        return 1u;
    }

    memset(&s_axis_cal, 0, sizeof(s_axis_cal));
    s_axis_cal.active = 1u;
    s_axis_cal.joint = p->joint;
    s_axis_cal.max_samples = (p->max_samples > AXIS_CAL_MAX_SAMPLES) ? AXIS_CAL_MAX_SAMPLES : p->max_samples;
    return 1u;
}

static uint8_t handle_axis_cal_sample(const Nz001Frame *frame)
{
    const Nz001ImuAxisCalSamplePayload *p;
    uint8_t idx;

    if (guard_cal_cmd(frame, (uint16_t)sizeof(Nz001ImuAxisCalSamplePayload)) == 0u) {
        return 1u;
    }
    p = (const Nz001ImuAxisCalSamplePayload *)frame->payload;
    if (s_axis_cal.active == 0u || p->joint != s_axis_cal.joint) {
        reply_error(frame, NZ001_ERR_DEV_NOT_ACTIVE, p->joint);
        return 1u;
    }
    if (p->sample_idx >= s_axis_cal.max_samples) {
        reply_error(frame, NZ001_ERR_JOINT_RANGE, p->sample_idx);
        return 1u;
    }

    idx = p->sample_idx;
    s_axis_cal.motor_deg[idx] = p->motor_deg;
    s_axis_cal.rel_cp[idx][0] = p->rel_cp[0];
    s_axis_cal.rel_cp[idx][1] = p->rel_cp[1];
    s_axis_cal.rel_cp[idx][2] = p->rel_cp[2];
    s_axis_cal.rel_cp[idx][3] = p->rel_cp[3];
    s_axis_cal.valid[idx] = 1u;
    if (idx >= s_axis_cal.count) {
        s_axis_cal.count = (uint8_t)(idx + 1u);
    }
    return 1u;
}

static uint8_t handle_axis_cal_finish(const Nz001Frame *frame)
{
    const Nz001ImuAxisCalFinishPayload *p;
    Nz001ImuAxisCalResultPayload out;
    uint8_t pair_count = 0u;
    float spread_max = 0.0f;
    float axis[3] = {0.0f, 0.0f, 1.0f};

    if (guard_cal_cmd(frame, (uint16_t)sizeof(Nz001ImuAxisCalFinishPayload)) == 0u) {
        return 1u;
    }
    p = (const Nz001ImuAxisCalFinishPayload *)frame->payload;

    memset(&out, 0, sizeof(out));
    out.joint = p->joint;

    if (s_axis_cal.active != 0u &&
        p->joint == s_axis_cal.joint &&
        s_axis_cal.count >= AXIS_CAL_MIN_SAMPLES &&
        axis_fit_from_samples(axis, &spread_max, &pair_count) != 0u) {
        out.status = 1u;
        out.quality_grade = axis_quality_grade(pair_count, spread_max);
        out.pair_count = pair_count;
        out.axis[0] = axis[0];
        out.axis[1] = axis[1];
        out.axis[2] = axis[2];
        out.spread_max_deg = spread_max;
    }

    (void)McuProto_Send(frame->src,
                        NZ001_MSG_IMU_AXIS_CAL_FINISH,
                        NZ001_FLG_RESP,
                        0u,
                        &out,
                        (uint16_t)sizeof(out));

    memset(&s_axis_cal, 0, sizeof(s_axis_cal));
    return 1u;
}

static uint8_t handle_imu_calib_get(const Nz001Frame *frame)
{
    const Nz001ImuCalibGetPayload *p;
    Nz001ImuCalibPayload out;
    const AppJointCalibCfg *src;

    if (guard_cal_cmd(frame, (uint16_t)sizeof(Nz001ImuCalibGetPayload)) == 0u) {
        return 1u;
    }
    p = (const Nz001ImuCalibGetPayload *)frame->payload;
    if (p->joint >= NZ001_JOINT_COUNT) {
        reply_error(frame, NZ001_ERR_JOINT_RANGE, p->joint);
        return 1u;
    }
    if (s_joint_calibs_loaded == 0u) {
        reply_error(frame, NZ001_ERR_UNSUPPORTED, 0u);
        return 1u;
    }

    src = &s_joint_calibs[p->joint];
    memset(&out, 0, sizeof(out));
    out.joint = p->joint;
    out.parent_ch = src->parent_ch;
    out.child_ch = src->child_ch;
    out.zero_valid = src->zero_valid;
    out.axis_valid = src->axis_valid;
    out.sign = src->sign;
    out.parent_axis_id = src->parent_axis_id;
    out.child_axis_id = src->child_axis_id;
    out.scale = src->scale;
    out.raw_per_motor_gain = src->raw_per_motor_gain;
    out.axis[0] = src->axis[0];
    out.axis[1] = src->axis[1];
    out.axis[2] = src->axis[2];
    out.zero_offset_deg = src->zero_offset_deg;
    out.q_rel_zero[0] = src->q_rel_zero[0];
    out.q_rel_zero[1] = src->q_rel_zero[1];
    out.q_rel_zero[2] = src->q_rel_zero[2];
    out.q_rel_zero[3] = src->q_rel_zero[3];

    (void)McuProto_Send(frame->src,
                        NZ001_MSG_IMU_CALIB_GET,
                        NZ001_FLG_RESP,
                        0u,
                        &out,
                        (uint16_t)sizeof(out));
    return 1u;
}

static uint8_t handle_imu_calib_set(const Nz001Frame *frame)
{
    const Nz001ImuCalibPayload *p;
    AppJointCalibCfg *dst;

    if (guard_cal_cmd(frame, (uint16_t)sizeof(Nz001ImuCalibPayload)) == 0u) {
        return 1u;
    }
    p = (const Nz001ImuCalibPayload *)frame->payload;
    if (p->joint >= NZ001_JOINT_COUNT) {
        reply_error(frame, NZ001_ERR_JOINT_RANGE, p->joint);
        return 1u;
    }
    if (p->raw_per_motor_gain < -20.0f ||
        p->raw_per_motor_gain > 20.0f ||
        (p->raw_per_motor_gain > -0.05f && p->raw_per_motor_gain < 0.05f)) {
        reply_error(frame, NZ001_ERR_UNSUPPORTED, p->joint);
        return 1u;
    }

    dst = &s_joint_calibs[p->joint];
    dst->parent_ch = p->parent_ch;
    dst->child_ch = p->child_ch;
    dst->zero_valid = p->zero_valid;
    dst->axis_valid = p->axis_valid;
    dst->sign = p->sign;
    dst->parent_axis_id = p->parent_axis_id;
    dst->child_axis_id = p->child_axis_id;
    dst->reserved0 = 0u;
    dst->scale = p->scale;
    dst->raw_per_motor_gain = p->raw_per_motor_gain;
    dst->axis[0] = p->axis[0];
    dst->axis[1] = p->axis[1];
    dst->axis[2] = p->axis[2];
    dst->zero_offset_deg = p->zero_offset_deg;
    dst->q_rel_zero[0] = p->q_rel_zero[0];
    dst->q_rel_zero[1] = p->q_rel_zero[1];
    dst->q_rel_zero[2] = p->q_rel_zero[2];
    dst->q_rel_zero[3] = p->q_rel_zero[3];
    s_joint_calibs_loaded = 1u;
    return 1u;
}

static uint8_t handle_imu_calib_save(const Nz001Frame *frame)
{
    const Nz001ImuCalibSavePayload *p;

    if (guard_cal_cmd(frame, (uint16_t)sizeof(Nz001ImuCalibSavePayload)) == 0u) {
        return 1u;
    }
    p = (const Nz001ImuCalibSavePayload *)frame->payload;
    if (p->save_mask == 0u) {
        reply_error(frame, NZ001_ERR_UNSUPPORTED, p->save_mask);
        return 1u;
    }
    if (s_joint_calibs_loaded == 0u) {
        reply_error(frame, NZ001_ERR_UNSUPPORTED, 0u);
        return 1u;
    }
    if (AppConfig_SaveJointCalibConfig(s_joint_calibs, p->save_mask) == 0u) {
        reply_error(frame, NZ001_ERR_UNSUPPORTED, 0u);
        return 1u;
    }
    return 1u;
}

static void build_motor_state_item(uint8_t joint, uint32_t now_ms, Nz001MotorStateItem *out)
{
    uint8_t motor_id;
    float pos_deg = 0.0f;
    uint8_t fb_valid = 0u;
    uint32_t age_ms = 0xFFFFFFFFu;
    uint8_t flags = 0u;

    if (out == NULL || joint >= NZ001_JOINT_COUNT) {
        return;
    }

    memset(out, 0, sizeof(*out));
    motor_id = Nz001_JointToMotorId(joint);
    out->joint = joint;
    out->motor_id = motor_id;
    out->proto = (joint <= 1u) ? 0u : 1u;

    (void)MotorBusCtrl_GetFeedbackDegByJoint(joint, &pos_deg, &fb_valid, &age_ms);
    out->pos_deg = pos_deg;
    out->age_ms = age_ms;
    if (MotorBusCtrl_GetModeById(motor_id, &out->mode_idx) != 0u &&
        MotorBusCtrl_GetHoldEnabledById(motor_id, &out->hold_enabled) != 0u &&
        MotorBusCtrl_GetTargetDegById(motor_id, &out->target_deg) != 0u) {
        out->cmd_flags |= NZ001_MOTOR_CMD_ST_VALID;
    }

    if (fb_valid != 0u) {
        flags |= NZ001_MOTOR_ST_VALID;
        if (age_ms > (uint32_t)NZ001_MOTOR_FEEDBACK_STALE_MS) {
            flags |= NZ001_MOTOR_ST_STALE;
        }
    }

    if (joint <= 1u) {
        M8010_Status_t st;
        if (M8010_GetLastStatus(motor_id, &st) != 0u && st.valid != 0u) {
            out->temp_c = (int16_t)st.temp_c;
            out->fault_code = (uint16_t)st.error;
            out->speed_dps = ((float)st.speed_q8 / 256.0f) * 360.0f;
            if (st.error != 0u) {
                flags |= NZ001_MOTOR_ST_FAULT;
            }
        }
    } else {
        LK_Status_t st;
        if (LK_GetLastStatus(motor_id, &st) != 0u) {
            uint8_t status2_fresh = 0u;
            uint32_t lk_now_ms = HAL_GetTick();

            if (st.valid != 0u && st.tick_ms <= lk_now_ms &&
                (lk_now_ms - st.tick_ms) <= (uint32_t)NZ001_MOTOR_FEEDBACK_STALE_MS) {
                status2_fresh = 1u;
            }
            if (st.valid != 0u) {
                out->temp_c = (int16_t)st.temp;
                if (status2_fresh != 0u) {
                    out->speed_dps = (float)st.speed;
                }
            } else if (st.status1_valid != 0u) {
                out->temp_c = (int16_t)st.temp;
            }
            out->fault_code = LK_FaultCode(&st);
            if (LK_HasFault(&st) != 0u) {
                flags |= NZ001_MOTOR_ST_FAULT;
            }
        }
    }

    {
        MotorEffortKind_t effort_kind;
        uint8_t effort_fresh = 0u;
        float effort = MotorEffort_ReadSigned(joint, &effort_kind, &effort_fresh);

        (void)effort_kind;
        out->torque_nm = effort;
        if (effort_fresh != 0u) {
            flags |= NZ001_MOTOR_ST_EFFORT_VALID;
        }
    }

    if ((s_limit_joint_mask & (uint8_t)(1u << joint)) != 0u) {
        flags |= NZ001_MOTOR_ST_SOFT_LIMIT;
    }
    if ((s_danger_joint_mask & (uint8_t)(1u << joint)) != 0u) {
        flags |= NZ001_MOTOR_ST_DANGER;
    }

    out->flags = flags;
    (void)now_ms;
}

static uint8_t send_motor_state_report(uint8_t dst, uint8_t joint_req)
{
    Nz001MotorStateItem items[NZ001_JOINT_COUNT];
    uint8_t count = 0u;
    uint32_t now_ms = HAL_GetTick();

    if (joint_req == NZ001_MOTOR_STATE_JOINT_ALL) {
        for (uint8_t j = 0u; j < NZ001_JOINT_COUNT; j++) {
            build_motor_state_item(j, now_ms, &items[count]);
            count++;
        }
    } else {
        build_motor_state_item(joint_req, now_ms, &items[0]);
        count = 1u;
    }

    return McuProto_Send(dst,
                         NZ001_MSG_MOTOR_STATE_REPORT,
                         NZ001_FLG_RESP,
                         0u,
                         items,
                         (uint16_t)((uint16_t)count * (uint16_t)sizeof(Nz001MotorStateItem)));
}

static uint8_t handle_motor_state_get(const Nz001Frame *frame)
{
    const Nz001JointOnlyPayload *p;

    if (frame->len < sizeof(Nz001JointOnlyPayload)) {
        reply_error(frame, NZ001_ERR_BAD_LEN, (uint16_t)sizeof(Nz001JointOnlyPayload));
        return 1u;
    }

    p = (const Nz001JointOnlyPayload *)frame->payload;
    if (p->joint != NZ001_MOTOR_STATE_JOINT_ALL && p->joint >= NZ001_JOINT_COUNT) {
        reply_error(frame, NZ001_ERR_JOINT_RANGE, p->joint);
        return 1u;
    }

    if (send_motor_state_report(frame->src, p->joint) == 0u) {
        reply_error(frame, NZ001_ERR_UNSUPPORTED, 0u);
    }
    return 1u;
}

static uint8_t handle_robot_state_get(const Nz001Frame *frame)
{
    Nz001RobotStatePayload rs;
    uint32_t now_ms = HAL_GetTick();

    if (frame->len != 0u) {
        reply_error(frame, NZ001_ERR_BAD_LEN, 0u);
        return 1u;
    }

    memset(&rs, 0, sizeof(rs));
    rs.session_id = s_session_id;
    rs.session_owner = s_session_owner;
    rs.estop_reason = s_last_estop_reason;
    rs.limit_joint_mask = s_limit_joint_mask;
    rs.tick_ms = now_ms;

    if (McuProto_IsEstopLatched() != 0u || s_estop_applied != 0u || s_danger_latched != 0u) {
        rs.status |= NZ001_ROBOT_ST_ESTOP;
    } else {
        rs.status |= NZ001_ROBOT_ST_OK;
    }

    for (uint8_t j = 0u; j < NZ001_JOINT_COUNT; j++) {
        uint8_t valid = 0u;
        uint32_t age_ms = 0u;
        float pos_deg = 0.0f;
        uint8_t motor_id = Nz001_JointToMotorId(j);

        (void)MotorBusCtrl_GetFeedbackDegByJoint(j, &pos_deg, &valid, &age_ms);
        if (valid == 0u || age_ms > (uint32_t)NZ001_MOTOR_FEEDBACK_STALE_MS) {
            rs.status |= NZ001_ROBOT_ST_DEGRADED;
        }
        if ((s_limit_joint_mask & (uint8_t)(1u << j)) != 0u) {
            rs.status |= NZ001_ROBOT_ST_SOFT_LIMIT;
        }

        if (j <= 1u) {
            M8010_Status_t gst;
            if (M8010_GetLastStatus(motor_id, &gst) != 0u && gst.valid != 0u &&
                gst.error != 0u) {
                rs.fault_joint_mask |= (uint8_t)(1u << j);
                rs.status |= NZ001_ROBOT_ST_MOTOR_FAULT;
            }
        } else {
            LK_Status_t lst;
            if (LK_GetLastStatus(motor_id, &lst) != 0u && LK_HasFault(&lst) != 0u) {
                rs.fault_joint_mask |= (uint8_t)(1u << j);
                rs.status |= NZ001_ROBOT_ST_MOTOR_FAULT;
            }
        }
    }

    if (s_danger_latched != 0u) {
        rs.status |= NZ001_ROBOT_ST_DANGER;
        rs.fault_joint_mask |= s_danger_joint_mask;
    }

    if (s_session_id != 0u) {
        rs.status |= NZ001_ROBOT_ST_SESSION_LOCKED;
    }

    (void)McuProto_Send(frame->src,
                        NZ001_MSG_ROBOT_STATE_REPORT,
                        NZ001_FLG_RESP,
                        0u,
                        &rs,
                        (uint16_t)sizeof(rs));
    return 1u;
}

void ProtoMotor_SlaveInit(void)
{
    s_session_id = 0u;
    s_session_owner = 0u;
    s_estop_applied = 0u;
    s_last_estop_reason = 0u;
    s_danger_latched = 0u;
    s_danger_joint_mask = 0u;
    s_danger_detail = 0u;
    danger_report_reset();
    s_limit_joint_mask = 0u;
    memset(s_danger_hold_raw, 0, sizeof(s_danger_hold_raw));
    memset(s_danger_hold_valid, 0, sizeof(s_danger_hold_valid));
    memset(s_danger_peer_hold_raw, 0, sizeof(s_danger_peer_hold_raw));
    memset(s_danger_peer_hold_valid, 0, sizeof(s_danger_peer_hold_valid));
    memset(s_soft_limits, 0, sizeof(s_soft_limits));
    memset(s_joint_calibs, 0, sizeof(s_joint_calibs));
    s_joint_calibs_loaded = AppConfig_LoadJointCalibConfig(s_joint_calibs);
    memset(s_last_effort_abs, 0, sizeof(s_last_effort_abs));
    soft_limit_persist_load();
    memset(&s_axis_cal, 0, sizeof(s_axis_cal));
    memset(&s_home, 0, sizeof(s_home));
}

void ProtoMotor_SlaveOnHello(uint8_t src_node)
{
    if (src_node == NZ001_NODE_MAIN) {
        s_session_id = NZ001_SESSION_MAIN_DEFAULT;
        s_session_owner = NZ001_NODE_MAIN;
    } else if (src_node == NZ001_NODE_DEBUG) {
        s_session_id = 2u;
        s_session_owner = NZ001_NODE_DEBUG;
    }
}

uint8_t ProtoMotor_SlaveHandleFrame(const Nz001Frame *frame)
{
    if (frame == NULL) {
        return 0u;
    }

    if (state_type_is_query(frame->type) != 0u) {
        switch (frame->type) {
        case NZ001_MSG_ROBOT_STATE_GET:
            return handle_robot_state_get(frame);
        case NZ001_MSG_MOTOR_STATE_GET:
            return handle_motor_state_get(frame);
        case NZ001_MSG_MOTOR_PROFILE_GET:
            return handle_profile_get(frame);
        case NZ001_MSG_MOTOR_SOFT_LIMIT_GET:
            return handle_soft_limit_get(frame);
        case NZ001_MSG_MOTOR_DANGER_REPORT:
            return handle_danger_get(frame);
        case NZ001_MSG_IMU_CALIB_GET:
            return handle_imu_calib_get(frame);
        case NZ001_MSG_MOTOR_GO_TRAJ_TRACE_GET:
            return handle_trace_get(frame);
        case NZ001_MSG_MOTOR_HOME_GET:
            return handle_home_get(frame);
        default:
            break;
        }
    }

    switch (frame->type) {
    case NZ001_MSG_IMU_AXIS_CAL_BEGIN:
        return handle_axis_cal_begin(frame);
    case NZ001_MSG_IMU_AXIS_CAL_SAMPLE:
        return handle_axis_cal_sample(frame);
    case NZ001_MSG_IMU_AXIS_CAL_FINISH:
        return handle_axis_cal_finish(frame);
    case NZ001_MSG_IMU_CALIB_SET:
        return handle_imu_calib_set(frame);
    case NZ001_MSG_IMU_CALIB_SAVE:
        return handle_imu_calib_save(frame);
    default:
        break;
    }

    if (motor_type_in_range(frame->type) == 0u) {
        return 0u;
    }

    switch (frame->type) {
    case NZ001_MSG_MOTOR_SET_ONE:
        return handle_set_one(frame);
    case NZ001_MSG_MOTOR_SET_ALL:
        return handle_set_all(frame);
    case NZ001_MSG_MOTOR_HOLD_SET:
        return handle_hold_set(frame);
    case NZ001_MSG_MOTOR_MODE_SET:
        return handle_mode_set(frame);
    case NZ001_MSG_MOTOR_PROFILE_SET:
        return handle_profile_set(frame);
    case NZ001_MSG_MOTOR_PROFILE_SAVE:
        return handle_profile_save(frame);
    case NZ001_MSG_MOTOR_STOP:
        return handle_stop(frame);
    case NZ001_MSG_MOTOR_SOFT_LIMIT_SET:
    case NZ001_MSG_MOTOR_SOFT_LIMIT_REF_UPDATE:
        return handle_soft_limit_set(frame);
    case NZ001_MSG_MOTOR_SOFT_LIMIT_SAVE:
        return handle_soft_limit_save(frame);
    case NZ001_MSG_MOTOR_DANGER_SET:
        return handle_danger_set(frame);
    case NZ001_MSG_MOTOR_DANGER_CLEAR:
        return handle_danger_clear(frame);
    case NZ001_MSG_MOTOR_GO_TRAJ_TRACE_SET:
        return handle_trace_set(frame);
    case NZ001_MSG_MOTOR_HOME_START:
        return handle_home_start(frame);
    case NZ001_MSG_MOTOR_HOME_SAMPLE:
        return handle_home_sample(frame);
    case NZ001_MSG_MOTOR_HOME_STOP:
        return handle_home_stop(frame);
    case NZ001_MSG_ESTOP:
        return handle_estop(frame);
    default:
        return 0u;
    }
}

static void monitor_soft_limit_and_danger(void)
{
    uint32_t now_ms = HAL_GetTick();

    for (uint8_t j = 0u; j < NZ001_JOINT_COUNT; j++) {
        uint8_t id = Nz001_JointToMotorId(j);
        float pos_deg = 0.0f;
        uint8_t valid = 0u;
        uint32_t age_ms = 0u;
        float effort_abs = s_last_effort_abs[j];
        uint8_t pos_fresh = 0u;

        (void)MotorBusCtrl_GetFeedbackDegByJoint(j, &pos_deg, &valid, &age_ms);
        if (valid != 0u && age_ms <= (uint32_t)NZ001_MOTOR_FEEDBACK_STALE_MS) {
            pos_fresh = 1u;
        }

        if (s_soft_limits[j].enabled != 0u &&
            pos_fresh != 0u &&
            s_soft_limits[j].ref_valid != 0u &&
            s_soft_limits[j].ref_stale == 0u) {
            SlaveDangerContext_t dctx;
            memset(&dctx, 0, sizeof(dctx));
            dctx.raw_deg = pos_deg;
            dctx.limit_min_deg = s_soft_limits[j].min_deg;
            dctx.limit_max_deg = s_soft_limits[j].max_deg;
            dctx.ref_zero_deg = s_soft_limits[j].ref_zero_deg;

            {
                float rel_pos = soft_limit_motor_rel_deg(&s_soft_limits[j], pos_deg);
                if (rel_pos < s_soft_limits[j].min_deg || rel_pos > s_soft_limits[j].max_deg) {
                    uint8_t sub_reason =
                        (rel_pos < s_soft_limits[j].min_deg)
                            ? NZ001_DANGER_SUB_LIMIT_RUNTIME_MIN
                            : NZ001_DANGER_SUB_LIMIT_RUNTIME_MAX;
                    dctx.rel_deg = rel_pos;
                    s_limit_joint_mask |= (uint8_t)(1u << j);
                    latch_danger_ex(NZ001_ESTOP_SOFT_LIMIT,
                                    (uint8_t)(1u << j),
                                    j,
                                    sub_reason,
                                    0u,
                                    &dctx);
                }
            }
        }

        if (j <= 1u) {
            M8010_Status_t st;
            if (M8010_GetLastStatus(id, &st) != 0u && st.valid != 0u) {
                float speed_dps = (float)st.speed_q8 * 360.0f / 256.0f;
                uint8_t speed_fresh = 0u;

                if (st.tick_ms <= now_ms &&
                    (now_ms - st.tick_ms) <= (uint32_t)NZ001_MOTOR_FEEDBACK_STALE_MS) {
                    speed_fresh = 1u;
                }
                MotorBusCtrl_MotionObsUpdate(j, pos_deg, pos_fresh, speed_dps, speed_fresh);

                if (st.error != 0u) {
                    SlaveDangerContext_t dctx;
                    memset(&dctx, 0, sizeof(dctx));
                    dctx.raw_deg = pos_deg;
                    dctx.fault_code = (uint16_t)st.error;
                    dctx.effort_value = (float)st.torque_q8 / 256.0f;
                    latch_danger_ex(NZ001_ESTOP_MOTOR_FEEDBACK,
                                    (uint8_t)(1u << j),
                                    j,
                                    NZ001_DANGER_SUB_MOTOR_FAULT,
                                    0u,
                                    &dctx);
                }
                effort_abs = axis_absf((float)st.torque_q8 / 256.0f);
                if (effort_abs >= DANGER_GO_TORQUE_ABS_NM) {
                    SlaveDangerContext_t dctx;
                    memset(&dctx, 0, sizeof(dctx));
                    dctx.raw_deg = pos_deg;
                    dctx.effort_value = effort_abs;
                    dctx.effort_prev = s_last_effort_abs[j];
                    dctx.effort_limit = DANGER_GO_TORQUE_ABS_NM;
                    latch_danger_ex(NZ001_ESTOP_SLAVE_PROTECT,
                                    (uint8_t)(1u << j),
                                    j,
                                    NZ001_DANGER_SUB_GO_TORQUE_ABS,
                                    0u,
                                    &dctx);
                } else if (axis_absf(effort_abs - s_last_effort_abs[j]) >= DANGER_GO_TORQUE_SPIKE_NM) {
                    SlaveDangerContext_t dctx;
                    memset(&dctx, 0, sizeof(dctx));
                    dctx.raw_deg = pos_deg;
                    dctx.effort_value = effort_abs;
                    dctx.effort_prev = s_last_effort_abs[j];
                    dctx.effort_limit = DANGER_GO_TORQUE_SPIKE_NM;
                    latch_danger_ex(NZ001_ESTOP_SLAVE_PROTECT,
                                    (uint8_t)(1u << j),
                                    j,
                                    NZ001_DANGER_SUB_GO_TORQUE_SPIKE,
                                    0u,
                                    &dctx);
                }
            }
        } else {
            LK_Status_t st;
            if (LK_GetLastStatus(id, &st) != 0u) {
                float speed_dps = 0.0f;
                uint8_t speed_fresh = 0u;

                if (st.valid != 0u && st.tick_ms <= now_ms &&
                    (now_ms - st.tick_ms) <= (uint32_t)NZ001_MOTOR_FEEDBACK_STALE_MS) {
                    speed_dps = (float)st.speed;
                    speed_fresh = 1u;
                }
                MotorBusCtrl_MotionObsUpdate(j, pos_deg, pos_fresh, speed_dps, speed_fresh);

                if (LK_HasFault(&st) != 0u) {
                    SlaveDangerContext_t dctx;
                    uint8_t sub_reason = NZ001_DANGER_SUB_MOTOR_FAULT;

                    memset(&dctx, 0, sizeof(dctx));
                    dctx.raw_deg = pos_deg;
                    dctx.fault_code = LK_FaultCode(&st);
                    if (st.status1_valid != 0u) {
                        if ((st.error_state & LK_ERR_MOTOR_OVERTEMP) != 0u) {
                            sub_reason = NZ001_DANGER_SUB_MOTOR_OVERTEMP;
                            dctx.temp_c = (float)st.temp;
                            dctx.temp_limit_c = DANGER_MOTOR_TEMP_LATCH_C;
                        } else if ((st.error_state & LK_ERR_DRIVER_OVERTEMP) != 0u) {
                            sub_reason = NZ001_DANGER_SUB_DRIVER_OVERTEMP;
                            dctx.temp_c = (float)st.temp;
                            dctx.temp_limit_c = DANGER_MOTOR_TEMP_LATCH_C;
                        }
                    }
                    latch_danger_ex(NZ001_ESTOP_MOTOR_FEEDBACK,
                                    (uint8_t)(1u << j),
                                    j,
                                    sub_reason,
                                    0u,
                                    &dctx);
                }
                {
                    MotorEffortKind_t effort_kind;
                    uint8_t effort_fresh = 0u;
                    float effort_signed = MotorEffort_ReadSigned(j, &effort_kind, &effort_fresh);

                    if (effort_fresh != 0u &&
                        (effort_kind == MOTOR_EFFORT_IQ_A ||
                         effort_kind == MOTOR_EFFORT_IBUS_A)) {
                        float abs_limit;
                        float spike_limit;
                        uint8_t sub_abs;
                        uint8_t sub_spike;

                        effort_abs = axis_absf(effort_signed);
                        if (effort_kind == MOTOR_EFFORT_IBUS_A) {
                            abs_limit = DANGER_LK_BUS_CURRENT_MS_A;
                            spike_limit = DANGER_LK_BUS_CURRENT_MS_SPIKE_A;
                            sub_abs = NZ001_DANGER_SUB_LK_BUS_CURRENT_ABS;
                            sub_spike = NZ001_DANGER_SUB_LK_BUS_CURRENT_SPIKE;
                        } else {
                            abs_limit = DANGER_LK_IQ_ABS_A;
                            spike_limit = DANGER_LK_IQ_SPIKE_A;
                            sub_abs = NZ001_DANGER_SUB_LK_IQ_ABS;
                            sub_spike = NZ001_DANGER_SUB_LK_IQ_SPIKE;
                        }
                        if (effort_abs >= abs_limit) {
                            SlaveDangerContext_t dctx;
                            memset(&dctx, 0, sizeof(dctx));
                            dctx.raw_deg = pos_deg;
                            dctx.effort_value = effort_abs;
                            dctx.effort_prev = s_last_effort_abs[j];
                            dctx.effort_limit = abs_limit;
                            latch_danger_ex(NZ001_ESTOP_SLAVE_PROTECT,
                                            (uint8_t)(1u << j),
                                            j,
                                            sub_abs,
                                            0u,
                                            &dctx);
                        } else if (axis_absf(effort_abs - s_last_effort_abs[j]) >= spike_limit) {
                            SlaveDangerContext_t dctx;
                            memset(&dctx, 0, sizeof(dctx));
                            dctx.raw_deg = pos_deg;
                            dctx.effort_value = effort_abs;
                            dctx.effort_prev = s_last_effort_abs[j];
                            dctx.effort_limit = spike_limit;
                            latch_danger_ex(NZ001_ESTOP_SLAVE_PROTECT,
                                            (uint8_t)(1u << j),
                                            j,
                                            sub_spike,
                                            0u,
                                            &dctx);
                        }
                    }
                }
            }
        }

        {
            int8_t temp_c = 0;

            if (danger_read_joint_temp_c(j, &temp_c) != 0u &&
                (float)temp_c >= DANGER_TEMP_MIN_VALID_C &&
                (float)temp_c >= DANGER_MOTOR_TEMP_LATCH_C &&
                danger_joint_already_latched(j) == 0u) {
                SlaveDangerContext_t dctx;

                memset(&dctx, 0, sizeof(dctx));
                dctx.raw_deg = pos_deg;
                dctx.temp_c = (float)temp_c;
                dctx.temp_limit_c = DANGER_MOTOR_TEMP_LATCH_C;
                dctx.effort_value = (float)temp_c;
                dctx.effort_limit = DANGER_MOTOR_TEMP_LATCH_C;
                latch_danger_ex(NZ001_ESTOP_SLAVE_PROTECT,
                                (uint8_t)(1u << j),
                                j,
                                NZ001_DANGER_SUB_MOTOR_OVERTEMP,
                                0u,
                                &dctx);
            }
        }

        s_last_effort_abs[j] = effort_abs;
    }
}

void ProtoMotor_SlaveService(uint32_t now_ms)
{
    if (McuProto_IsEstopLatched() != 0u && s_estop_applied == 0u) {
        apply_estop_all(NZ001_ESTOP_MAIN_SWITCH);
    }
    monitor_soft_limit_and_danger();
    home_service(now_ms);
    if (s_danger_latched != 0u) {
        apply_danger_hold_fixed();
    }
}

void ProtoMotor_SlaveClearFault(void)
{
    static const uint8_t k_lk_bus_ids[] = {6u, 1u, 2u, 3u};
    uint8_t i;

    McuProto_ClearEstop();
    s_estop_applied = 0u;
    s_last_estop_reason = 0u;
    clear_danger(1u);

    for (i = 0u; i < (uint8_t)(sizeof(k_lk_bus_ids) / sizeof(k_lk_bus_ids[0])); i++) {
        LK_SendClearError(k_lk_bus_ids[i]);
    }
}

uint8_t ProtoMotor_SlaveGetSessionId(void)
{
    return s_session_id;
}

uint8_t ProtoMotor_SlaveGetSessionOwner(void)
{
    return s_session_owner;
}
