#include "proto_motor_master.h"

#include "mcu_proto.h"
#include "stm32f1xx_hal.h"
#include <stdio.h>
#include <string.h>

static uint8_t s_session = NZ001_SESSION_MAIN_DEFAULT;

typedef struct {
    Nz001MotorStateItem item;
    uint32_t recv_ms;
    uint8_t  valid;
} ProtoMotorStateCacheEntry;

typedef struct {
    Nz001ImuCalibPayload item;
    uint32_t recv_ms;
    uint8_t  valid;
} ProtoImuCalibCacheEntry;

static ProtoMotorStateCacheEntry s_motor_cache[NZ001_JOINT_COUNT];
static ProtoImuCalibCacheEntry s_imu_calib_cache[NZ001_JOINT_COUNT];
static Nz001RobotStatePayload s_robot_state;
static uint32_t s_robot_recv_ms;
static uint8_t s_robot_valid;
static Nz001SoftLimitReportPayload s_soft_limit_report;
static uint32_t s_soft_limit_recv_ms;
static uint8_t s_soft_limit_valid;
static Nz001ImuAxisCalResultPayload s_axis_cal_result;
static uint32_t s_axis_cal_recv_ms;
static uint8_t s_axis_cal_valid;
static Nz001DangerReportPayload s_danger_report;
static uint32_t s_danger_recv_ms;
static uint8_t s_danger_valid;
static Nz001ErrorPayload s_last_error;
static uint32_t s_last_error_ms;
static uint8_t s_last_error_valid;
static Nz001MotorProfileReportPayload s_profile_report;
static uint32_t s_profile_recv_ms;
static uint8_t s_profile_valid;
static Nz001MotorHomeReportPayload s_home_report;
static uint32_t s_home_recv_ms;
static uint8_t s_home_valid;

#if MOTOR_GO_TRAJ_TRACE
typedef struct {
    Nz001MotorGoTrajTraceReportPayload hdr;
    Nz001GoTrajTraceItem items[NZ001_GO_TRAJ_TRACE_MAX_ITEMS_PER_REPORT];
} ProtoGoTrajTraceReportCache;

static ProtoGoTrajTraceReportCache s_trace_report;
static uint32_t s_trace_recv_ms;
static uint8_t s_trace_valid;
#endif /* MOTOR_GO_TRAJ_TRACE */

static uint8_t  s_poll_enabled = 0u;
static uint8_t  s_poll_joint = 0u;
static uint32_t s_poll_last_req_ms = 0u;
static ProtoMotor_DangerNotifyFn s_danger_notify_fn;
static uint32_t s_danger_notify_printed_tick;

#ifndef PROTO_MOTOR_ACK_WAIT_MS
#define PROTO_MOTOR_ACK_WAIT_MS  140u
#endif
#ifndef PROTO_MOTOR_POST_ACK_ERROR_MS
#define PROTO_MOTOR_POST_ACK_ERROR_MS  45u
#endif

static void cache_store_motor_item(const Nz001MotorStateItem *item, uint32_t recv_ms)
{
    if (item == NULL || item->joint >= NZ001_JOINT_COUNT) {
        return;
    }
    s_motor_cache[item->joint].item = *item;
    s_motor_cache[item->joint].recv_ms = recv_ms;
    s_motor_cache[item->joint].valid = 1u;
}

static uint8_t master_send_wait(uint8_t dst,
                                uint8_t type,
                                uint8_t flags,
                                uint8_t session,
                                const void *payload,
                                uint16_t payload_len)
{
    uint8_t seq = McuProto_NextSeq();
    uint32_t t0_ms = HAL_GetTick();
    uint32_t ack_ms = 0u;
    uint8_t ack_seen = 0u;

    ProtoMotor_MasterClearLastError();
    if (!McuProto_Send(dst, type, flags, session, payload, payload_len)) {
        return 0u;
    }

    while ((uint32_t)(HAL_GetTick() - t0_ms) < (uint32_t)PROTO_MOTOR_ACK_WAIT_MS) {
        McuProto_Service();
        if (s_last_error_valid != 0u &&
            s_last_error.orig_type == type &&
            s_last_error.orig_seq == seq &&
            s_last_error_ms >= t0_ms) {
            return 0u;
        }
        if (McuProto_IsAckReceived(type, seq) != 0u) {
            ack_seen = 1u;
            ack_ms = HAL_GetTick();
            break;
        }
    }
    if (ack_seen == 0u) {
        return 0u;
    }

    while ((uint32_t)(HAL_GetTick() - ack_ms) < (uint32_t)PROTO_MOTOR_POST_ACK_ERROR_MS) {
        McuProto_Service();
        if (s_last_error_valid != 0u &&
            s_last_error.orig_type == type &&
            s_last_error.orig_seq == seq &&
            s_last_error_ms >= t0_ms) {
            return 0u;
        }
    }
    return 1u;
}

void ProtoMotor_MasterInit(void)
{
    s_session = NZ001_SESSION_MAIN_DEFAULT;
    memset(s_motor_cache, 0, sizeof(s_motor_cache));
    memset(s_imu_calib_cache, 0, sizeof(s_imu_calib_cache));
    memset(&s_robot_state, 0, sizeof(s_robot_state));
    s_robot_recv_ms = 0u;
    s_robot_valid = 0u;
    memset(&s_soft_limit_report, 0, sizeof(s_soft_limit_report));
    s_soft_limit_recv_ms = 0u;
    s_soft_limit_valid = 0u;
    s_poll_enabled = 0u;
    s_poll_joint = 0u;
    s_poll_last_req_ms = 0u;
    memset(&s_axis_cal_result, 0, sizeof(s_axis_cal_result));
    s_axis_cal_recv_ms = 0u;
    s_axis_cal_valid = 0u;
    memset(&s_danger_report, 0, sizeof(s_danger_report));
    s_danger_recv_ms = 0u;
    s_danger_valid = 0u;
    memset(&s_last_error, 0, sizeof(s_last_error));
    s_last_error_ms = 0u;
    s_last_error_valid = 0u;
    memset(&s_profile_report, 0, sizeof(s_profile_report));
    s_profile_recv_ms = 0u;
    s_profile_valid = 0u;
    memset(&s_home_report, 0, sizeof(s_home_report));
    s_home_recv_ms = 0u;
    s_home_valid = 0u;
#if MOTOR_GO_TRAJ_TRACE
    memset(&s_trace_report, 0, sizeof(s_trace_report));
    s_trace_recv_ms = 0u;
    s_trace_valid = 0u;
#endif
    s_danger_notify_fn = NULL;
    s_danger_notify_printed_tick = 0u;
}

void ProtoMotor_MasterSetSession(uint8_t session_id)
{
    s_session = session_id;
}

void ProtoMotor_MasterSetDangerNotifyHandler(ProtoMotor_DangerNotifyFn fn)
{
    s_danger_notify_fn = fn;
    s_danger_notify_printed_tick = 0u;
}

void ProtoMotor_MasterOnRxFrame(const Nz001Frame *frame)
{
    uint32_t now_ms;
    uint16_t item_count;
    uint16_t idx;

    if (frame == NULL) {
        return;
    }

    now_ms = HAL_GetTick();

    if (frame->type == NZ001_MSG_ERROR) {
        if (frame->len < sizeof(Nz001ErrorPayload)) {
            return;
        }
        memcpy(&s_last_error, frame->payload, sizeof(s_last_error));
        s_last_error_ms = now_ms;
        s_last_error_valid = 1u;
        return;
    }

    if (frame->type == NZ001_MSG_MOTOR_STATE_REPORT) {
        if (frame->len < sizeof(Nz001MotorStateItem)) {
            return;
        }
        item_count = (uint16_t)(frame->len / (uint16_t)sizeof(Nz001MotorStateItem));
        for (idx = 0u; idx < item_count; idx++) {
            const Nz001MotorStateItem *item =
                (const Nz001MotorStateItem *)(const void *)&frame->payload[idx * sizeof(Nz001MotorStateItem)];
            cache_store_motor_item(item, now_ms);
        }
        return;
    }

    if (frame->type == NZ001_MSG_MOTOR_PROFILE_REPORT) {
        if (frame->len < sizeof(Nz001MotorProfileReportPayload)) {
            return;
        }
        memcpy(&s_profile_report, frame->payload, sizeof(s_profile_report));
        s_profile_recv_ms = now_ms;
        s_profile_valid = 1u;
        return;
    }

#if MOTOR_GO_TRAJ_TRACE
    if (frame->type == NZ001_MSG_MOTOR_GO_TRAJ_TRACE_REPORT) {
        Nz001MotorGoTrajTraceReportPayload hdr;
        uint16_t expect_len;
        uint8_t count;

        if (frame->len < sizeof(Nz001MotorGoTrajTraceReportPayload)) {
            return;
        }
        memcpy(&hdr, frame->payload, sizeof(hdr));
        count = hdr.count;
        if (count > NZ001_GO_TRAJ_TRACE_MAX_ITEMS_PER_REPORT) {
            count = NZ001_GO_TRAJ_TRACE_MAX_ITEMS_PER_REPORT;
        }
        expect_len = (uint16_t)(sizeof(hdr) +
                                (uint16_t)count * (uint16_t)sizeof(Nz001GoTrajTraceItem));
        if (frame->len < expect_len) {
            return;
        }
        s_trace_report.hdr = hdr;
        s_trace_report.hdr.count = count;
        if (count > 0u) {
            memcpy(s_trace_report.items,
                   frame->payload + sizeof(hdr),
                   (size_t)count * sizeof(Nz001GoTrajTraceItem));
        }
        s_trace_recv_ms = now_ms;
        s_trace_valid = 1u;
        return;
    }
#endif /* MOTOR_GO_TRAJ_TRACE */

    if (frame->type == NZ001_MSG_ROBOT_STATE_REPORT) {
        if (frame->len < sizeof(Nz001RobotStatePayload)) {
            return;
        }
        memcpy(&s_robot_state, frame->payload, sizeof(s_robot_state));
        s_robot_recv_ms = now_ms;
        s_robot_valid = 1u;
        return;
    }

    if (frame->type == NZ001_MSG_MOTOR_SOFT_LIMIT_REPORT) {
        if (frame->len < sizeof(Nz001SoftLimitReportPayload)) {
            return;
        }
        memcpy(&s_soft_limit_report, frame->payload, sizeof(s_soft_limit_report));
        s_soft_limit_recv_ms = now_ms;
        s_soft_limit_valid = 1u;
        return;
    }

    if (frame->type == NZ001_MSG_MOTOR_DANGER_REPORT) {
        if (frame->len < sizeof(Nz001DangerReportPayload)) {
            return;
        }
        memcpy(&s_danger_report, frame->payload, sizeof(s_danger_report));
        s_danger_recv_ms = now_ms;
        s_danger_valid = 1u;
        if ((frame->flags & NZ001_FLG_RESP) == 0u &&
            s_danger_notify_fn != NULL &&
            s_danger_report.valid != 0u &&
            s_danger_report.tick_ms != s_danger_notify_printed_tick) {
            s_danger_notify_printed_tick = s_danger_report.tick_ms;
            s_danger_notify_fn(&s_danger_report);
        }
        return;
    }

    if (frame->type == NZ001_MSG_IMU_AXIS_CAL_FINISH &&
        (frame->flags & NZ001_FLG_RESP) != 0u) {
        if (frame->len < sizeof(Nz001ImuAxisCalResultPayload)) {
            return;
        }
        memcpy(&s_axis_cal_result, frame->payload, sizeof(s_axis_cal_result));
        s_axis_cal_recv_ms = now_ms;
        s_axis_cal_valid = 1u;
        return;
    }

    if (frame->type == NZ001_MSG_IMU_CALIB_GET &&
        (frame->flags & NZ001_FLG_RESP) != 0u) {
        Nz001ImuCalibPayload payload;
        if (frame->len < sizeof(payload)) {
            return;
        }
        memcpy(&payload, frame->payload, sizeof(payload));
        if (payload.joint >= NZ001_JOINT_COUNT) {
            return;
        }
        s_imu_calib_cache[payload.joint].item = payload;
        s_imu_calib_cache[payload.joint].recv_ms = now_ms;
        s_imu_calib_cache[payload.joint].valid = 1u;
        return;
    }

    if (frame->type == NZ001_MSG_MOTOR_HOME_REPORT &&
        (frame->flags & NZ001_FLG_RESP) != 0u) {
        if (frame->len < sizeof(Nz001MotorHomeReportPayload)) {
            return;
        }
        memcpy(&s_home_report, frame->payload, sizeof(s_home_report));
        s_home_recv_ms = now_ms;
        s_home_valid = 1u;
    }
}

uint8_t ProtoMotor_MasterRequestMotorState(uint8_t joint)
{
    Nz001JointOnlyPayload payload;

    if (joint != NZ001_MOTOR_STATE_JOINT_ALL && joint >= NZ001_JOINT_COUNT) {
        return 0u;
    }

    payload.joint = joint;
    return McuProto_Send(NZ001_NODE_MOTOR,
                         NZ001_MSG_MOTOR_STATE_GET,
                         NZ001_FLG_ACK_REQ,
                         0u,
                         &payload,
                         (uint16_t)sizeof(payload));
}

uint8_t ProtoMotor_MasterRequestRobotState(void)
{
    return McuProto_Send(NZ001_NODE_MOTOR,
                         NZ001_MSG_ROBOT_STATE_GET,
                         NZ001_FLG_ACK_REQ,
                         0u,
                         NULL,
                         0u);
}

uint8_t ProtoMotor_MasterGetMotorState(uint8_t joint, Nz001MotorStateItem *out)
{
    if (out == NULL || joint >= NZ001_JOINT_COUNT ||
        s_motor_cache[joint].valid == 0u) {
        return 0u;
    }

    *out = s_motor_cache[joint].item;
    return 1u;
}

uint8_t ProtoMotor_MasterGetMotorStateIfFresh(uint8_t joint,
                                              Nz001MotorStateItem *out,
                                              uint32_t max_age_ms)
{
    uint32_t now_ms;
    uint32_t age_ms;

    if (!ProtoMotor_MasterGetMotorState(joint, out)) {
        return 0u;
    }
    if ((out->flags & NZ001_MOTOR_ST_VALID) == 0u) {
        return 0u;
    }

    if (max_age_ms == 0u) {
        max_age_ms = (uint32_t)PROTO_MOTOR_STATE_POLL_MS * 3u;
    }

    now_ms = HAL_GetTick();
    age_ms = now_ms - s_motor_cache[joint].recv_ms;
    if (age_ms > max_age_ms) {
        return 0u;
    }
    return 1u;
}

void ProtoMotor_MasterPollSetJoint(uint8_t joint)
{
    if (joint >= NZ001_JOINT_COUNT) {
        ProtoMotor_MasterPollDisable();
        return;
    }

    s_poll_joint = joint;
    s_poll_enabled = 1u;
    s_poll_last_req_ms = 0u;
}

void ProtoMotor_MasterPollDisable(void)
{
    s_poll_enabled = 0u;
}

void ProtoMotor_MasterPollService(uint32_t now_ms)
{
    if (s_poll_enabled == 0u || s_poll_joint >= NZ001_JOINT_COUNT) {
        return;
    }

    if (s_poll_last_req_ms != 0u &&
        (uint32_t)(now_ms - s_poll_last_req_ms) < (uint32_t)PROTO_MOTOR_STATE_POLL_MS) {
        return;
    }

    if (ProtoMotor_MasterRequestMotorState(s_poll_joint) != 0u) {
        s_poll_last_req_ms = now_ms;
    }
}

uint8_t ProtoMotor_MasterGetRobotState(Nz001RobotStatePayload *out)
{
    if (out == NULL || s_robot_valid == 0u) {
        return 0u;
    }

    *out = s_robot_state;
    return 1u;
}

uint8_t ProtoMotor_MasterGetLastError(Nz001ErrorPayload *out, uint32_t *age_ms)
{
    if (s_last_error_valid == 0u) {
        return 0u;
    }
    if (out != NULL) {
        *out = s_last_error;
    }
    if (age_ms != NULL) {
        *age_ms = HAL_GetTick() - s_last_error_ms;
    }
    return 1u;
}

void ProtoMotor_MasterClearLastError(void)
{
    memset(&s_last_error, 0, sizeof(s_last_error));
    s_last_error_ms = 0u;
    s_last_error_valid = 0u;
}

const char *ProtoMotor_MasterErrorName(uint16_t err_code)
{
    switch (err_code) {
    case NZ001_ERR_BAD_CRC: return "bad_crc";
    case NZ001_ERR_BAD_LEN: return "bad_len";
    case NZ001_ERR_BAD_SESSION: return "bad_session";
    case NZ001_ERR_SESSION_BUSY: return "session_busy";
    case NZ001_ERR_ESTOP_ACTIVE: return "estop_active";
    case NZ001_ERR_JOINT_RANGE: return "joint_range";
    case NZ001_ERR_MOTOR_OFFLINE: return "motor_offline";
    case NZ001_ERR_IMU_STALE: return "imu_stale";
    case NZ001_ERR_DEV_NOT_ACTIVE: return "dev_not_active";
    case NZ001_ERR_UNSUPPORTED: return "unsupported";
    case NZ001_ERR_SOFT_LIMIT: return "soft_limit";
    case NZ001_ERR_DANGER_ACTIVE: return "danger_active";
    default: return "unknown";
    }
}

const char *ProtoMotor_MasterDangerSubName(uint8_t sub_reason)
{
    switch (sub_reason) {
    case NZ001_DANGER_SUB_LIMIT_REF_STALE: return "limit_ref_stale";
    case NZ001_DANGER_SUB_LIMIT_REF_INVALID: return "limit_ref_invalid";
    case NZ001_DANGER_SUB_LIMIT_RUNTIME_MIN: return "limit_runtime_min";
    case NZ001_DANGER_SUB_LIMIT_RUNTIME_MAX: return "limit_runtime_max";
    case NZ001_DANGER_SUB_LIMIT_CMD_MIN: return "limit_cmd_min";
    case NZ001_DANGER_SUB_LIMIT_CMD_MAX: return "limit_cmd_max";
    case NZ001_DANGER_SUB_GO_TORQUE_ABS: return "go_torque_abs";
    case NZ001_DANGER_SUB_GO_TORQUE_SPIKE: return "go_torque_spike";
    case NZ001_DANGER_SUB_LK_IQ_ABS: return "lk_iq_abs";
    case NZ001_DANGER_SUB_LK_IQ_SPIKE: return "lk_iq_spike";
    case NZ001_DANGER_SUB_LK_BUS_CURRENT_ABS: return "lk_bus_current_abs";
    case NZ001_DANGER_SUB_LK_BUS_CURRENT_SPIKE: return "lk_bus_current_spike";
    case NZ001_DANGER_SUB_MOTOR_OVERTEMP: return "motor_overtemp";
    case NZ001_DANGER_SUB_DRIVER_OVERTEMP: return "driver_overtemp";
    case NZ001_DANGER_SUB_MOTOR_FAULT: return "motor_fault";
    case NZ001_DANGER_SUB_MANUAL_SET: return "manual_set";
    default: return "none";
    }
}

const char *ProtoMotor_MasterMotionDirName(int8_t motion_dir)
{
    if (motion_dir > 0) {
        return "pos";
    }
    if (motion_dir < 0) {
        return "neg";
    }
    return "unknown";
}

const char *ProtoMotor_MasterDangerActionStr(uint8_t action_flags)
{
    static char s_danger_action_buf[24];
    size_t used = 0u;

    if (action_flags == 0u) {
        return "none";
    }
    if ((action_flags & NZ001_DANGER_ACT_UNLOAD) != 0u) {
        return "unload";
    }
    s_danger_action_buf[0] = '\0';
    if ((action_flags & NZ001_DANGER_ACT_HOLD) != 0u) {
        used = (size_t)snprintf(s_danger_action_buf,
                                sizeof(s_danger_action_buf),
                                "hold");
    }
    if ((action_flags & NZ001_DANGER_ACT_RETREAT) != 0u) {
        (void)snprintf(s_danger_action_buf + used,
                       sizeof(s_danger_action_buf) - used,
                       "%sretreat",
                       (used > 0u) ? "+" : "");
    }
    if (s_danger_action_buf[0] == '\0') {
        return "none";
    }
    return s_danger_action_buf;
}

static uint8_t fetch_wait_motor_state(uint8_t joint,
                                      uint32_t t0_ms,
                                      uint32_t timeout_ms,
                                      Nz001MotorStateItem *out)
{
    while ((uint32_t)(HAL_GetTick() - t0_ms) < timeout_ms) {
        McuProto_Service();
        if (ProtoMotor_MasterGetMotorState(joint, out) != 0u &&
            s_motor_cache[joint].recv_ms >= t0_ms) {
            return 1u;
        }
    }
    return ProtoMotor_MasterGetMotorState(joint, out);
}

uint8_t ProtoMotor_MasterFetchMotorState(uint8_t joint,
                                         uint32_t timeout_ms,
                                         Nz001MotorStateItem *out)
{
    uint32_t t0_ms;

    if (out == NULL) {
        return 0u;
    }
    if (joint != NZ001_MOTOR_STATE_JOINT_ALL && joint >= NZ001_JOINT_COUNT) {
        return 0u;
    }
    if (timeout_ms == 0u) {
        timeout_ms = (uint32_t)PROTO_MOTOR_STATE_FETCH_MS;
    }

    t0_ms = HAL_GetTick();
    if (ProtoMotor_MasterRequestMotorState(joint) == 0u) {
        return 0u;
    }

    if (joint == NZ001_MOTOR_STATE_JOINT_ALL) {
        uint8_t ok = 0u;
        for (uint8_t j = 0u; j < NZ001_JOINT_COUNT; j++) {
            Nz001MotorStateItem item;
            if (fetch_wait_motor_state(j, t0_ms, timeout_ms, &item) != 0u) {
                ok = 1u;
                if (j == 0u) {
                    *out = item;
                }
            }
        }
        return ok;
    }

    return fetch_wait_motor_state(joint, t0_ms, timeout_ms, out);
}

uint8_t ProtoMotor_MasterFetchRobotState(uint32_t timeout_ms,
                                         Nz001RobotStatePayload *out)
{
    uint32_t t0_ms;

    if (out == NULL) {
        return 0u;
    }
    if (timeout_ms == 0u) {
        timeout_ms = (uint32_t)PROTO_MOTOR_STATE_FETCH_MS;
    }

    t0_ms = HAL_GetTick();
    if (ProtoMotor_MasterRequestRobotState() == 0u) {
        return 0u;
    }

    while ((uint32_t)(HAL_GetTick() - t0_ms) < timeout_ms) {
        McuProto_Service();
        if (ProtoMotor_MasterGetRobotState(out) != 0u && s_robot_recv_ms >= t0_ms) {
            return 1u;
        }
    }
    return ProtoMotor_MasterGetRobotState(out);
}

uint8_t ProtoMotor_MasterSetOne(uint8_t joint,
                                float target_deg,
                                uint8_t mode,
                                uint8_t hold_enable)
{
    Nz001MotorSetOnePayload payload;

    memset(&payload, 0, sizeof(payload));
    payload.joint = joint;
    payload.motor_id = 0u;
    payload.mode = mode;
    payload.flags = (hold_enable != 0u) ? NZ001_MOTOR_FLAG_HOLD_EN : 0u;
    payload.target_deg = target_deg;

    return master_send_wait(NZ001_NODE_MOTOR,
                            NZ001_MSG_MOTOR_SET_ONE,
                            NZ001_FLG_ACK_REQ,
                            s_session,
                            &payload,
                            (uint16_t)sizeof(payload));
}

uint8_t ProtoMotor_MasterSetAll(uint8_t mask,
                                const uint8_t mode[6],
                                const float target_deg[6])
{
    Nz001MotorSetAllPayload payload;

    memset(&payload, 0, sizeof(payload));
    payload.mask = mask;
    if (mode != NULL) {
        memcpy(payload.mode, mode, 6u);
    }
    if (target_deg != NULL) {
        memcpy(payload.target_deg, target_deg, sizeof(payload.target_deg));
    }

    return master_send_wait(NZ001_NODE_MOTOR,
                            NZ001_MSG_MOTOR_SET_ALL,
                            NZ001_FLG_ACK_REQ,
                            s_session,
                            &payload,
                            (uint16_t)sizeof(payload));
}

uint8_t ProtoMotor_MasterHoldSet(uint8_t joint, uint8_t enabled)
{
    Nz001MotorHoldPayload payload;

    payload.joint = joint;
    payload.enabled = (enabled != 0u) ? 1u : 0u;

    return master_send_wait(NZ001_NODE_MOTOR,
                            NZ001_MSG_MOTOR_HOLD_SET,
                            NZ001_FLG_ACK_REQ,
                            s_session,
                            &payload,
                            (uint16_t)sizeof(payload));
}

uint8_t ProtoMotor_MasterModeSetGlobal(uint8_t mode)
{
    Nz001MotorModeSetPayload payload;

    memset(&payload, 0, sizeof(payload));
    payload.scope = NZ001_MOTOR_MODE_SCOPE_GLOBAL;
    payload.mode = mode;

    return master_send_wait(NZ001_NODE_MOTOR,
                            NZ001_MSG_MOTOR_MODE_SET,
                            NZ001_FLG_ACK_REQ,
                            s_session,
                            &payload,
                            (uint16_t)sizeof(payload));
}

uint8_t ProtoMotor_MasterModeSetJoint(uint8_t joint, uint8_t mode)
{
    Nz001MotorModeSetPayload payload;

    memset(&payload, 0, sizeof(payload));
    payload.scope = NZ001_MOTOR_MODE_SCOPE_JOINT;
    payload.joint = joint;
    payload.mode = mode;

    return master_send_wait(NZ001_NODE_MOTOR,
                            NZ001_MSG_MOTOR_MODE_SET,
                            NZ001_FLG_ACK_REQ,
                            s_session,
                            &payload,
                            (uint16_t)sizeof(payload));
}

uint8_t ProtoMotor_MasterProfileSet(uint8_t mode_idx,
                                    const Nz001MotorProfilePayload *profile)
{
    Nz001MotorProfileSetPayload payload;

    if (profile == NULL || mode_idx >= NZ001_MOTOR_PROFILE_COUNT) {
        return 0u;
    }

    memset(&payload, 0, sizeof(payload));
    payload.mode_idx = mode_idx;
    payload.profile = *profile;

    return master_send_wait(NZ001_NODE_MOTOR,
                            NZ001_MSG_MOTOR_PROFILE_SET,
                            NZ001_FLG_ACK_REQ,
                            s_session,
                            &payload,
                            (uint16_t)sizeof(payload));
}

uint8_t ProtoMotor_MasterProfileSave(void)
{
    return master_send_wait(NZ001_NODE_MOTOR,
                            NZ001_MSG_MOTOR_PROFILE_SAVE,
                            NZ001_FLG_ACK_REQ,
                            s_session,
                            NULL,
                            0u);
}

uint8_t ProtoMotor_MasterProfileSaveOne(uint8_t mode_idx)
{
    Nz001MotorProfileSavePayload payload;

    if (mode_idx >= NZ001_MOTOR_PROFILE_COUNT) {
        return 0u;
    }
    memset(&payload, 0, sizeof(payload));
    payload.mode_idx = mode_idx;

    return master_send_wait(NZ001_NODE_MOTOR,
                            NZ001_MSG_MOTOR_PROFILE_SAVE,
                            NZ001_FLG_ACK_REQ,
                            s_session,
                            &payload,
                            (uint16_t)sizeof(payload));
}

uint8_t ProtoMotor_MasterProfileGet(uint8_t mode_idx)
{
    Nz001MotorProfileGetPayload payload;

    if (mode_idx >= NZ001_MOTOR_PROFILE_COUNT) {
        return 0u;
    }

    memset(&payload, 0, sizeof(payload));
    payload.mode_idx = mode_idx;
    return McuProto_Send(NZ001_NODE_MOTOR,
                         NZ001_MSG_MOTOR_PROFILE_GET,
                         NZ001_FLG_ACK_REQ,
                         s_session,
                         &payload,
                         (uint16_t)sizeof(payload));
}

uint8_t ProtoMotor_MasterGetProfile(uint8_t mode_idx, Nz001MotorProfilePayload *out)
{
    if (out == NULL ||
        mode_idx >= NZ001_MOTOR_PROFILE_COUNT ||
        s_profile_valid == 0u ||
        s_profile_report.mode_idx != mode_idx) {
        return 0u;
    }
    *out = s_profile_report.profile;
    return 1u;
}

uint8_t ProtoMotor_MasterFetchProfile(uint8_t mode_idx,
                                      uint32_t timeout_ms,
                                      Nz001MotorProfilePayload *out)
{
    uint32_t t0_ms;

    if (out == NULL || mode_idx >= NZ001_MOTOR_PROFILE_COUNT) {
        return 0u;
    }
    if (timeout_ms == 0u) {
        timeout_ms = (uint32_t)PROTO_MOTOR_STATE_FETCH_MS;
    }

    t0_ms = HAL_GetTick();
    if (ProtoMotor_MasterProfileGet(mode_idx) == 0u) {
        return 0u;
    }

    while ((uint32_t)(HAL_GetTick() - t0_ms) < timeout_ms) {
        McuProto_Service();
        if (s_profile_valid != 0u &&
            s_profile_recv_ms >= t0_ms &&
            s_profile_report.mode_idx == mode_idx) {
            *out = s_profile_report.profile;
            return 1u;
        }
    }
    return 0u;
}

uint8_t ProtoMotor_MasterStop(uint8_t joint)
{
    Nz001JointOnlyPayload payload;

    payload.joint = joint;

    return master_send_wait(NZ001_NODE_MOTOR,
                            NZ001_MSG_MOTOR_STOP,
                            NZ001_FLG_ACK_REQ,
                            s_session,
                            &payload,
                            (uint16_t)sizeof(payload));
}

uint8_t ProtoMotor_MasterEstop(uint8_t reason, uint16_t detail)
{
    Nz001EstopPayload payload;

    payload.source = NZ001_NODE_MAIN;
    payload.reason = reason;
    payload.detail = detail;

    return McuProto_Send(NZ001_NODE_BCAST,
                         NZ001_MSG_ESTOP,
                         (uint8_t)(NZ001_FLG_ACK_REQ | NZ001_FLG_URGENT),
                         0u,
                         &payload,
                         (uint16_t)sizeof(payload));
}

uint8_t ProtoMotor_MasterClearFault(void)
{
    return master_send_wait(NZ001_NODE_MOTOR,
                            NZ001_MSG_CLEAR_FAULT,
                            NZ001_FLG_ACK_REQ,
                            s_session,
                            NULL,
                            0u);
}

uint8_t ProtoMotor_MasterSoftLimitSet(uint8_t joint,
                                      uint8_t enabled,
                                      float min_deg,
                                      float max_deg,
                                      uint8_t ref_flags,
                                      float ref_zero_deg,
                                      const float ref_axis[3])
{
    Nz001SoftLimitSetPayload payload;

    if (joint >= NZ001_JOINT_COUNT) {
        return 0u;
    }
    if (enabled != NZ001_SOFT_LIMIT_ENABLED_DISABLE &&
        enabled != NZ001_SOFT_LIMIT_ENABLED_ENABLE &&
        enabled != NZ001_SOFT_LIMIT_ENABLED_RESUME &&
        enabled != NZ001_SOFT_LIMIT_ENABLED_SAMPLE &&
        enabled != NZ001_SOFT_LIMIT_ENABLED_REF_UPDATE) {
        return 0u;
    }
    memset(&payload, 0, sizeof(payload));
    payload.joint = joint;
    payload.enabled = enabled;
    payload.ref_flags = ref_flags;
    payload.min_deg = min_deg;
    payload.max_deg = max_deg;
    payload.ref_zero_deg = ref_zero_deg;
    if (ref_axis != NULL) {
        payload.ref_axis[0] = ref_axis[0];
        payload.ref_axis[1] = ref_axis[1];
        payload.ref_axis[2] = ref_axis[2];
    }
    return master_send_wait(NZ001_NODE_MOTOR,
                            NZ001_MSG_MOTOR_SOFT_LIMIT_SET,
                            NZ001_FLG_ACK_REQ,
                            s_session,
                            &payload,
                            (uint16_t)sizeof(payload));
}

uint8_t ProtoMotor_MasterSoftLimitRefUpdate(uint8_t joint,
                                            uint8_t ref_flags,
                                            float ref_zero_deg,
                                            const float ref_axis[3])
{
    return ProtoMotor_MasterSoftLimitSet(joint,
                                         NZ001_SOFT_LIMIT_ENABLED_REF_UPDATE,
                                         0.0f,
                                         0.0f,
                                         ref_flags,
                                         ref_zero_deg,
                                         ref_axis);
}

uint8_t ProtoMotor_MasterSoftLimitSample(uint8_t joint,
                                         float min_deg,
                                         float max_deg,
                                         uint8_t ref_flags,
                                         float ref_zero_deg,
                                         const float ref_axis[3])
{
    return ProtoMotor_MasterSoftLimitSet(joint,
                                         NZ001_SOFT_LIMIT_ENABLED_SAMPLE,
                                         min_deg,
                                         max_deg,
                                         ref_flags,
                                         ref_zero_deg,
                                         ref_axis);
}

uint8_t ProtoMotor_MasterSoftLimitGet(uint8_t joint)
{
    Nz001SoftLimitGetPayload payload;

    if (joint >= NZ001_JOINT_COUNT) {
        return 0u;
    }
    memset(&payload, 0, sizeof(payload));
    payload.joint = joint;
    return McuProto_Send(NZ001_NODE_MOTOR,
                         NZ001_MSG_MOTOR_SOFT_LIMIT_GET,
                         NZ001_FLG_ACK_REQ,
                         s_session,
                         &payload,
                         (uint16_t)sizeof(payload));
}

uint8_t ProtoMotor_MasterSoftLimitSave(void)
{
    return McuProto_Send(NZ001_NODE_MOTOR,
                         NZ001_MSG_MOTOR_SOFT_LIMIT_SAVE,
                         NZ001_FLG_ACK_REQ,
                         s_session,
                         NULL,
                         0u);
}

uint8_t ProtoMotor_MasterGetSoftLimitReport(Nz001SoftLimitReportPayload *out)
{
    if (out == NULL || s_soft_limit_valid == 0u) {
        return 0u;
    }
    *out = s_soft_limit_report;
    return 1u;
}

uint8_t ProtoMotor_MasterFetchSoftLimitReport(uint8_t joint,
                                              uint32_t timeout_ms,
                                              Nz001SoftLimitReportPayload *out)
{
    uint32_t t0_ms;

    if (out == NULL || joint >= NZ001_JOINT_COUNT) {
        return 0u;
    }
    if (timeout_ms == 0u) {
        timeout_ms = (uint32_t)PROTO_MOTOR_STATE_FETCH_MS;
    }

    t0_ms = HAL_GetTick();
    if (ProtoMotor_MasterSoftLimitGet(joint) == 0u) {
        return 0u;
    }

    while ((uint32_t)(HAL_GetTick() - t0_ms) < timeout_ms) {
        McuProto_Service();
        if (s_soft_limit_valid != 0u &&
            s_soft_limit_recv_ms >= t0_ms &&
            s_soft_limit_report.joint == joint) {
            *out = s_soft_limit_report;
            return 1u;
        }
    }
    return 0u;
}

uint8_t ProtoMotor_MasterDangerGet(void)
{
    return McuProto_Send(NZ001_NODE_MOTOR,
                         NZ001_MSG_MOTOR_DANGER_REPORT,
                         NZ001_FLG_ACK_REQ,
                         s_session,
                         NULL,
                         0u);
}

uint8_t ProtoMotor_MasterGetDangerReport(Nz001DangerReportPayload *out)
{
    if (out == NULL || s_danger_valid == 0u) {
        return 0u;
    }
    *out = s_danger_report;
    return 1u;
}

uint8_t ProtoMotor_MasterFetchDangerReport(uint32_t timeout_ms,
                                          Nz001DangerReportPayload *out)
{
    uint32_t t0_ms;

    if (out == NULL) {
        return 0u;
    }
    if (timeout_ms == 0u) {
        timeout_ms = (uint32_t)PROTO_MOTOR_STATE_FETCH_MS;
    }

    t0_ms = HAL_GetTick();
    if (ProtoMotor_MasterDangerGet() == 0u) {
        return 0u;
    }

    while ((uint32_t)(HAL_GetTick() - t0_ms) < timeout_ms) {
        McuProto_Service();
        if (s_danger_valid != 0u && s_danger_recv_ms >= t0_ms) {
            *out = s_danger_report;
            return 1u;
        }
    }
    return 0u;
}

uint8_t ProtoMotor_MasterDangerSet(uint8_t reason, uint8_t joint, uint16_t detail)
{
    Nz001DangerSetPayload payload;

    memset(&payload, 0, sizeof(payload));
    payload.reason = reason;
    payload.joint = joint;
    payload.detail = detail;
    return master_send_wait(NZ001_NODE_MOTOR,
                            NZ001_MSG_MOTOR_DANGER_SET,
                            (uint8_t)(NZ001_FLG_ACK_REQ | NZ001_FLG_URGENT),
                            s_session,
                            &payload,
                            (uint16_t)sizeof(payload));
}

uint8_t ProtoMotor_MasterDangerClear(void)
{
    return master_send_wait(NZ001_NODE_MOTOR,
                            NZ001_MSG_MOTOR_DANGER_CLEAR,
                            NZ001_FLG_ACK_REQ,
                            s_session,
                            NULL,
                            0u);
}

uint8_t ProtoMotor_MasterAxisCalBegin(uint8_t joint, uint8_t max_samples)
{
    Nz001ImuAxisCalBeginPayload payload;

    if (joint >= NZ001_JOINT_COUNT || max_samples == 0u) {
        return 0u;
    }
    memset(&payload, 0, sizeof(payload));
    payload.joint = joint;
    payload.max_samples = max_samples;
    return McuProto_Send(NZ001_NODE_MOTOR,
                         NZ001_MSG_IMU_AXIS_CAL_BEGIN,
                         NZ001_FLG_ACK_REQ,
                         s_session,
                         &payload,
                         (uint16_t)sizeof(payload));
}

uint8_t ProtoMotor_MasterAxisCalSample(uint8_t joint,
                                       uint8_t sample_idx,
                                       float motor_deg,
                                       const float rel_cp[4])
{
    Nz001ImuAxisCalSamplePayload payload;

    if (joint >= NZ001_JOINT_COUNT || rel_cp == NULL) {
        return 0u;
    }
    memset(&payload, 0, sizeof(payload));
    payload.joint = joint;
    payload.sample_idx = sample_idx;
    payload.motor_deg = motor_deg;
    payload.rel_cp[0] = rel_cp[0];
    payload.rel_cp[1] = rel_cp[1];
    payload.rel_cp[2] = rel_cp[2];
    payload.rel_cp[3] = rel_cp[3];

    return McuProto_Send(NZ001_NODE_MOTOR,
                         NZ001_MSG_IMU_AXIS_CAL_SAMPLE,
                         NZ001_FLG_ACK_REQ,
                         s_session,
                         &payload,
                         (uint16_t)sizeof(payload));
}

uint8_t ProtoMotor_MasterAxisCalFinish(uint8_t joint,
                                       uint32_t timeout_ms,
                                       Nz001ImuAxisCalResultPayload *out)
{
    Nz001ImuAxisCalFinishPayload payload;
    uint32_t t0_ms;

    if (joint >= NZ001_JOINT_COUNT || out == NULL) {
        return 0u;
    }
    if (timeout_ms == 0u) {
        timeout_ms = (uint32_t)PROTO_MOTOR_AXIS_CAL_FETCH_MS;
    }

    memset(&payload, 0, sizeof(payload));
    payload.joint = joint;
    t0_ms = HAL_GetTick();
    if (!McuProto_Send(NZ001_NODE_MOTOR,
                       NZ001_MSG_IMU_AXIS_CAL_FINISH,
                       NZ001_FLG_ACK_REQ,
                       s_session,
                       &payload,
                       (uint16_t)sizeof(payload))) {
        return 0u;
    }

    while ((uint32_t)(HAL_GetTick() - t0_ms) < timeout_ms) {
        McuProto_Service();
        if (s_axis_cal_valid != 0u &&
            s_axis_cal_recv_ms >= t0_ms &&
            s_axis_cal_result.joint == joint) {
            *out = s_axis_cal_result;
            return (out->status != 0u) ? 1u : 0u;
        }
    }
    return 0u;
}

uint8_t ProtoMotor_MasterImuCalibGet(uint8_t joint)
{
    Nz001ImuCalibGetPayload payload;

    if (joint >= NZ001_JOINT_COUNT) {
        return 0u;
    }
    memset(&payload, 0, sizeof(payload));
    payload.joint = joint;
    return McuProto_Send(NZ001_NODE_MOTOR,
                         NZ001_MSG_IMU_CALIB_GET,
                         NZ001_FLG_ACK_REQ,
                         s_session,
                         &payload,
                         (uint16_t)sizeof(payload));
}

uint8_t ProtoMotor_MasterGetImuCalib(uint8_t joint, Nz001ImuCalibPayload *out)
{
    if (out == NULL ||
        joint >= NZ001_JOINT_COUNT ||
        s_imu_calib_cache[joint].valid == 0u) {
        return 0u;
    }
    *out = s_imu_calib_cache[joint].item;
    return 1u;
}

uint8_t ProtoMotor_MasterFetchImuCalib(uint8_t joint,
                                       uint32_t timeout_ms,
                                       Nz001ImuCalibPayload *out)
{
    uint32_t t0_ms;

    if (out == NULL || joint >= NZ001_JOINT_COUNT) {
        return 0u;
    }
    if (timeout_ms == 0u) {
        timeout_ms = (uint32_t)PROTO_MOTOR_STATE_FETCH_MS;
    }

    t0_ms = HAL_GetTick();
    if (ProtoMotor_MasterImuCalibGet(joint) == 0u) {
        return 0u;
    }

    while ((uint32_t)(HAL_GetTick() - t0_ms) < timeout_ms) {
        McuProto_Service();
        if (s_last_error_valid != 0u &&
            s_last_error.orig_type == NZ001_MSG_IMU_CALIB_GET &&
            s_last_error_ms >= t0_ms) {
            return 0u;
        }
        if (s_imu_calib_cache[joint].valid != 0u &&
            s_imu_calib_cache[joint].recv_ms >= t0_ms) {
            *out = s_imu_calib_cache[joint].item;
            return 1u;
        }
    }
    return 0u;
}

uint8_t ProtoMotor_MasterImuCalibSet(uint8_t joint, const Nz001ImuCalibPayload *payload)
{
    Nz001ImuCalibPayload req;

    if (payload == NULL || joint >= NZ001_JOINT_COUNT) {
        return 0u;
    }
    req = *payload;
    req.joint = joint;
    return master_send_wait(NZ001_NODE_MOTOR,
                            NZ001_MSG_IMU_CALIB_SET,
                            NZ001_FLG_ACK_REQ,
                            s_session,
                            &req,
                            (uint16_t)sizeof(req));
}

uint8_t ProtoMotor_MasterImuCalibSave(uint8_t save_mask)
{
    Nz001ImuCalibSavePayload payload;

    if (save_mask == 0u) {
        return 0u;
    }
    memset(&payload, 0, sizeof(payload));
    payload.save_mask = save_mask;
    return master_send_wait(NZ001_NODE_MOTOR,
                            NZ001_MSG_IMU_CALIB_SAVE,
                            NZ001_FLG_ACK_REQ,
                            s_session,
                            &payload,
                            (uint16_t)sizeof(payload));
}

uint8_t ProtoMotor_MasterHomeStart(const Nz001MotorHomeStartPayload *payload)
{
    if (payload == NULL || payload->joint >= NZ001_JOINT_COUNT) {
        return 0u;
    }
    ProtoMotor_MasterClearHomeStatusCache();
    return master_send_wait(NZ001_NODE_MOTOR,
                            NZ001_MSG_MOTOR_HOME_START,
                            NZ001_FLG_ACK_REQ,
                            s_session,
                            payload,
                            (uint16_t)sizeof(*payload));
}

uint8_t ProtoMotor_MasterHomeSample(const Nz001MotorHomeSamplePayload *payload)
{
    if (payload == NULL || payload->joint >= NZ001_JOINT_COUNT) {
        return 0u;
    }
    return master_send_wait(NZ001_NODE_MOTOR,
                            NZ001_MSG_MOTOR_HOME_SAMPLE,
                            NZ001_FLG_ACK_REQ,
                            s_session,
                            payload,
                            (uint16_t)sizeof(*payload));
}

uint8_t ProtoMotor_MasterHomeStop(uint8_t joint)
{
    Nz001JointOnlyPayload payload;

    if (joint >= NZ001_JOINT_COUNT) {
        return 0u;
    }
    memset(&payload, 0, sizeof(payload));
    payload.joint = joint;
    return master_send_wait(NZ001_NODE_MOTOR,
                            NZ001_MSG_MOTOR_HOME_STOP,
                            NZ001_FLG_ACK_REQ,
                            s_session,
                            &payload,
                            (uint16_t)sizeof(payload));
}

uint8_t ProtoMotor_MasterHomeGet(uint8_t joint)
{
    Nz001MotorHomeGetPayload payload;

    if (joint >= NZ001_JOINT_COUNT) {
        return 0u;
    }
    memset(&payload, 0, sizeof(payload));
    payload.joint = joint;
    return McuProto_Send(NZ001_NODE_MOTOR,
                         NZ001_MSG_MOTOR_HOME_GET,
                         NZ001_FLG_ACK_REQ,
                         s_session,
                         &payload,
                         (uint16_t)sizeof(payload));
}

void ProtoMotor_MasterClearHomeStatusCache(void)
{
    memset(&s_home_report, 0, sizeof(s_home_report));
    s_home_recv_ms = 0u;
    s_home_valid = 0u;
}

uint8_t ProtoMotor_MasterGetHomeStatus(Nz001MotorHomeReportPayload *out)
{
    if (out == NULL || s_home_valid == 0u) {
        return 0u;
    }
    *out = s_home_report;
    return 1u;
}

uint8_t ProtoMotor_MasterGetHomeStatusIfFreshSince(uint8_t joint,
                                                   Nz001MotorHomeReportPayload *out,
                                                   uint32_t max_age_ms,
                                                   uint32_t not_before_ms)
{
    uint32_t now_ms;
    uint32_t age_ms;

    if (out == NULL || joint >= NZ001_JOINT_COUNT || s_home_valid == 0u) {
        return 0u;
    }
    if (s_home_report.joint != joint) {
        return 0u;
    }
    if (not_before_ms != 0u && s_home_recv_ms < not_before_ms) {
        return 0u;
    }
    if (max_age_ms == 0u) {
        max_age_ms = (uint32_t)PROTO_MOTOR_STATE_POLL_MS * 3u;
    }
    now_ms = HAL_GetTick();
    age_ms = now_ms - s_home_recv_ms;
    if (age_ms > max_age_ms) {
        return 0u;
    }
    *out = s_home_report;
    return 1u;
}

uint8_t ProtoMotor_MasterGetHomeStatusIfFresh(uint8_t joint,
                                              Nz001MotorHomeReportPayload *out,
                                              uint32_t max_age_ms)
{
    return ProtoMotor_MasterGetHomeStatusIfFreshSince(joint, out, max_age_ms, 0u);
}

uint8_t ProtoMotor_MasterGetHomeReportRecvMs(uint32_t *recv_ms_out)
{
    if (recv_ms_out == NULL || s_home_valid == 0u) {
        return 0u;
    }
    *recv_ms_out = s_home_recv_ms;
    return 1u;
}

const char *ProtoMotor_MasterHomeReasonName(uint8_t reason)
{
    switch (reason) {
    case NZ001_HOME_REASON_NONE: return "none";
    case NZ001_HOME_REASON_BAD_JOINT: return "bad_joint";
    case NZ001_HOME_REASON_BAD_CALIB: return "bad_calib";
    case NZ001_HOME_REASON_BAD_SAMPLE: return "bad_sample";
    case NZ001_HOME_REASON_MOTOR_STALE: return "motor_stale";
    case NZ001_HOME_REASON_COMMAND_REJECTED: return "command_rejected";
    case NZ001_HOME_REASON_MOVE_TIMEOUT: return "move_timeout";
    case NZ001_HOME_REASON_VERIFY_TIMEOUT: return "verify_timeout";
    case NZ001_HOME_REASON_VERIFY_LARGE_ERROR: return "verify_large_error";
    case NZ001_HOME_REASON_CORRECTION_LIMIT: return "correction_limit";
    case NZ001_HOME_REASON_DANGER_ACTIVE: return "danger_active";
    case NZ001_HOME_REASON_USER_STOP: return "user_stop";
    default: return "unknown";
    }
}

#if MOTOR_GO_TRAJ_TRACE

uint8_t ProtoMotor_MasterGoTrajTraceSet(uint8_t joint, uint8_t enable, uint8_t clear)
{
    Nz001MotorGoTrajTraceSetPayload payload;

    if (joint >= NZ001_JOINT_COUNT) {
        return 0u;
    }

    memset(&payload, 0, sizeof(payload));
    payload.joint = joint;
    payload.enable = enable;
    payload.clear = clear;
    return master_send_wait(NZ001_NODE_MOTOR,
                            NZ001_MSG_MOTOR_GO_TRAJ_TRACE_SET,
                            NZ001_FLG_ACK_REQ,
                            s_session,
                            &payload,
                            (uint16_t)sizeof(payload));
}

uint8_t ProtoMotor_MasterGoTrajTraceGet(uint8_t joint, uint8_t max_items)
{
    Nz001MotorGoTrajTraceGetPayload payload;

    if (joint >= NZ001_JOINT_COUNT) {
        return 0u;
    }

    s_trace_valid = 0u;
    memset(&payload, 0, sizeof(payload));
    payload.joint = joint;
    payload.max_items = max_items;
    return McuProto_Send(NZ001_NODE_MOTOR,
                         NZ001_MSG_MOTOR_GO_TRAJ_TRACE_GET,
                         NZ001_FLG_ACK_REQ,
                         s_session,
                         &payload,
                         (uint16_t)sizeof(payload));
}

uint8_t ProtoMotor_MasterFetchGoTrajTrace(uint8_t joint,
                                         uint32_t timeout_ms,
                                         Nz001MotorGoTrajTraceReportPayload *hdr,
                                         Nz001GoTrajTraceItem *items,
                                         uint8_t max_items)
{
    uint32_t t0_ms;
    uint8_t count;
    uint8_t i;

    if (hdr == NULL || items == NULL || joint >= NZ001_JOINT_COUNT) {
        return 0u;
    }
    if (max_items == 0u) {
        max_items = NZ001_GO_TRAJ_TRACE_MAX_ITEMS_PER_REPORT;
    }
    if (max_items > NZ001_GO_TRAJ_TRACE_MAX_ITEMS_PER_REPORT) {
        max_items = NZ001_GO_TRAJ_TRACE_MAX_ITEMS_PER_REPORT;
    }
    if (timeout_ms == 0u) {
        timeout_ms = (uint32_t)PROTO_MOTOR_STATE_FETCH_MS;
    }

    t0_ms = HAL_GetTick();
    if (ProtoMotor_MasterGoTrajTraceGet(joint, max_items) == 0u) {
        return 0u;
    }

    while ((uint32_t)(HAL_GetTick() - t0_ms) < timeout_ms) {
        McuProto_Service();
        if (s_trace_valid != 0u &&
            s_trace_recv_ms >= t0_ms &&
            s_trace_report.hdr.joint == joint) {
            *hdr = s_trace_report.hdr;
            count = hdr->count;
            if (count > max_items) {
                count = max_items;
                hdr->count = count;
            }
            for (i = 0u; i < count; ++i) {
                items[i] = s_trace_report.items[i];
            }
            return 1u;
        }
    }
    return 0u;
}

#endif /* MOTOR_GO_TRAJ_TRACE */
