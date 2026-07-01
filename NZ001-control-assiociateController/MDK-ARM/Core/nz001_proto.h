#ifndef NZ001_PROTO_H
#define NZ001_PROTO_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* GO 前瞻 trace：唯一编译开关（Keil Define MOTOR_GO_TRAJ_TRACE=1 可覆盖） */
#ifndef MOTOR_GO_TRAJ_TRACE
#define MOTOR_GO_TRAJ_TRACE  1
#endif

/* ---- 帧常量 ---- */
#define NZ001_SOF0                 0xA5u
#define NZ001_SOF1                 0x5Au
#define NZ001_PROTO_VER            0x01u
#define NZ001_HDR_SIZE             11u
#define NZ001_CRC_SIZE             2u
#define NZ001_PAYLOAD_MAX          240u
#define NZ001_FRAME_MAX            (NZ001_HDR_SIZE + NZ001_PAYLOAD_MAX + NZ001_CRC_SIZE)

/* ---- 节点 ID ---- */
#define NZ001_NODE_MAIN            0x01u
#define NZ001_NODE_MOTOR           0x02u
#define NZ001_NODE_DEBUG           0x03u
#define NZ001_NODE_BCAST           0xFFu

/* ---- FLAGS ---- */
#define NZ001_FLG_ACK_REQ          0x01u
#define NZ001_FLG_ACK              0x02u
#define NZ001_FLG_RESP             0x04u
#define NZ001_FLG_ERR              0x08u
#define NZ001_FLG_URGENT           0x10u
#define NZ001_FLG_STREAM           0x20u

/* ---- 链路维护 0x01-0x0F ---- */
#define NZ001_MSG_HELLO            0x01u
#define NZ001_MSG_HEARTBEAT        0x02u
#define NZ001_MSG_ACK              0x03u
#define NZ001_MSG_ERROR            0x04u

/* ---- 会话 0x10-0x1F ---- */
#define NZ001_MSG_SESSION_REQUEST  0x10u
#define NZ001_MSG_SESSION_GRANT    0x11u
#define NZ001_MSG_SESSION_RELEASE  0x12u
#define NZ001_MSG_SESSION_STATUS   0x13u

/* ---- 电机 0x20-0x2F ---- */
#define NZ001_MSG_MOTOR_SET_ONE    0x20u
#define NZ001_MSG_MOTOR_SET_ALL    0x21u
#define NZ001_MSG_MOTOR_HOLD_SET   0x22u
#define NZ001_MSG_MOTOR_MODE_SET   0x23u
#define NZ001_MSG_MOTOR_PROFILE_SET 0x24u
#define NZ001_MSG_MOTOR_PROFILE_SAVE 0x25u
#define NZ001_MSG_MOTOR_STOP       0x26u
#define NZ001_MSG_MOTOR_SOFT_LIMIT_SET 0x27u
#define NZ001_MSG_MOTOR_SOFT_LIMIT_GET 0x28u
#define NZ001_MSG_MOTOR_SOFT_LIMIT_REPORT 0x29u
#define NZ001_MSG_MOTOR_SOFT_LIMIT_SAVE 0x2Au
#define NZ001_MSG_MOTOR_SOFT_LIMIT_REF_UPDATE 0x2Bu
#define NZ001_MSG_MOTOR_DANGER_SET 0x2Cu
#define NZ001_MSG_MOTOR_DANGER_CLEAR 0x2Du
#define NZ001_MSG_MOTOR_DANGER_REPORT 0x2Eu
#define NZ001_MSG_ESTOP            0x2Fu

/* ---- 状态 0x30-0x3F ---- */
#define NZ001_MSG_ROBOT_STATE_GET  0x30u
#define NZ001_MSG_ROBOT_STATE_REPORT 0x31u
#define NZ001_MSG_MOTOR_STATE_GET  0x32u
#define NZ001_MSG_MOTOR_STATE_REPORT 0x33u
#define NZ001_MSG_CLEAR_FAULT      0x34u
#define NZ001_MSG_MOTOR_PROFILE_GET 0x35u
#define NZ001_MSG_MOTOR_PROFILE_REPORT 0x36u
#define NZ001_MSG_MOTOR_GO_TRAJ_TRACE_SET 0x37u
#define NZ001_MSG_MOTOR_GO_TRAJ_TRACE_GET 0x38u
#define NZ001_MSG_MOTOR_GO_TRAJ_TRACE_REPORT 0x39u
#define NZ001_MSG_MOTOR_HOME_START 0x3Au
#define NZ001_MSG_MOTOR_HOME_SAMPLE 0x3Bu
#define NZ001_MSG_MOTOR_HOME_STOP 0x3Cu
#define NZ001_MSG_MOTOR_HOME_GET 0x3Du
#define NZ001_MSG_MOTOR_HOME_REPORT 0x3Eu

/* ---- IMU 0x40-0x4F ---- */
#define NZ001_MSG_IMU_JOINT_GET    0x40u
#define NZ001_MSG_IMU_JOINT_REPORT 0x41u
#define NZ001_MSG_IMU_RAW_PAIR_GET 0x42u
#define NZ001_MSG_IMU_RAW_PAIR_REPORT 0x43u

/* ---- 标定 0x50-0x5F ---- */
#define NZ001_MSG_DEV_ENTER        0x50u
#define NZ001_MSG_DEV_EXIT         0x51u
#define NZ001_MSG_JOINT_SELECT     0x52u
#define NZ001_MSG_IMU_ZERO_CAPTURE 0x53u
#define NZ001_MSG_IMU_ZERO_SHOW    0x54u
#define NZ001_MSG_IMU_ZERO_SAVE    0x55u
#define NZ001_MSG_IMU_ZERO_DEFAULTS 0x56u
#define NZ001_MSG_IMU_AXIS_SET     0x57u
#define NZ001_MSG_IMU_AXIS_CAL_BEGIN 0x58u
#define NZ001_MSG_IMU_AXIS_CAL_SAMPLE 0x59u
#define NZ001_MSG_IMU_AXIS_CAL_FINISH 0x5Au
#define NZ001_MSG_IMU_SIGN_SET     0x5Bu
#define NZ001_MSG_IMU_SCALE_SET    0x5Cu
#define NZ001_MSG_IMU_CALIB_GET    0x5Du
#define NZ001_MSG_IMU_CALIB_SET    0x5Eu
#define NZ001_MSG_IMU_CALIB_SAVE   0x5Fu

/* ---- 错误码 ---- */
#define NZ001_ERR_BAD_CRC          0x0001u
#define NZ001_ERR_BAD_LEN          0x0002u
#define NZ001_ERR_BAD_SESSION      0x0003u
#define NZ001_ERR_SESSION_BUSY     0x0004u
#define NZ001_ERR_ESTOP_ACTIVE     0x0005u
#define NZ001_ERR_JOINT_RANGE      0x0006u
#define NZ001_ERR_MOTOR_OFFLINE    0x0007u
#define NZ001_ERR_IMU_STALE        0x0008u
#define NZ001_ERR_DEV_NOT_ACTIVE   0x0009u
#define NZ001_ERR_UNSUPPORTED      0x000Au
#define NZ001_ERR_SOFT_LIMIT       0x000Bu
#define NZ001_ERR_DANGER_ACTIVE    0x000Cu

/* ---- danger 子原因 ---- */
#define NZ001_DANGER_SUB_NONE                 0x00u
#define NZ001_DANGER_SUB_LIMIT_REF_STALE      0x01u
#define NZ001_DANGER_SUB_LIMIT_REF_INVALID    0x02u
#define NZ001_DANGER_SUB_LIMIT_RUNTIME_MIN    0x03u
#define NZ001_DANGER_SUB_LIMIT_RUNTIME_MAX    0x04u
#define NZ001_DANGER_SUB_LIMIT_CMD_MIN        0x05u
#define NZ001_DANGER_SUB_LIMIT_CMD_MAX        0x06u
#define NZ001_DANGER_SUB_GO_TORQUE_ABS        0x20u
#define NZ001_DANGER_SUB_GO_TORQUE_SPIKE      0x21u
#define NZ001_DANGER_SUB_LK_IQ_ABS            0x22u
#define NZ001_DANGER_SUB_LK_IQ_SPIKE          0x23u
#define NZ001_DANGER_SUB_LK_BUS_CURRENT_ABS   0x24u
#define NZ001_DANGER_SUB_LK_BUS_CURRENT_SPIKE 0x25u
#define NZ001_DANGER_SUB_MOTOR_OVERTEMP       0x26u
#define NZ001_DANGER_SUB_DRIVER_OVERTEMP      0x27u
#define NZ001_DANGER_SUB_MOTOR_FAULT          0x40u
#define NZ001_DANGER_SUB_MANUAL_SET           0x41u

#define NZ001_DANGER_REPORT_VER               1u

#define NZ001_DANGER_ACT_NONE                 0x00u
#define NZ001_DANGER_ACT_HOLD                 0x01u
#define NZ001_DANGER_ACT_RETREAT              0x02u
#define NZ001_DANGER_ACT_UNLOAD               0x04u

/* ---- home 状态 ---- */
#define NZ001_HOME_STATE_IDLE                 0u
#define NZ001_HOME_STATE_MOVING               1u
#define NZ001_HOME_STATE_SETTLING             2u
#define NZ001_HOME_STATE_VERIFY_WAIT_SAMPLE   3u
#define NZ001_HOME_STATE_VERIFY               4u
#define NZ001_HOME_STATE_SUCCESS              5u
#define NZ001_HOME_STATE_ABORT                6u

/* ---- home 结束原因 ---- */
#define NZ001_HOME_REASON_NONE                0u
#define NZ001_HOME_REASON_BAD_JOINT           1u
#define NZ001_HOME_REASON_BAD_CALIB           2u
#define NZ001_HOME_REASON_BAD_SAMPLE          3u
#define NZ001_HOME_REASON_MOTOR_STALE         4u
#define NZ001_HOME_REASON_COMMAND_REJECTED    5u
#define NZ001_HOME_REASON_MOVE_TIMEOUT        6u
#define NZ001_HOME_REASON_VERIFY_TIMEOUT      7u
#define NZ001_HOME_REASON_VERIFY_LARGE_ERROR  8u
#define NZ001_HOME_REASON_CORRECTION_LIMIT    9u
#define NZ001_HOME_REASON_DANGER_ACTIVE       10u
#define NZ001_HOME_REASON_USER_STOP           11u

/* ---- home 报文 flags ---- */
#define NZ001_HOME_FLAG_SAMPLE_FRESH          0x01u
#define NZ001_HOME_FLAG_SAMPLE_SKEW_OK        0x02u
#define NZ001_HOME_FLAG_TARGET_VALID          0x04u

/* ---- 整机状态位 ---- */
#define NZ001_ROBOT_ST_OK           0x00000001u
#define NZ001_ROBOT_ST_ESTOP        0x00000002u
#define NZ001_ROBOT_ST_MOTOR_FAULT  0x00000004u
#define NZ001_ROBOT_ST_SOFT_LIMIT   0x00000008u
#define NZ001_ROBOT_ST_COMMS_TIMEOUT 0x00000010u
#define NZ001_ROBOT_ST_SESSION_LOCKED 0x00000020u
#define NZ001_ROBOT_ST_DEBUG_ACTIVE 0x00000040u
#define NZ001_ROBOT_ST_DEGRADED     0x00000080u
#define NZ001_ROBOT_ST_DANGER       0x00000100u

/* ---- 急停原因 ---- */
#define NZ001_ESTOP_MAIN_SWITCH     0x01u
#define NZ001_ESTOP_DEBUG           0x02u
#define NZ001_ESTOP_SLAVE_PROTECT   0x03u
#define NZ001_ESTOP_SOFT_LIMIT      0x04u
#define NZ001_ESTOP_COMMS_TIMEOUT   0x05u
#define NZ001_ESTOP_MOTOR_FEEDBACK  0x06u

/* ---- HELLO caps ---- */
#define NZ001_CAP_MOTOR             0x00000001u
#define NZ001_CAP_IMU               0x00000002u
#define NZ001_CAP_CALIB             0x00000004u
#define NZ001_CAP_ESTOP             0x00000008u

#define NZ001_JOINT_COUNT           6u
#define NZ001_MOTOR_PROFILE_COUNT   4u
#define NZ001_SESSION_MAIN_DEFAULT  1u

#define NZ001_MOTOR_FLAG_HOLD_EN    0x01u
#define NZ001_MOTOR_MODE_SCOPE_GLOBAL 0u
#define NZ001_MOTOR_MODE_SCOPE_JOINT  1u

#define NZ001_MOTOR_ST_VALID        0x01u
#define NZ001_MOTOR_ST_FAULT        0x02u
#define NZ001_MOTOR_ST_SOFT_LIMIT   0x04u
#define NZ001_MOTOR_ST_STALE        0x08u
#define NZ001_MOTOR_ST_DANGER       0x10u
#define NZ001_MOTOR_ST_EFFORT_VALID 0x20u
#define NZ001_MOTOR_CMD_ST_VALID    0x01u

#define NZ001_LIMIT_REF_AXIS_VALID  0x01u
#define NZ001_LIMIT_REF_ZERO_VALID  0x02u

#define NZ001_SOFT_LIMIT_ENABLED_DISABLE     0x00u
#define NZ001_SOFT_LIMIT_ENABLED_ENABLE      0x01u
#define NZ001_SOFT_LIMIT_ENABLED_RESUME      0x02u
#define NZ001_SOFT_LIMIT_ENABLED_SAMPLE      0x03u
#define NZ001_SOFT_LIMIT_ENABLED_REF_UPDATE  0xFFu

#define NZ001_LIMIT_STATUS_HAS_LIMIT 0x01u
#define NZ001_LIMIT_STATUS_REF_STALE 0x02u
#define NZ001_LIMIT_STATUS_REF_HINT  0x04u

#ifndef NZ001_MOTOR_FEEDBACK_STALE_MS
#define NZ001_MOTOR_FEEDBACK_STALE_MS  500u
#endif

#define NZ001_MOTOR_STATE_JOINT_ALL  0xFFu

#define NZ001_DANGER_DETAIL_MAKE(joint, sub_reason) \
    (uint16_t)((((uint16_t)(sub_reason)) << 8) | ((uint16_t)(joint)))
#define NZ001_DANGER_DETAIL_JOINT(detail)      ((uint8_t)((detail) & 0xFFu))
#define NZ001_DANGER_DETAIL_SUB(detail)        ((uint8_t)(((detail) >> 8) & 0xFFu))

/* ---- 解析后的帧视图 ---- */
typedef struct {
    uint8_t  ver;
    uint8_t  src;
    uint8_t  dst;
    uint8_t  type;
    uint8_t  flags;
    uint8_t  seq;
    uint8_t  session;
    uint16_t len;
    uint8_t  payload[NZ001_PAYLOAD_MAX];
} Nz001Frame;

#pragma pack(push, 1)

typedef struct {
    uint8_t  orig_type;
    uint8_t  orig_seq;
} Nz001AckPayload;

typedef struct {
    uint8_t  orig_type;
    uint8_t  orig_seq;
    uint16_t err_code;
    uint16_t detail;
} Nz001ErrorPayload;

typedef struct {
    uint8_t  node_id;
    uint8_t  fw_major;
    uint8_t  fw_minor;
    uint32_t caps;
} Nz001HelloPayload;

typedef struct {
    uint8_t  joint;
    uint8_t  motor_id;
    uint8_t  mode;
    uint8_t  flags;
    float    target_deg;
} Nz001MotorSetOnePayload;

typedef struct {
    uint8_t  mask;
    uint8_t  mode[6];
    float    target_deg[6];
} Nz001MotorSetAllPayload;

typedef struct {
    uint8_t  joint;
    uint8_t  enabled;
} Nz001MotorHoldPayload;

typedef struct {
    uint8_t  joint;
    uint8_t  enabled;
    uint8_t  ref_flags;
    uint8_t  reserved;
    float    min_deg;
    float    max_deg;
    float    ref_zero_deg;
    float    ref_axis[3];
} Nz001SoftLimitSetPayload;

typedef struct {
    uint8_t  joint;
    uint8_t  reserved[3];
} Nz001SoftLimitGetPayload;

typedef struct {
    uint8_t  joint;
    uint8_t  enabled;
    uint8_t  status_flags;
    uint8_t  reserved;
    float    min_deg;
    float    max_deg;
    float    ref_zero_deg;
    float    ref_axis[3];
    float    zero_delta_deg;
    float    axis_delta_deg;
} Nz001SoftLimitReportPayload;

typedef struct {
    uint8_t  reason;
    uint8_t  joint;
    uint16_t detail;
} Nz001DangerSetPayload;

typedef struct {
    uint8_t  valid;
    uint8_t  reason;
    uint8_t  joint;
    uint8_t  sub_reason;
    uint16_t detail;
    uint16_t fault_code;
    float    raw_deg;
    float    rel_deg;
    float    limit_min_deg;
    float    limit_max_deg;
    float    ref_zero_deg;
    float    hold_raw_deg;
    float    hold_target_raw_deg;
    float    effort_value;
    float    effort_prev;
    float    effort_limit;
    uint32_t tick_ms;
    /* report v1：P0~P3 扩展（effort 回退/卸力、温度保护） */
    uint8_t  report_ver;
    int8_t   motion_dir;       /* MOTOR_MOTION_DIR_*，回退参考方向 */
    uint8_t  action_flags;     /* NZ001_DANGER_ACT_* */
    uint8_t  reserved0;
    float    temp_c;
    float    temp_limit_c;
} Nz001DangerReportPayload;

typedef struct {
    uint8_t  source;
    uint8_t  reason;
    uint16_t detail;
} Nz001EstopPayload;

typedef struct {
    uint32_t status;
    uint8_t  session_id;
    uint8_t  session_owner;
    uint8_t  estop_reason;
    uint8_t  fault_joint_mask;
    uint8_t  limit_joint_mask;
    uint32_t tick_ms;
} Nz001RobotStatePayload;

typedef struct {
    uint8_t  joint;
    uint8_t  motor_id;
    uint8_t  proto;
    uint8_t  flags;
    uint8_t  mode_idx;
    uint8_t  hold_enabled;
    uint8_t  cmd_flags;
    uint8_t  reserved0;
    float    pos_deg;
    float    target_deg;
    float    speed_dps;
    float    torque_nm;        /* GO: tau(Nm)；LK MF/MHF/MG: iq(A)；LK MS: ibus(A) */
    int16_t  temp_c;
    uint16_t fault_code;
    uint32_t age_ms;
} Nz001MotorStateItem;

typedef struct {
    uint8_t  joint;
    uint8_t  mode;
    uint8_t  flags;
    uint8_t  reserved0;
    float    tol_deg;
    float    joint_deg;
    uint16_t parent_age_ms;
    uint16_t child_age_ms;
    uint16_t skew_ms;
    uint16_t reserved1;
    uint32_t sample_ts_ms;
} Nz001MotorHomeStartPayload;

typedef struct {
    uint8_t  joint;
    uint8_t  flags;
    uint8_t  reserved0;
    uint8_t  reserved1;
    float    joint_deg;
    uint16_t parent_age_ms;
    uint16_t child_age_ms;
    uint16_t skew_ms;
    uint16_t reserved2;
    uint32_t sample_ts_ms;
} Nz001MotorHomeSamplePayload;

typedef struct {
    uint8_t  joint;
    uint8_t  reserved[3];
} Nz001MotorHomeGetPayload;

typedef struct {
    uint8_t  joint;
    uint8_t  state;
    uint8_t  reason;
    uint8_t  correction_count;
    uint8_t  flags;
    uint8_t  home_mode;
    uint16_t reserved0;
    float    tol_deg;
    float    target_raw_deg;
    float    current_raw_deg;
    float    last_joint_deg;
    uint32_t start_ms;
    uint32_t update_ms;
} Nz001MotorHomeReportPayload;

typedef struct {
    uint8_t  joint;
    uint8_t  flags;
    uint16_t age_ms;
    float    joint_deg;
    float    rel_quat[4];
    float    gyro_dps[3];
    float    acc_g[3];
} Nz001ImuJointReportPayload;

typedef struct {
    uint8_t joint;
} Nz001JointOnlyPayload;

typedef struct {
    uint8_t scope;
    uint8_t joint;
    uint8_t mode;
    uint8_t reserved;
} Nz001MotorModeSetPayload;

typedef struct {
    float go_torque_nm;
    float go_w_rad_s;
    float go_kp;
    float go_kw;
    uint32_t lk_max_speed_dps_x100;
} Nz001MotorProfilePayload;

typedef struct {
    uint8_t mode_idx;
    uint8_t reserved[3];
    Nz001MotorProfilePayload profile;
} Nz001MotorProfileSetPayload;

typedef struct {
    uint8_t mode_idx;
    uint8_t reserved[3];
} Nz001MotorProfileGetPayload;

typedef struct {
    uint8_t mode_idx;
    uint8_t reserved[3];
    Nz001MotorProfilePayload profile;
} Nz001MotorProfileReportPayload;

typedef struct {
    uint8_t mode_idx;
    uint8_t reserved[3];
} Nz001MotorProfileSavePayload;

typedef struct {
    uint8_t joint;
    uint8_t max_samples;
    uint8_t flags;
    uint8_t reserved;
} Nz001ImuAxisCalBeginPayload;

typedef struct {
    uint8_t joint;
    uint8_t sample_idx;
    uint8_t flags;
    uint8_t reserved;
    float   motor_deg;
    float   rel_cp[4];
} Nz001ImuAxisCalSamplePayload;

typedef struct {
    uint8_t joint;
    uint8_t flags;
    uint8_t reserved[2];
} Nz001ImuAxisCalFinishPayload;

typedef struct {
    uint8_t joint;
    uint8_t status;
    uint8_t quality_grade;
    uint8_t pair_count;
    float   axis[3];
    float   spread_max_deg;
} Nz001ImuAxisCalResultPayload;

typedef struct {
    uint8_t joint;
    uint8_t reserved[3];
} Nz001ImuCalibGetPayload;

typedef struct {
    uint8_t joint;
    uint8_t parent_ch;
    uint8_t child_ch;
    uint8_t zero_valid;
    uint8_t axis_valid;
    int8_t  sign;
    uint8_t parent_axis_id;
    uint8_t child_axis_id;
    uint8_t reserved0;
    float   scale;
    float   raw_per_motor_gain;
    float   axis[3];
    float   zero_offset_deg;
    float   q_rel_zero[4];
} Nz001ImuCalibPayload;

typedef struct {
    uint8_t save_mask;
    uint8_t reserved[3];
} Nz001ImuCalibSavePayload;

/* GO 前瞻解算 trace 载荷（需 MOTOR_GO_TRAJ_TRACE） */
#define NZ001_GO_TRAJ_TRACE_ENABLE_NOCHANGE  2u
#define NZ001_GO_TRAJ_FLAG_FB_FRESH  0x01u
#define NZ001_GO_TRAJ_FLAG_CAPTURE   0x02u
#define NZ001_GO_TRAJ_FLAG_FROZEN    0x04u
#define NZ001_GO_TRAJ_FLAG_INIT      0x08u
#define NZ001_GO_TRAJ_FLAG_ARRIVED   0x10u
#define NZ001_GO_TRAJ_FLAG_HOLD      0x20u

#define NZ001_GO_TRAJ_TRACE_MAX_ITEMS_PER_REPORT  5u

typedef struct {
    uint32_t tick_ms;
    uint16_t dt_ms;
    uint8_t  joint;
    uint8_t  motor_id;
    uint8_t  mode;
    uint8_t  flags;
    float    target_deg;
    float    fb_deg;
    float    cmd_deg;
    float    remain_deg;
    float    lead_deg;
    float    vel_dps;
    float    pd_err_deg;
} Nz001GoTrajTraceItem;

typedef struct {
    uint8_t joint;
    uint8_t enable;
    uint8_t clear;
    uint8_t reserved;
} Nz001MotorGoTrajTraceSetPayload;

typedef struct {
    uint8_t joint;
    uint8_t max_items;
    uint8_t reserved[2];
} Nz001MotorGoTrajTraceGetPayload;

typedef struct {
    uint8_t joint;
    uint8_t count;
    uint8_t pending;
    uint8_t dropped;
} Nz001MotorGoTrajTraceReportPayload;

#pragma pack(pop)

uint8_t Nz001_JointToMotorId(uint8_t joint);
uint8_t Nz001_MotorIdToJoint(uint8_t motor_id, uint8_t *joint_out);
uint8_t Nz001_ResolveMotorId(uint8_t joint, uint8_t motor_id, uint8_t *out_id);

uint16_t Nz001_Crc16Ccitt(const uint8_t *data, uint16_t len);

uint16_t Nz001_FrameBuild(uint8_t *out,
                          uint16_t out_max,
                          uint8_t src,
                          uint8_t dst,
                          uint8_t type,
                          uint8_t flags,
                          uint8_t seq,
                          uint8_t session,
                          const uint8_t *payload,
                          uint16_t payload_len);

uint8_t Nz001_FrameValidate(const uint8_t *frame,
                            uint16_t frame_len,
                            Nz001Frame *out);

uint8_t Nz001_DstAccepts(uint8_t dst, uint8_t local_node);

#ifdef __cplusplus
}
#endif

#endif /* NZ001_PROTO_H */
