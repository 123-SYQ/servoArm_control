#ifndef PROTO_MOTOR_MASTER_H
#define PROTO_MOTOR_MASTER_H

#include <stdint.h>
#include "nz001_proto.h"

#ifdef __cplusplus
extern "C" {
#endif

#ifndef PROTO_MOTOR_STATE_FETCH_MS
#define PROTO_MOTOR_STATE_FETCH_MS  150u
#endif

#ifndef PROTO_MOTOR_STATE_POLL_MS
#define PROTO_MOTOR_STATE_POLL_MS  150u
#endif

#ifndef PROTO_MOTOR_AXIS_CAL_FETCH_MS
#define PROTO_MOTOR_AXIS_CAL_FETCH_MS  1200u
#endif

void ProtoMotor_MasterInit(void);
void ProtoMotor_MasterSetSession(uint8_t session_id);

void ProtoMotor_MasterOnRxFrame(const Nz001Frame *frame);

typedef void (*ProtoMotor_DangerNotifyFn)(const Nz001DangerReportPayload *rep);
void ProtoMotor_MasterSetDangerNotifyHandler(ProtoMotor_DangerNotifyFn fn);

uint8_t ProtoMotor_MasterRequestMotorState(uint8_t joint);
uint8_t ProtoMotor_MasterRequestRobotState(void);

uint8_t ProtoMotor_MasterGetMotorState(uint8_t joint, Nz001MotorStateItem *out);
/** cache 有效且 recv 距今 <= max_age_ms（0=默认约 3*POLL）时返回 1 */
uint8_t ProtoMotor_MasterGetMotorStateIfFresh(uint8_t joint,
                                              Nz001MotorStateItem *out,
                                              uint32_t max_age_ms);
uint8_t ProtoMotor_MasterGetRobotState(Nz001RobotStatePayload *out);

/** 异步轮询：joint>=NZ001_JOINT_COUNT 关闭；与轴线标定无关，供流式读 cache */
void ProtoMotor_MasterPollSetJoint(uint8_t joint);
void ProtoMotor_MasterPollDisable(void);
void ProtoMotor_MasterPollService(uint32_t now_ms);

uint8_t ProtoMotor_MasterFetchMotorState(uint8_t joint,
                                         uint32_t timeout_ms,
                                         Nz001MotorStateItem *out);
uint8_t ProtoMotor_MasterFetchRobotState(uint32_t timeout_ms,
                                         Nz001RobotStatePayload *out);

uint8_t ProtoMotor_MasterSetOne(uint8_t joint,
                                float target_deg,
                                uint8_t mode,
                                uint8_t hold_enable);
uint8_t ProtoMotor_MasterSetAll(uint8_t mask,
                                const uint8_t mode[6],
                                const float target_deg[6]);
uint8_t ProtoMotor_MasterHoldSet(uint8_t joint, uint8_t enabled);
uint8_t ProtoMotor_MasterModeSetGlobal(uint8_t mode);
uint8_t ProtoMotor_MasterModeSetJoint(uint8_t joint, uint8_t mode);
uint8_t ProtoMotor_MasterProfileGet(uint8_t mode_idx);
uint8_t ProtoMotor_MasterGetProfile(uint8_t mode_idx, Nz001MotorProfilePayload *out);
uint8_t ProtoMotor_MasterFetchProfile(uint8_t mode_idx,
                                      uint32_t timeout_ms,
                                      Nz001MotorProfilePayload *out);
uint8_t ProtoMotor_MasterProfileSet(uint8_t mode_idx,
                                    const Nz001MotorProfilePayload *profile);
uint8_t ProtoMotor_MasterProfileSave(void);
uint8_t ProtoMotor_MasterProfileSaveOne(uint8_t mode_idx);
uint8_t ProtoMotor_MasterStop(uint8_t joint);
uint8_t ProtoMotor_MasterEstop(uint8_t reason, uint16_t detail);
uint8_t ProtoMotor_MasterClearFault(void);
uint8_t ProtoMotor_MasterSoftLimitSet(uint8_t joint,
                                      uint8_t enabled,
                                      float min_deg,
                                      float max_deg,
                                      uint8_t ref_flags,
                                      float ref_zero_deg,
                                      const float ref_axis[3]);
uint8_t ProtoMotor_MasterSoftLimitRefUpdate(uint8_t joint,
                                            uint8_t ref_flags,
                                            float ref_zero_deg,
                                            const float ref_axis[3]);
uint8_t ProtoMotor_MasterSoftLimitSample(uint8_t joint,
                                         float min_deg,
                                         float max_deg,
                                         uint8_t ref_flags,
                                         float ref_zero_deg,
                                         const float ref_axis[3]);
uint8_t ProtoMotor_MasterSoftLimitGet(uint8_t joint);
uint8_t ProtoMotor_MasterSoftLimitSave(void);
uint8_t ProtoMotor_MasterGetSoftLimitReport(Nz001SoftLimitReportPayload *out);
uint8_t ProtoMotor_MasterFetchSoftLimitReport(uint8_t joint,
                                              uint32_t timeout_ms,
                                              Nz001SoftLimitReportPayload *out);
uint8_t ProtoMotor_MasterDangerGet(void);
uint8_t ProtoMotor_MasterGetDangerReport(Nz001DangerReportPayload *out);
uint8_t ProtoMotor_MasterFetchDangerReport(uint32_t timeout_ms,
                                          Nz001DangerReportPayload *out);
uint8_t ProtoMotor_MasterDangerSet(uint8_t reason, uint8_t joint, uint16_t detail);
uint8_t ProtoMotor_MasterDangerClear(void);
uint8_t ProtoMotor_MasterGetLastError(Nz001ErrorPayload *out, uint32_t *age_ms);
void ProtoMotor_MasterClearLastError(void);
const char *ProtoMotor_MasterErrorName(uint16_t err_code);
const char *ProtoMotor_MasterDangerSubName(uint8_t sub_reason);
const char *ProtoMotor_MasterMotionDirName(int8_t motion_dir);
const char *ProtoMotor_MasterDangerActionStr(uint8_t action_flags);

uint8_t ProtoMotor_MasterAxisCalBegin(uint8_t joint, uint8_t max_samples);
uint8_t ProtoMotor_MasterAxisCalSample(uint8_t joint,
                                       uint8_t sample_idx,
                                       float motor_deg,
                                       const float rel_cp[4]);
uint8_t ProtoMotor_MasterAxisCalFinish(uint8_t joint,
                                       uint32_t timeout_ms,
                                       Nz001ImuAxisCalResultPayload *out);
uint8_t ProtoMotor_MasterImuCalibGet(uint8_t joint);
uint8_t ProtoMotor_MasterGetImuCalib(uint8_t joint, Nz001ImuCalibPayload *out);
uint8_t ProtoMotor_MasterFetchImuCalib(uint8_t joint,
                                       uint32_t timeout_ms,
                                       Nz001ImuCalibPayload *out);
uint8_t ProtoMotor_MasterImuCalibSet(uint8_t joint, const Nz001ImuCalibPayload *payload);
uint8_t ProtoMotor_MasterImuCalibSave(uint8_t save_mask);
uint8_t ProtoMotor_MasterHomeStart(const Nz001MotorHomeStartPayload *payload);
uint8_t ProtoMotor_MasterHomeSample(const Nz001MotorHomeSamplePayload *payload);
uint8_t ProtoMotor_MasterHomeStop(uint8_t joint);
uint8_t ProtoMotor_MasterHomeGet(uint8_t joint);
void ProtoMotor_MasterClearHomeStatusCache(void);
uint8_t ProtoMotor_MasterGetHomeStatus(Nz001MotorHomeReportPayload *out);
uint8_t ProtoMotor_MasterGetHomeStatusIfFresh(uint8_t joint,
                                              Nz001MotorHomeReportPayload *out,
                                              uint32_t max_age_ms);
/** not_before_ms>0 时要求 report 在主控 recv 时间不早于该 tick（过滤上一轮 home 缓存） */
uint8_t ProtoMotor_MasterGetHomeStatusIfFreshSince(uint8_t joint,
                                                   Nz001MotorHomeReportPayload *out,
                                                   uint32_t max_age_ms,
                                                   uint32_t not_before_ms);
/** 最近一次 HOME_REPORT 的主控 recv tick；无缓存时返回 0 */
uint8_t ProtoMotor_MasterGetHomeReportRecvMs(uint32_t *recv_ms_out);
const char *ProtoMotor_MasterHomeReasonName(uint8_t reason);

#if MOTOR_GO_TRAJ_TRACE
uint8_t ProtoMotor_MasterGoTrajTraceSet(uint8_t joint, uint8_t enable, uint8_t clear);
uint8_t ProtoMotor_MasterGoTrajTraceGet(uint8_t joint, uint8_t max_items);
uint8_t ProtoMotor_MasterFetchGoTrajTrace(uint8_t joint,
                                          uint32_t timeout_ms,
                                          Nz001MotorGoTrajTraceReportPayload *hdr,
                                          Nz001GoTrajTraceItem *items,
                                          uint8_t max_items);
#endif /* MOTOR_GO_TRAJ_TRACE */

#ifdef __cplusplus
}
#endif

#endif /* PROTO_MOTOR_MASTER_H */
