#ifndef MOTOR_BUS_CTRL_H
#define MOTOR_BUS_CTRL_H

#include <stdint.h>
#include "nz001_proto.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MOTOR_MODE_PROFILE_COUNT  4u

typedef struct {
    float go_torque_nm;           /* GO-M8010 feed-forward torque, Nm */
    float go_w_rad_s;             /* GO-M8010 speed feed-forward, rad/s */
    float go_kp;                  /* GO-M8010 position stiffness */
    float go_kw;                  /* GO-M8010 damping */
    uint32_t lk_max_speed_dps_x100; /* LK position command max speed, dps*100 */
} MotorModeProfile_t;

/* Initialize RS485 bus controller (IRQ + DMA sniff + TX gate). */
void MotorBusCtrl_Init(void);

/* Per-motor target/config APIs (top-level call points). */
uint8_t MotorBusCtrl_SetTargetDegById(uint8_t id, float target_deg);
uint8_t MotorBusCtrl_SetModeById(uint8_t id, uint8_t mode_idx);
uint8_t MotorBusCtrl_SetCommandById(uint8_t id, float target_deg, uint8_t mode_idx);
uint8_t MotorBusCtrl_GetTargetDegById(uint8_t id, float *target_deg);
uint8_t MotorBusCtrl_GetModeById(uint8_t id, uint8_t *mode_idx);

/* 0=标定等场景下卸力，不发位置保持；1=正常闭环保持（默认） */
uint8_t MotorBusCtrl_SetHoldEnabledById(uint8_t id, uint8_t enabled);
uint8_t MotorBusCtrl_GetHoldEnabledById(uint8_t id, uint8_t *enabled);

/* Runtime editable mode profiles. Save explicitly to persist across reset. */
uint8_t MotorBusCtrl_GetModeProfile(uint8_t mode_idx, MotorModeProfile_t *out);
uint8_t MotorBusCtrl_SetModeProfile(uint8_t mode_idx, const MotorModeProfile_t *profile);
uint8_t MotorBusCtrl_SaveModeProfiles(void);
uint8_t MotorBusCtrl_SaveModeProfile(uint8_t mode_idx);
void    MotorBusCtrl_ResetModeProfilesDefault(void);

/* Optional global mode switch for all motors. */
void MotorBusCtrl_SetGlobalMode(uint8_t mode_idx);

/* Periodic process entry, call from main loop. */
void MotorBusCtrl_Process(uint32_t now_ms);

/** 读 RS485 扫描缓存的关节反馈角（joint 0..5）。 */
uint8_t MotorBusCtrl_GetFeedbackDegByJoint(uint8_t joint,
                                           float *pos_deg,
                                           uint8_t *valid,
                                           uint32_t *age_ms);

/** danger 回退方向：与 motor raw 角增/减一致，未知为 0 */
#define MOTOR_MOTION_DIR_UNKNOWN  0
#define MOTOR_MOTION_DIR_POS      1
#define MOTOR_MOTION_DIR_NEG     -1

/** 下发运动命令时记录意图方向（±1）；死区/卸力/stop 时清除 */
void MotorBusCtrl_NotifyMotionCmd(uint8_t joint, int8_t dir);
void MotorBusCtrl_ClearMotionIntent(uint8_t joint);

/** 周期更新观测方向（速度优先，否则位置差） */
void MotorBusCtrl_MotionObsUpdate(uint8_t joint,
                                  float pos_deg,
                                  uint8_t pos_valid,
                                  float speed_dps,
                                  uint8_t speed_fresh);

/** 合成观测+意图；effort danger 回退用。无方向时返回 UNKNOWN */
int8_t MotorBusCtrl_MotionEffectiveDir(uint8_t joint);

/** effort danger 且无有效运动方向 → 卸力而非就地 hold */
uint8_t MotorBusCtrl_MotionShouldUnloadOnEffort(uint8_t joint);

typedef enum {
    MOTOR_EFFORT_TAU_NM = 0,
    MOTOR_EFFORT_IQ_A,
    MOTOR_EFFORT_IBUS_A,
} MotorEffortKind_t;

/** 与 danger / motor state 同源的 effort 读数（带符号；fresh=0 时返回 0） */
float MotorEffort_ReadSigned(uint8_t joint,
                             MotorEffortKind_t *kind_out,
                             uint8_t *fresh_out);

#if MOTOR_GO_TRAJ_TRACE
void MotorBusCtrl_TraceSetJoint(uint8_t joint, uint8_t enable, uint8_t clear);
uint8_t MotorBusCtrl_TraceIsArmed(uint8_t joint);
uint8_t MotorBusCtrl_TracePull(uint8_t joint,
                               uint8_t max_items,
                               Nz001MotorGoTrajTraceReportPayload *hdr,
                               Nz001GoTrajTraceItem *items);
#endif /* MOTOR_GO_TRAJ_TRACE */

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_BUS_CTRL_H */
