#include "knob_servo.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =============================================================================
 * NZ001_KNOB_BRIDGE_ENABLE（0=不编入固件，默认 1=开启）
 *   1：dev sensor home 后旋钮↔电机桥接；主循环 KnobBridge_Service 轮询 STS 并下发电机目标。
 *   0：关闭桥接（省 ROM/栈）；纯传感器标定或旋钮断电调试时避免 STS 阻塞拖慢 IMU/CLI。
 *   DBG_CLI_KNOB_BRIDGE_LOG（dbg_cli.h）仅控制 >knob bridge log 状态机打印，须本开关=1。
 * ============================================================================= */
#ifndef NZ001_KNOB_BRIDGE_ENABLE
#define NZ001_KNOB_BRIDGE_ENABLE  0
#endif

void KnobBridge_Init(knob_servo_t *ks);
/** 关节 home 成功、motor_zero 生效后调用 */
void KnobBridge_OnSlotHomed(uint8_t slot);
/** motor_zero 失效时调用 */
void KnobBridge_DisarmSlot(uint8_t slot);
/** 外部下发电机目标（raw 角度，0..360）后调用，用于切换 OWNER_MOTOR */
void KnobBridge_OnMotorTarget(uint8_t slot, float target_raw_deg);
/** 运行时状态机调试打印开关（软串口，默认 0=关） */
void KnobBridge_SetDebugLog(uint8_t enable);
uint8_t KnobBridge_GetDebugLog(void);
/** 通道 slot/ch 当前 owner 字母：- I M K B */
char KnobBridge_GetOwnerChar(uint8_t slot);
/** 仅 IDLE/KNOB 时允许 CLI 写旋钮位置 */
uint8_t KnobBridge_IsKnobCliWriteAllowed(uint8_t slot);
/** CLI 单通道写旋钮后，bridge 在该时间内不强制切回 MANUAL */
void KnobBridge_NotifyCliKnobWrite(uint32_t hold_ms);
/** 主循环周期调用 */
void KnobBridge_Service(uint32_t now_ms);

#ifdef __cplusplus
}
#endif
