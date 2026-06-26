#ifndef DBG_CLI_H
#define DBG_CLI_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =============================================================================
 * 软串口 log 编译开关（0=不编入固件，默认省 ROM）
 * -----------------------------------------------------------------------------
 * DBG_CLI_DANGER_LOG（见本头文件）
 *   激活：从控主动上报（无需 CLI）；>link motor danger status；
 *         远程电机命令返回 SOFT_LIMIT/DANGER_ACTIVE 时附带详情。
 *   格式：>WARN [DANGER] soft_limit|motor_fault|protect|overtemp|no snapshot|fetch report timeout
 *         soft_limit: joint%u sub=%s rel=%.2f range=[min,max] over=%.2f raw/ref/hold_... action=%s ver=%u
 *         motor_fault: joint%u reason=%u fault=0x%04X raw=%.2f hold_target=%.2f action=%s ver=%u
 *         overtemp: joint%u sub=%s temp=%.1f limit=%.1f action=%s motion=%s raw=%.2f ver=%u
 *         protect: joint%u sub=%s value/prev/limit action=%s motion=%s raw hold_target ver=%u
 * ============================================================================= */
#ifndef DBG_CLI_DANGER_LOG
#define DBG_CLI_DANGER_LOG  0
#endif

/* -----------------------------------------------------------------------------
 * DBG_CLI_KNOB_LOG（见本头文件；详情注释见 dbg_cli.c 文件头）
 *   激活：>log knob 1；>knob / >knob query；>knob rawlog 1
 *   格式：[KNOB] ch0..ch5 deg；[KNOB][RAW] abs_s | zero；>OK knob ...
 * -----------------------------------------------------------------------------
 * DBG_CLI_KNOB_BRIDGE_LOG（须 NZ001_KNOB_BRIDGE_ENABLE=1，见 knob_bridge.h）
 *   激活：>knob bridge log 1
 *   格式：[KBR] log on/off；[KBR][SM] o=... s=... vm=... ev=... em=... ek=...
 * ============================================================================= */
#ifndef DBG_CLI_KNOB_LOG
#define DBG_CLI_KNOB_LOG  0
#endif
#ifndef DBG_CLI_KNOB_BRIDGE_LOG
#define DBG_CLI_KNOB_BRIDGE_LOG  0
#endif

/**
 * @brief 软串口 CLI：从 PC 经 PA12 收行命令，控制打印分流、电机目标与总线旋钮舵机查询。
 * @note  行必须以 '>' 开头；支持前缀 R（信息/日志）/ C（控制），便于与噪声区分。
 *        无回车时：在 dbg_cli.c 中由 DBG_CLI_IDLE_GAP_MS（字符间空闲）触发提交；仍可选发送 CR/LF 立即提交。
 */
void DbgCli_Init(void);
#if !defined(NZ001_HAS_MOTOR) || (NZ001_HAS_MOTOR == 0)
/** 须在 ProtoMotor_MasterInit() 之后调用；DBG_CLI_DANGER_LOG=0 时为空操作 */
void DbgCli_RegisterDangerNotify(void);
/** 主循环调用；DBG_CLI_DANGER_LOG=0 时为空操作 */
void DbgCli_ServiceDangerNotify(void);
#endif
void DbgCli_Service(void);

/** 绑定 knob_servo 实例供 >knob / >log knob 使用；未绑定则相关命令返回错误 */
void DbgCli_SetKnobServo(void *knob_ctx);
/** 主循环调用；DBG_CLI_KNOB_LOG=0 时为空操作 */
void DbgCli_ServiceKnobLog(uint32_t now_ms);
/** 主循环调用：开发者单电机调试日志与传感器一致性监控 */
void DbgCli_ServiceDev(uint32_t now_ms);

/** motor_zero 是否对该 slot 生效（home 后） */
uint8_t DbgCli_MotorZeroValid(uint8_t slot);
/** 对应 slot 的 motor_zero 原始角（deg, 0..360） */
float DbgCli_MotorZeroDeg(uint8_t slot);
/** 该 slot 正由标定/回零等占用，旋钮不得驱动电机 */
uint8_t DbgCli_IsSlotKnobMasterBlocked(uint8_t slot);

/**
 * 其余 log 编译开关见 dbg_cli.c 文件头（DBG_CLI_DEV_* / DBG_CLI_DUMP_RAW_LINE /
 * DBG_CLI_DEV_LIMIT_CLI）与 imu_bus.h（IMU_STREAM_LOG / IMU_AXIS_CAL_ENABLE）。
 * 旋钮 [KNOB]/[KBR] 见 DBG_CLI_KNOB_LOG / DBG_CLI_KNOB_BRIDGE_LOG（本头文件）。
 * 旋钮↔电机桥接 NZ001_KNOB_BRIDGE_ENABLE 见 knob_bridge.h。
 */

#ifdef __cplusplus
}
#endif

#endif /* DBG_CLI_H */
