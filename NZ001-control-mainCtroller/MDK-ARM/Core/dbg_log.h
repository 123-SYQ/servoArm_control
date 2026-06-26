#ifndef DBG_LOG_H
#define DBG_LOG_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 软串口调试打印分类（位掩码，可 OR） */
#define DBG_LOG_IMU         (1u << 0)   /* [IMU] 传感器汇总行（需 IMU_STREAM_LOG） */
#define DBG_LOG_MOTOR_POS   (1u << 1)   /* [POS] 电机角度轮询 */
#define DBG_LOG_MOTOR_WARN  (1u << 2)   /* [WARN][MOTOR] 电机无应答 */
#define DBG_LOG_MOTOR_BUS   (1u << 3)   /* [BUS]/[SEQ]/[RX] 总线诊断 */
#define DBG_LOG_SENSOR_WARN (1u << 4)   /* [WARN][IMU] 传感器链路/新鲜度（需 IMU_STREAM_LOG） */
#define DBG_LOG_KNOB        (1u << 5)   /* [KNOB] 总线旋钮舵机角度流（需 >log knob 1） */

#define DBG_LOG_MOTOR_ALL   (DBG_LOG_MOTOR_POS | DBG_LOG_MOTOR_WARN | DBG_LOG_MOTOR_BUS)

#ifndef DBG_LOG_DEFAULT_MASK
/** 上电默认：关闭所有经 DbgLog 分流的周期性日志，便于软串口观察 CLI 应答（>help / >OK 等）。 */
#define DBG_LOG_DEFAULT_MASK  0u
#endif

void     DbgLog_Init(void);
uint32_t DbgLog_GetMask(void);
void     DbgLog_SetMask(uint32_t m);
int      DbgLog_IsEnabled(uint32_t bit);

#ifdef __cplusplus
}
#endif

#endif /* DBG_LOG_H */
