#ifndef __GO_M8010_6_H
#define __GO_M8010_6_H

#include "stm32f1xx_hal.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 调试打印开关：1=打印 GO-M8010 回包（[RX16] ...），0=不打印 */
#ifndef GO_M8010_DEBUG_RX
#define GO_M8010_DEBUG_RX 0
#endif


// ---- GO-M8010 状态码（对应 FE EE 11 帧中 mode/status 高 3 bit） ----
typedef enum {
    M8010_STATUS_LOCK      = 0u,  // 0: 电机锁定 / 关断
    M8010_STATUS_FOC       = 1u,  // 1: FOC 闭环运行
    M8010_STATUS_ENC_CAL   = 2u,  // 2: 编码器校准
    M8010_STATUS_RESERVED3 = 3u,
    M8010_STATUS_RESERVED4 = 4u,
    M8010_STATUS_RESERVED5 = 5u,
    M8010_STATUS_RESERVED6 = 6u,
    M8010_STATUS_RESERVED7 = 7u
} M8010_StatusCode;

typedef enum {
    M8010_ERR_OK      = 0u,  // 正常
    M8010_ERR_OVERHEAT = 1u, // 过热
    M8010_ERR_OVERCUR  = 2u, // 过流
    M8010_ERR_OVERVOLT = 3u, // 过压
    M8010_ERR_ENCODER  = 4u  // 编码器故障
} M8010_ErrorCode;

typedef struct {
    uint8_t  valid;       /* 1=有有效回包 */
    uint8_t  id;          /* 电机 ID 0..15 */
    uint8_t  status;      /* M8010_StatusCode */
    int8_t   temp_c;      /* 电机温度，单位 degC */
    uint8_t  error;       /* M8010_ErrorCode，0=正常 */
    uint16_t force_raw;   /* 足端气压/ADC 原始值，12bit */
    int16_t  torque_q8;   /* 实际输出转矩 Q8，Nm*256 */
    int16_t  speed_q8;    /* 实际输出速度 Q8，(rad/s)/(2*pi)*256 */
    int32_t  pos_q15;     /* 实际输出位置 Q15，多圈 */
    uint32_t tick_ms;     /* 最近一次有效回包时间 */
} M8010_Status_t;


/* 发送一帧 GO-M8010 控制指令
 *  id     : 电机 ID（0..15）
 *  status : 模式（0=锁定，1=FOC 运行，2=编码器校准 ...）
 *  T      : 目标电磁转矩（Nm）
 *  W      : 电角速度（rad/s）
 *  Pos    : 目标电角度（rad）
 *  Kp/Kd  : 位置 / 速度控制的增益
 */
void MotorCmd_PackAndMaybeSend(uint8_t id, uint8_t status,
                               float T, float W, float Pos, float Kp, float Kd);

/* 一些常用的高层封装 */
void motor_safe_idle(uint8_t id);                       /* 0/0/0 保持空闲 */
void motor_hold_here_soft(uint8_t id);                  /* 当前位置保持（软封装） */
void motor_spin_soft(uint8_t id, float mech_rpm, float kd);
void motor_estop_soft(uint8_t id);                      /* 急停 */

/* 最近一次接收到的多圈位置（弧度制）。
 * 返回值：1 表示 out 有效，0 表示尚未收到该 ID 的反馈。
 */
uint8_t MotorRx_GetLastPosRad(uint8_t id, float *out);

/* 最近一次成功解析该 ID 回包的时间戳（HAL_GetTick, ms）。
 * 返回值：1=有有效时间戳，0=尚无该 ID 有效回包
 */
uint8_t MotorRx_GetLastTickMs(uint8_t id, uint32_t *out_tick_ms);

/* 最近一次完整 GO-M8010 状态回包。 */
uint8_t M8010_GetLastStatus(uint8_t id, M8010_Status_t *out);

/* 最近一次反馈中解析到的“状态位”是否为 FOC 运行模式（status == 1）。
 * 注意：仅在至少收到过一帧该 ID 的应答后才可能返回 1。
 */
uint8_t MotorCmd_IsFOCMode(uint8_t id);

/* sniff 层回调：在 sniff_rs485.c 中识别到 0xFD 0xEE 帧头后调用。
 *  f : 指向帧头 0xFD 的指针
 *  n : 从 f 开始可用的字节数；只有当 n>=16 时才会真正解析
 */
void RS485_OnM8010Frame(const uint8_t *f, uint16_t n);

#ifdef __cplusplus
}
#endif
#endif
