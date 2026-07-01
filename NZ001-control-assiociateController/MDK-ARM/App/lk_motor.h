#ifndef LK_MOTOR_H
#define LK_MOTOR_H

#include <stdint.h>
#include "sniff_rs485.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 调试打印开关：
 *  LK_MOTOR_DEBUG     : 是否打印 [LK] ... 这一行汇总信息（默认 1）
 *  LK_MOTOR_DEBUG_RAW : 是否在回调里打印原始 16 进制帧（默认 0）
 */
#ifndef LK_MOTOR_DEBUG
#define LK_MOTOR_DEBUG      0
#endif

#ifndef LK_MOTOR_DEBUG_RAW
#define LK_MOTOR_DEBUG_RAW  0
#endif

#ifndef LK_STATUS1_POLL_MS
#define LK_STATUS1_POLL_MS  250u
#endif

// ==== 命令字（加 #ifndef 避免和官方 demo 宏重定义冲突） ====
#ifndef LK_CMD_HEAD
#define LK_CMD_HEAD                0x3E
#endif

#ifndef LK_CMD_READ_STATUS1
#define LK_CMD_READ_STATUS1        0x9A
#endif

#ifndef LK_CMD_READ_STATUS2
#define LK_CMD_READ_STATUS2        0x9C
#endif

#ifndef LK_CMD_CLEAR_ERRFLAG
#define LK_CMD_CLEAR_ERRFLAG       0x9B
#endif

#ifndef LK_CMD_CLEAR_TURNS
#define LK_CMD_CLEAR_TURNS         0x93
#endif

#ifndef LK_CMD_STOP
#define LK_CMD_STOP                0x81
#endif

#ifndef LK_CMD_OPEN_CONTROL
#define LK_CMD_OPEN_CONTROL        0xA0
#endif

#ifndef LK_CMD_TORQUE_CONTROL
#define LK_CMD_TORQUE_CONTROL      0xA1   // 仅 MF/MH/MG 有效
#endif

#ifndef LK_CMD_SPEED_CONTROL
#define LK_CMD_SPEED_CONTROL       0xA2
#endif

#ifndef LK_CMD_POS_SINGLE_1
#define LK_CMD_POS_SINGLE_1        0xA5
#endif

#ifndef LK_CMD_POS_SINGLE_2
#define LK_CMD_POS_SINGLE_2        0xA6
#endif

#ifndef LK_CMD_POS_DELTA_1
#define LK_CMD_POS_DELTA_1         0xA7
#endif

#ifndef LK_CMD_POS_DELTA_2
#define LK_CMD_POS_DELTA_2         0xA8
#endif

/* ---- 0x9A errorState 位定义 ---- */
#define LK_ERR_LOW_VOLTAGE         0x01u
#define LK_ERR_HIGH_VOLTAGE        0x02u
#define LK_ERR_DRIVER_OVERTEMP     0x04u
#define LK_ERR_MOTOR_OVERTEMP      0x08u
#define LK_ERR_MOTOR_OVERCURRENT   0x10u
#define LK_ERR_SHORT_CIRCUIT       0x20u
#define LK_ERR_STALL               0x40u
#define LK_ERR_INPUT_LOST          0x80u

#define LK_MOTOR_STATE_ON          0x00u
#define LK_MOTOR_STATE_OFF         0x10u

typedef enum {
    LK_MODEL_UNKNOWN = 0,
    LK_MODEL_MF      = 1,  /* iq: 33/4096 A/LSB */
    LK_MODEL_MHF     = 2,  /* 同 MF */
    LK_MODEL_MS      = 3,  /* Status2 DATA[1-2] 为输出功率 -1000~1000 */
    LK_MODEL_MG      = 4,  /* iq: 66/4096 A/LSB */
} LkMotorModel_t;

// ==== 编码器与角度配置 ====
/* Status2/0xA6 回包 encoder：16bit 单圈计数 (0~65535)。
 * angleControl 仍为 0~35999、0.01°/LSB，与 encoder 域不同。
 * MF/MHF/MG 单圈 65536 counts；MS(id2/id3) 单圈 32768 counts。 */
#ifndef LK_ENCODER_COUNTS_PER_REV_DEFAULT
#define LK_ENCODER_COUNTS_PER_REV_DEFAULT  65536u
#endif
#ifndef LK_ENCODER_COUNTS_PER_REV_MS
#define LK_ENCODER_COUNTS_PER_REV_MS       32768u
#endif
#ifndef LK_ENCODER_COUNTS_PER_REV
#define LK_ENCODER_COUNTS_PER_REV  LK_ENCODER_COUNTS_PER_REV_DEFAULT
#endif

/* 单圈位置 spinDirection（LK 手册）: 0x00=CW, 0x01=CCW；MF id6 实机 CW=增角 */
#define LK_SPIN_DIR_CW               0u
#define LK_SPIN_DIR_CCW              1u

#ifndef LK_DEFAULT_SPIN_DIR
#define LK_DEFAULT_SPIN_DIR  LK_SPIN_DIR_CW
#endif

/** diff_deg 为 wrap 到 (-180,180] 的最短路径角差；返回沿短弧到目标所需的 spinDir */
static inline uint8_t LK_SpinDirForWrappedDiff(float diff_deg)
{
    return (diff_deg >= 0.0f) ? LK_SPIN_DIR_CW : LK_SPIN_DIR_CCW;
}

/** Status2 encoder 单圈计数分辨率（按 bus id / 型号） */
uint32_t LK_EncoderCountsPerRev(uint8_t id);

/** Status2 encoder 原始计数 → 度 (0~360) */
float LK_EncoderToDeg(uint8_t id, uint16_t enc);

typedef struct {
    uint8_t  valid;            /* Status2 路径有效 */
    int8_t   temp;             /* 温度 °C */
    int16_t  power_or_torque;  /* Status2 原始：MF/MHF=iq，MS=power */
    int16_t  speed;            /* 速度 dps */
    uint16_t encoder;          /* 单圈编码器 */
    uint32_t tick_ms;          /* Status2 更新时间 */

    uint8_t  status1_valid;    /* 0x9A 已解析 */
    uint8_t  error_state;      /* 0x9A DATA[6] */
    uint8_t  motor_state;      /* 0x9A DATA[5]：0x00=ON, 0x10=OFF */
    int16_t  bus_voltage_raw;  /* 0.01 V/LSB */
    int16_t  bus_current_raw;  /* 0.01 A/LSB */
    uint32_t status1_tick_ms;
} LK_Status_t;

void LK_SendReadStatus1(uint8_t id);
void LK_SendReadStatus2(uint8_t id);
void LK_SendClearError(uint8_t id);
void LK_SendClearTurns(uint8_t id);
void LK_SendStop(uint8_t id);

void LK_SendOpenControl(uint8_t id, int16_t powerControl);
void LK_SendSpeedControl(uint8_t id, int32_t speed_dps_x100);
void LK_SendTorqueControl(uint8_t id, int16_t iqControl);
void LK_SendSingleTurnPos1(uint8_t id,
                           uint8_t  spinDir,
                           uint16_t angle_deg_x100);
void LK_SendSingleTurnPos2(uint8_t id,
                           uint8_t  spinDir,
                           uint16_t angle_deg_x100,
                           uint32_t maxSpeed_dps_x100);

uint8_t LK_GetLastStatus(uint8_t id, LK_Status_t *out);
LkMotorModel_t LK_ModelForBusId(uint8_t id);
uint8_t LK_Status1NeedsPoll(uint8_t id, uint32_t now_ms);
float LK_BusVoltageV(const LK_Status_t *st);
float LK_BusCurrentA(const LK_Status_t *st);
float LK_IqAmps(uint8_t id, int16_t iq_raw);
float LK_OutputPower(uint8_t id, int16_t power_raw);
float LK_ReportTorqueOrPower(uint8_t id, const LK_Status_t *st);
uint8_t LK_HasFault(const LK_Status_t *st);
uint16_t LK_FaultCode(const LK_Status_t *st);

void LK_DebugPrintStatus(uint8_t id);

void LK_JointMoveSingleTurnDegSigned(uint8_t id,
                                     int32_t angle_deg_x100_signed,
                                     uint32_t maxSpeed_dps_x100);

#ifdef __cplusplus
}
#endif

#endif /* LK_MOTOR_H */
