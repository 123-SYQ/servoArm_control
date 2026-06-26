#ifndef __IMU_WIT_H
#define __IMU_WIT_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint8_t  type;      /* 帧类型：0x51=加速度, 0x52=角速度, 0x53=欧拉角, 0x59=四元数 */
    int16_t  data[4];   /* 原始 4×int16，data[0..2]=有效数据，data[3]=温度(可选) */
} WitFrame;

/**
 * @brief  简单 WIT 帧 parser。
 * @note   连续调用，按字节喂入；当成功解析出一帧完整数据时返回 1 并填充 out。
 */
typedef struct {
    uint8_t buf[11];
    uint8_t idx;
} WitParser;

void WitParser_Init(WitParser *p);
uint8_t WitParser_Push(WitParser *p, uint8_t byte, WitFrame *out);

/* 对外暴露的 IMU 数据（已换算成物理量） */
typedef struct {
    float acc_g[3];       /* 单位 g */
    float gyro_dps[3];    /* 单位 °/s */
    float angle_deg[3];   /* 单位 ° */
    float quat[4];        /* WIT quaternion q0,q1,q2,q3 */

    uint32_t ts_acc_ms;   /* 最近一次加速度更新时间戳 (ms) */
    uint32_t ts_gyro_ms;  /* 最近一次角速度更新时间戳 (ms) */
    uint32_t ts_angle_ms; /* 最近一次欧拉角更新时间戳 (ms) */
    uint32_t ts_quat_ms;  /* 最近一次四元数更新时间戳 (ms) */
} ImuWitData;

/* 原始值换算系数，可按 WIT 传感器实际量程调整 */
#define RAW_SCALE          32768.0f   /* int16 满量程 */
#define ACC_RANGE_G        16.0f      /* ±16g */
#define GYRO_RANGE_DPS     2000.0f    /* ±2000 °/s */
#define ANGLE_RANGE_DEG    180.0f     /* ±180° */

static inline float acc_raw_to_g(int16_t v) {
    return ((float)v) * (ACC_RANGE_G / RAW_SCALE);
}
static inline float gyro_raw_to_dps(int16_t v) {
    return ((float)v) * (GYRO_RANGE_DPS / RAW_SCALE);
}
static inline float angle_raw_to_deg(int16_t v) {
    return ((float)v) * (ANGLE_RANGE_DEG / RAW_SCALE);
}
static inline float quat_raw_to_unit(int16_t v) {
    return ((float)v) / RAW_SCALE;
}

/**
 * @brief 根据 WIT 帧更新 IMU 数据。
 * @param imu    目标 ImuWitData
 * @param f      解析出的 WitFrame（0x51/0x52/0x53/0x59）
 * @param now_ms HAL_GetTick()
 */
void ImuWit_UpdateFromFrame(ImuWitData *imu, const WitFrame *f, uint32_t now_ms);

/** 调试：各帧类型出现次数统计，下标为 type (0x51/0x52/0x53 等) */
extern uint32_t g_imu_type_cnt[256];

#ifdef __cplusplus
}
#endif

#endif
