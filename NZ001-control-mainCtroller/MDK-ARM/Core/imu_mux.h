#ifndef __IMU_MUX_H
#define __IMU_MUX_H

#include "main.h"  /* GPIO 端口/引脚定义 */

/* 4051 支持 8 路通道：0~7 */
#define IMU_MUX_CH_NUM   8

/**
 * @brief 初始化两块 74HC4051 模拟开关。
 * @note  使能 EN（低有效），默认选通通道 0。
 */
void ImuMux_Init(void);

/**
 * @brief 选通指定 IMU 通道（S0/S1/S2 原子更新，避免 4051 中间态毛刺）。
 * @param ch  通道号 0~7
 */
void ImuMux_Select(uint8_t ch);

#endif /* __IMU_MUX_H */
