/**
 * @file imu_mux.c
 * @brief 74HC4051 双路 8 选 1 模拟开关，用于多路 IMU 串口切换
 */
#include "imu_mux.h"

/* 选通信号：S2 S1 S0 → PB14 PB13 PB12 */
#define IMU_MUX_S0_GPIO_Port   GPIOB
#define IMU_MUX_S0_Pin         GPIO_PIN_12

#define IMU_MUX_S1_GPIO_Port   GPIOB
#define IMU_MUX_S1_Pin         GPIO_PIN_13

#define IMU_MUX_S2_GPIO_Port   GPIOB
#define IMU_MUX_S2_Pin         GPIO_PIN_14

/* 两块 4051 的使能引脚（E），低电平使能，参考 74HC4051 数据手册 */
#define IMU_MUX_TxEN_GPIO_Port GPIOA
#define IMU_MUX_TxEN_Pin       GPIO_PIN_11

#define IMU_MUX_RxEN_GPIO_Port GPIOA
#define IMU_MUX_RxEN_Pin       GPIO_PIN_12

/**
 * @brief 初始化两块 74HC4051。
 * @note  - 使能 EN（E=0 有效）
 *        - 默认选通通道 0
 *        - 要求 GPIO 已在 CubeMX 中配置为推挽输出
 */
void ImuMux_Init(void)
{
    /* 默认使能两块 4051（E=0 有效），并选通通道 0 */
    HAL_GPIO_WritePin(IMU_MUX_TxEN_GPIO_Port, IMU_MUX_TxEN_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(IMU_MUX_RxEN_GPIO_Port, IMU_MUX_RxEN_Pin, GPIO_PIN_RESET);

    ImuMux_Select(0);
}

/**
 * @brief 选择当前 IMU 通道。
 * @param ch  通道号 0~7
 * @note  S0/S1/S2 通过 **一次 BSRR 写** 同时更新，避免三次 HAL_GPIO_WritePin
 *        在 4051 上产生非法中间选通，导致 UART 收字节错帧/校验全失败。
 */
void ImuMux_Select(uint8_t ch)
{
    uint32_t bsrr;

    ch &= 0x07u;  /* 只保留低 3 位，支持 0~7 */

    /* BSRR：低 16 位置 1，高 16 位清 1；单条写入，PB12/PB13/PB14 同周期到目标态 */
    bsrr = 0u;
    if ((ch & 0x01u) != 0u) {
        bsrr |= (uint32_t)IMU_MUX_S0_Pin;
    } else {
        bsrr |= (uint32_t)IMU_MUX_S0_Pin << 16u;
    }
    if ((ch & 0x02u) != 0u) {
        bsrr |= (uint32_t)IMU_MUX_S1_Pin;
    } else {
        bsrr |= (uint32_t)IMU_MUX_S1_Pin << 16u;
    }
    if ((ch & 0x04u) != 0u) {
        bsrr |= (uint32_t)IMU_MUX_S2_Pin;
    } else {
        bsrr |= (uint32_t)IMU_MUX_S2_Pin << 16u;
    }

    IMU_MUX_S0_GPIO_Port->BSRR = bsrr;
}
