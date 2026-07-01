// go_m8010_port.h
#ifndef GO_M8010_PORT_H
#define GO_M8010_PORT_H

#include "stm32f1xx_hal.h"
#include "usart.h"     // 提供 huart1

// ====== 绑定 UART 实例 ======
#define M8010_UART            (&huart1)

// ====== 485 方向控制配置 ======
// 1: 使用自动方向芯片（DE/RE 硬件搞定）
// 0: 需要软件手动拉 DE/RE
#define RS485_AUTO_DIR        1   

// RE 脚是否为“低电平有效”（常见 485 芯片是低电平使能接收）
#define RS485_RE_ACTIVE_LOW   1   

// ====== 固定 ID（简单场景下用宏） ======
#define MOTOR_FIXED_ID        0   // 0..14, 15=广播

// ====== DE / RE 对应的 GPIO 口和引脚 ======
#define RS485_DE_GPIO_Port    GPIOB
#define RS485_DE_Pin          GPIO_PIN_15
#define RS485_RE_GPIO_Port    GPIOA
#define RS485_RE_Pin          GPIO_PIN_8

// ====== USART1 TX 引脚 ======
#define UART1_TX_GPIO_Port    GPIOA
#define UART1_TX_Pin          GPIO_PIN_9

#endif // GO_M8010_PORT_H
