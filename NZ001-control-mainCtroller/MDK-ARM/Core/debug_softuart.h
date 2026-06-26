/* debug_softuart.h
 * 软串口：PA11 TX（DWT）、PA12 RX（EXTI+TIM2 入队）；CH340 调试与 CLI。
 */
#ifndef DEBUG_SOFTUART_H
#define DEBUG_SOFTUART_H

#include "stm32f1xx_hal.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---------- 配置区：如需改引脚/波特率，在这里改 ---------- */

/* 软件串口波特率（CH340 端串口助手设为一致；默认 9600 与 EXTI+TIM2 RX 裕量匹配） */
#ifndef DBG_UART_BAUD
#define DBG_UART_BAUD        9600u
#endif

/* TX = PA11 */
#ifndef DBG_UART_TX_Port
#define DBG_UART_TX_Port 			GPIOA
#define DBG_UART_TX_Pin       GPIO_PIN_11
#endif

/* RX = PA12 */
#ifndef DBG_UART_RX_Port
#define DBG_UART_RX_Port 			GPIOA
#define DBG_UART_RX_Pin       GPIO_PIN_12
#endif

/* ---------- 接口函数 ---------- */

/* 初始化：TX/RX GPIO、DWT、EXTI+TIM2 RX 入队 */
void DBG_UART_Init(void);

/** 从 RX 环形队列取一字节；-1 表示空（由 EXTI+TIM2 后台写入） */
int DBG_UART_RxDequeue(void);

/* 发送 1 个字符（阻塞；位时间由 DBG_UART_BAUD 决定，9600 约 1ms/字符量级） */
void DBG_UART_PutChar(char ch);

/* 发送 C 字符串（遇到 '\n' 自动补 '\r'，方便串口助手显示） */
void DBG_UART_PutString(const char *s);

/* printf 风格输出（内部使用小缓冲 vsnprintf） */
void DBG_UART_Printf(const char *fmt, ...);

/* 阻塞接收 1 个字符
 * timeout_ms = 超时时间（毫秒），超时返回 -1
 * 成功返回 0~255 的字节值
 */
int  DBG_UART_GetCharBlocking(uint32_t timeout_ms);

#ifdef __cplusplus
}
#endif

#endif /* DEBUG_SOFTUART_H */
