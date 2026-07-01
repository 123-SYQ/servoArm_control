#ifndef SNIFF_RS485_H
#define SNIFF_RS485_H

#include "stm32f1xx_hal.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ========= 配置与调试开关 ========= */

/* sniff 接收缓冲区大小（单帧最大长度）；GO + LK 都在 32B 以内，512 已足够 */
#ifndef SNIFF_BUF_SZ
#define SNIFF_BUF_SZ 512u
#endif

/* 是否打印十六进制兜底帧（[SNIFF] ...）*/
#ifndef RS485_SNIFF_DEBUG_HEX
#define RS485_SNIFF_DEBUG_HEX 0
#endif

/* ========= 接口函数 ========= */

/* 仅重置内部状态；目前工程只使用 DMA+IDLE 方案，可以不必显式调用 */
void RS485_Sniff_Start(void);

/* 启动 DMA+IDLE 接收
 *
 * 使用方法（main.c 示意）：
 *   1. CubeMX 中将 USART1 配置为：
 *        - 模式：异步
 *        - 波特率：与总线一致（例如 1Mbps）
 *        - 启用 DMA RX，模式：循环（Circular）
 *   2. 在 MX_USART1_UART_Init() 调用之后执行：
 *        RS485_Sniff_DMAStart();
 *   3. 在 USART1_IRQHandler() 中调用：
 *        RS485_DMA_IdleISR();
 */
void RS485_Sniff_DMAStart(void);

/* 在主循环中调用，用于解析一帧接收到的数据。
 *  - 若当前没有新帧，函数会立即返回；
 *  - 若有，则会调用 GO / LK 的回调进行解析：
 *      RS485_OnM8010Frame(...)  在 GO-M8010-6.c 中实现
 *      RS485_OnLKFrame(...)     在 lk_motor.c   中实现
 */
void RS485_Sniff_Drain(void);

/* USART1 IDLE + DMA 中断服务函数
 *  应在 USART1_IRQHandler() 顶部调用：
 *
 *      void USART1_IRQHandler(void)
 *      {
 *          RS485_DMA_IdleISR();
 *          // 若仍需 HAL 默认处理，可视情况调用 HAL_UART_IRQHandler(&huart1);
 *      }
 */
void RS485_DMA_IdleISR(void);

/* 简单诊断：是否曾经收到过任何字节 */
uint8_t RS485_SeenAny(void);

/* 获取错误统计与总字节数：
 *  - fe：帧错误计数（当前版本仅保留字段，默认始终为 0）
 *  - oe：接收队列溢出计数（新帧入队失败次数）
 *  - bytes_total：从上电以来累计收到的字节数量
 */
void RS485_GetDiag(uint32_t *fe, uint32_t *oe, uint32_t *bytes_total);

/* 获取内部调试统计（轮询相关字段，目前工程基本未使用） */
void RS485_DebugGetStats(uint32_t *poll_cnt,
                         uint32_t *poll_flags,
                         uint32_t *last_sr,
                         uint32_t *last_cr1,
                         uint32_t *last_cr3);

/* ========= 波特率会话管理（Phase A） =========
 *
 * 设计目标：
 *  - 在总线空闲窗口内安全切换 UART 波特率；
 *  - 切换时自动重建 DMA+IDLE 接收链路；
 *  - 避免残留字节/错误标志影响下一轮解析。
 */

/* 切换到指定波特率，并重启 DMA+IDLE 接收。
 * timeout_ms：等待 UART TC 置位（发送完成）的超时时间。
 * 返回值：HAL_OK / HAL_TIMEOUT / HAL_ERROR
 */
HAL_StatusTypeDef RS485_Bus_SwitchBaud(uint32_t baud, uint32_t timeout_ms);

/* 查询当前总线波特率（由 sniff 模块维护）。 */
uint32_t RS485_Bus_GetBaud(void);

/* 会话化接口：开始一个指定波特率的 Tx/Rx 窗口。 */
HAL_StatusTypeDef RS485_Bus_BeginTxRxWindow(uint32_t baud, uint32_t timeout_ms);

/* 结束当前窗口（当前实现仅做轻量收尾，保留扩展点）。 */
void RS485_Bus_EndWindow(void);

#ifdef __cplusplus
}
#endif

#endif /* SNIFF_RS485_H */
