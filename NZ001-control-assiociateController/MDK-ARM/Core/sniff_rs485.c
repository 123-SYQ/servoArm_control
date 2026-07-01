#include "sniff_rs485.h"
#include "go_m8010_port.h"    // 提供 M8010_UART
#include <string.h>
#include <stdio.h>

/* ====== 辅助宏 ====== */

#ifndef MIN
#define MIN(a,b)  (( (a) < (b) ) ? (a) : (b))
#endif

/* DMA 接收缓冲区长度应与 usart.c / CubeMX 中配置一致 */
#ifndef RS485_DMA_RX_BUF_SZ
#define RS485_DMA_RX_BUF_SZ   1024u
#endif

/* IDLE 切片后的帧队列深度 */
#ifndef RS485_FRAME_Q_CAP
#define RS485_FRAME_Q_CAP  8u
#endif

/* ====== 内部状态 ====== */

/* DMA 循环缓冲区 */
static uint8_t  s_dma_buf[RS485_DMA_RX_BUF_SZ];
static volatile uint16_t s_dma_last = 0;

/* IDLE 切片帧队列 */
typedef struct {
    uint16_t len;
    uint8_t  data[SNIFF_BUF_SZ];
} RS485_Frame_t;

static RS485_Frame_t s_frame_q[RS485_FRAME_Q_CAP];
static volatile uint8_t s_q_head = 0u;
static volatile uint8_t s_q_tail = 0u;
static volatile uint8_t s_q_cnt  = 0u;

/* 诊断统计 */
static volatile uint8_t  s_any_rx      = 0;   /* 是否收到过任何字节 */
static volatile uint32_t s_bytes_total = 0;   /* 累计收到的字节数   */
static volatile uint32_t s_cnt_fe      = 0;   /* 帧错误计数（当前未真正统计） */
static volatile uint32_t s_cnt_oe      = 0;   /* 溢出计数（当前未真正统计） */

/* 轮询相关统计（当前工程不再依赖，可用于扩展调试） */
static volatile uint32_t s_poll_cnt   = 0;
static volatile uint32_t s_poll_flags = 0;
static volatile uint32_t s_last_sr    = 0;
static volatile uint32_t s_last_cr1   = 0;
static volatile uint32_t s_last_cr3   = 0;

/* 当前总线波特率（由 sniff 模块维护） */
static volatile uint32_t s_bus_baud = 0u;

/* ====== 来自各电机模块的回调声明 ======
 *  实现位置：
 *    - GO-M8010-6.c:  void RS485_OnM8010Frame(const uint8_t *f, uint16_t n);
 *    - lk_motor.c:    void RS485_OnLKFrame(const uint8_t *f, uint16_t n);
 */
void RS485_OnM8010Frame(const uint8_t *f, uint16_t n);
void RS485_OnLKFrame   (const uint8_t *f, uint16_t n);

/* ====== 基本控制 ====== */

void RS485_Sniff_Start(void)
{
    /* 目前仅清零统计，真正的接收由 RS485_Sniff_DMAStart 完成 */
    s_dma_last     = 0;
    s_q_head       = 0u;
    s_q_tail       = 0u;
    s_q_cnt        = 0u;
    s_any_rx       = 0;
    s_bytes_total  = 0;
    s_cnt_fe       = 0;
    s_cnt_oe       = 0;
    s_poll_cnt     = 0;
    s_poll_flags   = 0;
    s_last_sr      = 0;
    s_last_cr1     = 0;
    s_last_cr3     = 0;
}

void RS485_Sniff_DMAStart(void)
{
    RS485_Sniff_Start();  /* 重置状态 */

    /* 启动 DMA 循环接收 */
    HAL_UART_Receive_DMA(M8010_UART, s_dma_buf, RS485_DMA_RX_BUF_SZ);
    s_bus_baud = M8010_UART->Init.BaudRate;

    printf("[RX] dma+idle, buf=%u\r\n", (unsigned)RS485_DMA_RX_BUF_SZ);
}

/* ====== DMA + IDLE 中断处理 ====== */

void RS485_DMA_IdleISR(void)
{
    /* 仅在 IDLE 产生时处理 */
    if (!__HAL_UART_GET_FLAG(M8010_UART, UART_FLAG_IDLE)) {
        return;
    }

    /* 必须尽早清除 IDLE 标志，防止重复进入 */
    __HAL_UART_CLEAR_IDLEFLAG(M8010_UART);

    /* 当前 DMA 写指针位置（已写入的数据长度） */
    uint16_t cur = (uint16_t)(RS485_DMA_RX_BUF_SZ -
                              __HAL_DMA_GET_COUNTER(M8010_UART->hdmarx));
    uint16_t added;
    if (cur >= s_dma_last) {
        added = (uint16_t)(cur - s_dma_last);
    } else {
        added = (uint16_t)(RS485_DMA_RX_BUF_SZ - s_dma_last + cur);
    }

    if (added > 0u) {
        s_any_rx = 1u;
        s_bytes_total += added;

        if (s_q_cnt < RS485_FRAME_Q_CAP) {
            uint16_t n = added;
            RS485_Frame_t *slot = &s_frame_q[s_q_head];
            if (n > SNIFF_BUF_SZ) {
                n = SNIFF_BUF_SZ;
            }

            uint16_t first = MIN(n, (uint16_t)(RS485_DMA_RX_BUF_SZ - s_dma_last));
            memcpy(slot->data, &s_dma_buf[s_dma_last], first);
            if (n > first) {
                memcpy(&slot->data[first], &s_dma_buf[0], (size_t)(n - first));
            }
            slot->len = n;

            s_q_head = (uint8_t)((s_q_head + 1u) % RS485_FRAME_Q_CAP);
            s_q_cnt++;
        } else {
            /* 队列满：丢弃这一帧 */
            s_cnt_oe++;
        }
    }

    s_dma_last = cur;
}

/* ====== 解析接收帧：在主循环中调用 ====== */

void RS485_Sniff_Drain(void)
{
    if (s_q_cnt == 0u) {
        return;    /* 没有新帧，立即返回 */
    }

    uint16_t n;
    uint8_t tmp[SNIFF_BUF_SZ];

    __disable_irq();
    if (s_q_cnt == 0u) {
        __enable_irq();
        return;
    }

    n = s_frame_q[s_q_tail].len;
    if (n > SNIFF_BUF_SZ) {
        n = SNIFF_BUF_SZ;
    }
    memcpy(tmp, s_frame_q[s_q_tail].data, n);
    s_q_tail = (uint8_t)((s_q_tail + 1u) % RS485_FRAME_Q_CAP);
    s_q_cnt--;
    __enable_irq();

    if (n == 0u) {
        return;
    }

    int parsed_go = 0;
    int parsed_lk = 0;

    /* --- GO-M8010 帧：固定 16 字节，帧头 0xFD 0xEE --- */
    if (n >= 3u) {
        for (uint16_t i = 0; i + 1u < n; ++i) {
            if (tmp[i] == 0xFD && tmp[i + 1u] == 0xEE) {
                uint16_t rem = (uint16_t)(n - i);
                RS485_OnM8010Frame(&tmp[i], rem);
                parsed_go++;
                /* 如果 rem>=16，则跳过本帧避免重复识别 */
                if (rem >= 16u) {
                    i = (uint16_t)(i + 15u);
                }
            }
        }
    }

    /* --- 瓴控 LK 帧：帧头 0x3E --- */
    if (n >= 5u) {
        for (uint16_t i = 0; i < n; ++i) {
            if (tmp[i] == 0x3E) {
                uint16_t rem = (uint16_t)(n - i);
                RS485_OnLKFrame(&tmp[i], rem);
                parsed_lk++;
            }
        }
    }

#if RS485_SNIFF_DEBUG_HEX
    if (parsed_go == 0 && parsed_lk == 0) {
        printf("[SNIFF] len=%u\r\n  ", (unsigned)n);
        for (uint16_t i = 0; i < n; ++i) {
            printf("%02X ", tmp[i]);
            if (((i + 1u) % 16u) == 0u) {
                printf("\r\n  ");
            }
        }
        printf("\r\n");
    }
#else
    (void)parsed_go;
    (void)parsed_lk;
#endif
}

/* ====== 诊断接口 ====== */

uint8_t RS485_SeenAny(void)
{
    return s_any_rx;
}

void RS485_GetDiag(uint32_t *fe, uint32_t *oe, uint32_t *bytes_total)
{
    if (fe) {
        *fe = s_cnt_fe;
    }
    if (oe) {
        *oe = s_cnt_oe;
    }
    if (bytes_total) {
        *bytes_total = s_bytes_total;
    }
}

void RS485_DebugGetStats(uint32_t *poll_cnt,
                         uint32_t *poll_flags,
                         uint32_t *last_sr,
                         uint32_t *last_cr1,
                         uint32_t *last_cr3)
{
    if (poll_cnt)  *poll_cnt  = s_poll_cnt;
    if (poll_flags)*poll_flags= s_poll_flags;
    if (last_sr)   *last_sr   = s_last_sr;
    if (last_cr1)  *last_cr1  = s_last_cr1;
    if (last_cr3)  *last_cr3  = s_last_cr3;
}

/* ====== 波特率会话管理（Phase A） ====== */

static void rs485_uart_clear_rx_error_flags(UART_HandleTypeDef *huart)
{
    volatile uint32_t tmp;
    tmp = huart->Instance->SR;
    tmp = huart->Instance->DR;
    (void)tmp;
}

HAL_StatusTypeDef RS485_Bus_SwitchBaud(uint32_t baud, uint32_t timeout_ms)
{
    UART_HandleTypeDef *huart = M8010_UART;

    if (baud == 0u || huart == NULL) {
        return HAL_ERROR;
    }

    /* 1) 等待当前发送彻底完成，避免切换中断帧 */
    uint32_t t0 = HAL_GetTick();
    while (__HAL_UART_GET_FLAG(huart, UART_FLAG_TC) == RESET) {
        if (timeout_ms != HAL_MAX_DELAY &&
            (HAL_GetTick() - t0) >= timeout_ms) {
            return HAL_TIMEOUT;
        }
    }

    /* 2) 停止 DMA 接收，避免切波特率期间写入旧缓冲 */
    (void)HAL_UART_DMAStop(huart);

    /* 3) 清标志与残留字节，防止带入下一次会话 */
    __HAL_UART_CLEAR_IDLEFLAG(huart);
    rs485_uart_clear_rx_error_flags(huart);

    /* 4) 重置 sniff 内部状态 */
    RS485_Sniff_Start();

    /* 5) 如有必要，重配 UART 波特率 */
    if (huart->Init.BaudRate != baud) {
        if (HAL_UART_DeInit(huart) != HAL_OK) {
            return HAL_ERROR;
        }
        huart->Init.BaudRate = baud;
        if (HAL_UART_Init(huart) != HAL_OK) {
            return HAL_ERROR;
        }
    }

    /* 6) 重新使能 IDLE 中断 + DMA 接收 */
    __HAL_UART_ENABLE_IT(huart, UART_IT_IDLE);
    if (HAL_UART_Receive_DMA(huart, s_dma_buf, RS485_DMA_RX_BUF_SZ) != HAL_OK) {
        return HAL_ERROR;
    }

    s_bus_baud = baud;
    return HAL_OK;
}

uint32_t RS485_Bus_GetBaud(void)
{
    return s_bus_baud;
}

HAL_StatusTypeDef RS485_Bus_BeginTxRxWindow(uint32_t baud, uint32_t timeout_ms)
{
    return RS485_Bus_SwitchBaud(baud, timeout_ms);
}

void RS485_Bus_EndWindow(void)
{
    __HAL_UART_CLEAR_IDLEFLAG(M8010_UART);
}
