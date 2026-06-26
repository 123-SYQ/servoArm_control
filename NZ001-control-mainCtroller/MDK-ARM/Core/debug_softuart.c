/**
 * @file debug_softuart.c
 * @brief 软串口：PA11 TX（DWT 节拍）、PA12 RX（EXTI 下降沿 + TIM2 单次中断采样 8N1 + 环形队列）。
 */
#include "debug_softuart.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

/* ---------- HCLK 位节拍（TX / GetCharBlocking） ---------- */
static uint32_t s_bit_ticks = 0u;

/* ---------- TIM2 RX：队列与位采样 ---------- */
#define DBG_UART_RX_QSIZE  256u

static volatile uint8_t  s_rx_q_buf[DBG_UART_RX_QSIZE];
static volatile uint8_t  s_rx_qh;
static volatile uint8_t  s_rx_qt;
static volatile uint8_t  s_rx_busy;
static volatile uint8_t  s_rx_byte;
static volatile uint8_t  s_rx_bits_done;
static uint16_t          s_tim2_rx_bit_ticks;

static uint32_t tim2_input_clk_hz(void)
{
    uint32_t pclk1 = HAL_RCC_GetPCLK1Freq();
    uint32_t cfgr  = RCC->CFGR;
    if ((cfgr & RCC_CFGR_PPRE1) != RCC_CFGR_PPRE1_DIV1) {
        return pclk1 * 2u;
    }
    return pclk1;
}

static void rx_q_push_isr(uint8_t b)
{
    uint8_t next = (uint8_t)(s_rx_qh + 1u);
    if (next == s_rx_qt) {
        return;
    }
    s_rx_q_buf[s_rx_qh] = b;
    s_rx_qh             = next;
}

static void tim2_one_shot_start(uint16_t arr_plus1_ticks)
{
    if (arr_plus1_ticks < 2u) {
        arr_plus1_ticks = 2u;
    }
    TIM2->CR1 &= (uint16_t)~TIM_CR1_CEN;
    TIM2->CNT  = 0u;
    TIM2->ARR  = (uint16_t)(arr_plus1_ticks - 1u);
    TIM2->SR   = 0u;
    TIM2->EGR  = TIM_EGR_UG;
    TIM2->DIER = TIM_DIER_UIE;
    TIM2->CR1  = (uint16_t)(TIM_CR1_OPM | TIM_CR1_URS);
    TIM2->CR1 |= TIM_CR1_CEN;
}

void TIM2_IRQHandler(void)
{
    if ((TIM2->SR & TIM_SR_UIF) == 0u) {
        return;
    }
    TIM2->SR = (uint16_t)~TIM_SR_UIF;

    if (s_rx_busy == 0u) {
        TIM2->CR1 &= (uint16_t)~TIM_CR1_CEN;
        TIM2->DIER = 0u;
        return;
    }

    GPIO_PinState st = HAL_GPIO_ReadPin(DBG_UART_RX_Port, DBG_UART_RX_Pin);
    uint8_t       bit = (st == GPIO_PIN_SET) ? 1u : 0u;

    s_rx_byte |= (uint8_t)(bit << s_rx_bits_done);
    s_rx_bits_done++;

    if (s_rx_bits_done < 8u) {
        tim2_one_shot_start(s_tim2_rx_bit_ticks);
        return;
    }

    rx_q_push_isr(s_rx_byte);
    s_rx_busy = 0u;
    TIM2->CR1 &= (uint16_t)~TIM_CR1_CEN;
    TIM2->DIER = 0u;
    EXTI->IMR |= EXTI_IMR_MR12;
}

void EXTI15_10_IRQHandler(void)
{
    if (__HAL_GPIO_EXTI_GET_IT(DBG_UART_RX_Pin) == 0u) {
        return;
    }
    __HAL_GPIO_EXTI_CLEAR_IT(DBG_UART_RX_Pin);

    if (s_rx_busy != 0u) {
        return;
    }

    s_rx_busy      = 1u;
    s_rx_byte      = 0u;
    s_rx_bits_done = 0u;

    EXTI->IMR &= (uint32_t)~EXTI_IMR_MR12;

    {
        uint16_t first = (uint16_t)((uint32_t)s_tim2_rx_bit_ticks + (uint32_t)(s_tim2_rx_bit_ticks >> 1));
        tim2_one_shot_start(first);
    }
}

static void dbg_uart_rx_irq_init(void)
{
    uint32_t timclk = tim2_input_clk_hz();
    uint32_t baud   = (uint32_t)DBG_UART_BAUD;
    uint32_t bt     = (timclk + baud / 2u) / baud;
    if (bt < 4u) {
        bt = 4u;
    }
    if (bt > 60000u) {
        bt = 60000u;
    }
    s_tim2_rx_bit_ticks = (uint16_t)bt;

    s_rx_qh = s_rx_qt = 0u;
    s_rx_busy         = 0u;

    __HAL_RCC_AFIO_CLK_ENABLE();
    __HAL_RCC_TIM2_CLK_ENABLE();

    HAL_NVIC_SetPriority(TIM2_IRQn, 5u, 0u);
    HAL_NVIC_EnableIRQ(TIM2_IRQn);

    TIM2->CR1  = 0u;
    TIM2->PSC  = 0u;
    TIM2->ARR  = 0xFFFFu;
    TIM2->CNT  = 0u;
    TIM2->SR   = 0u;
    TIM2->DIER = 0u;
    TIM2->EGR  = TIM_EGR_UG;

    GPIO_InitTypeDef g = {0};
    g.Pin  = DBG_UART_RX_Pin;
    g.Mode = GPIO_MODE_IT_FALLING;
    g.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(DBG_UART_RX_Port, &g);

    HAL_NVIC_SetPriority(EXTI15_10_IRQn, 5u, 0u);
    HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);
}

int DBG_UART_RxDequeue(void)
{
    __disable_irq();
    if (s_rx_qh == s_rx_qt) {
        __enable_irq();
        return -1;
    }
    uint8_t b = s_rx_q_buf[s_rx_qt];
    s_rx_qt   = (uint8_t)(s_rx_qt + 1u);
    __enable_irq();
    return (int)b;
}

/* ---------- TX / 公共 ---------- */
static uint32_t DBG_UART_GetBitTicks(void)
{
    uint32_t hclk = HAL_RCC_GetHCLKFreq();
    if (hclk == 0u) {
        hclk = SystemCoreClock;
    }
    uint32_t ticks = hclk / DBG_UART_BAUD;
    if (ticks == 0u) {
        ticks = 1u;
    }
    return ticks;
}

static void DBG_UART_WaitUntil(uint32_t target)
{
    while ((int32_t)(DWT->CYCCNT - target) < 0) {
    }
}

void DBG_UART_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    GPIO_InitStruct.Pin   = DBG_UART_TX_Pin;
    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(DBG_UART_TX_Port, &GPIO_InitStruct);

    HAL_GPIO_WritePin(DBG_UART_TX_Port, DBG_UART_TX_Pin, GPIO_PIN_SET);

    GPIO_InitStruct.Pin  = DBG_UART_RX_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(DBG_UART_RX_Port, &GPIO_InitStruct);

    s_bit_ticks = DBG_UART_GetBitTicks();

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;

    dbg_uart_rx_irq_init();
}

void DBG_UART_PutChar(char c)
{
    uint32_t bit_ticks = DBG_UART_GetBitTicks();
    uint32_t t         = DWT->CYCCNT;

    HAL_GPIO_WritePin(DBG_UART_TX_Port, DBG_UART_TX_Pin, GPIO_PIN_RESET);
    t += bit_ticks;
    DBG_UART_WaitUntil(t);

    for (uint8_t i = 0; i < 8; ++i) {
        if (c & (1u << i)) {
            HAL_GPIO_WritePin(DBG_UART_TX_Port, DBG_UART_TX_Pin, GPIO_PIN_SET);
        } else {
            HAL_GPIO_WritePin(DBG_UART_TX_Port, DBG_UART_TX_Pin, GPIO_PIN_RESET);
        }
        t += bit_ticks;
        DBG_UART_WaitUntil(t);
    }

    HAL_GPIO_WritePin(DBG_UART_TX_Port, DBG_UART_TX_Pin, GPIO_PIN_SET);
    t += bit_ticks;
    DBG_UART_WaitUntil(t);

    t += bit_ticks / 2u;
    DBG_UART_WaitUntil(t);
}

void DBG_UART_PutString(const char *s)
{
    while (*s) {
        if (*s == '\n') {
            DBG_UART_PutChar('\r');
        }
        DBG_UART_PutChar(*s++);
    }
}

static void DBG_UART_DelayTicks(uint32_t ticks)
{
    uint32_t start = DWT->CYCCNT;
    while ((uint32_t)(DWT->CYCCNT - start) < ticks) {
    }
}

int DBG_UART_GetCharBlocking(uint32_t timeout_ms)
{
    uint32_t start_ms = HAL_GetTick();

    while (HAL_GPIO_ReadPin(DBG_UART_RX_Port, DBG_UART_RX_Pin) == GPIO_PIN_SET) {
        if ((HAL_GetTick() - start_ms) >= timeout_ms) {
            return -1;
        }
    }

    DBG_UART_DelayTicks(s_bit_ticks + s_bit_ticks / 2u);

    uint8_t value = 0;
    for (int i = 0; i < 8; ++i) {
        GPIO_PinState st = HAL_GPIO_ReadPin(DBG_UART_RX_Port, DBG_UART_RX_Pin);
        if (st == GPIO_PIN_SET) {
            value |= (uint8_t)(1u << i);
        }
        DBG_UART_DelayTicks(s_bit_ticks);
    }

    DBG_UART_DelayTicks(s_bit_ticks);

    return (int)value;
}

void DBG_UART_Printf(const char *fmt, ...)
{
    char buf[256];

    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);

    if (n <= 0) {
        return;
    }
    if (n > (int)sizeof(buf)) {
        n = (int)sizeof(buf);
    }

    for (int i = 0; i < n; ++i) {
        if (buf[i] == '\n') {
            DBG_UART_PutChar('\r');
        }
        DBG_UART_PutChar(buf[i]);
    }
}
