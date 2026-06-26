#include "mcu_link.h"

static UART_HandleTypeDef *s_uart;
static uint8_t s_it_rx_byte;
static uint8_t s_rx_buf[MCU_LINK_RX_BUF_SIZE];
static volatile uint16_t s_rx_head;
static volatile uint16_t s_rx_tail;
static volatile uint32_t s_rx_count;
static volatile uint32_t s_tx_count;

static void rx_push(uint8_t byte)
{
    uint16_t next = (uint16_t)((s_rx_head + 1u) % MCU_LINK_RX_BUF_SIZE);
    if (next == s_rx_tail) {
        s_rx_tail = (uint16_t)((s_rx_tail + 1u) % MCU_LINK_RX_BUF_SIZE);
    }
    s_rx_buf[s_rx_head] = byte;
    s_rx_head = next;
    s_rx_count++;
}

void McuLink_Init(UART_HandleTypeDef *huart)
{
    s_uart = huart;
    s_rx_head = 0u;
    s_rx_tail = 0u;
    s_rx_count = 0u;
    s_tx_count = 0u;
    if (s_uart != NULL) {
        (void)HAL_UART_Receive_IT(s_uart, &s_it_rx_byte, 1u);
    }
}

void McuLink_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (s_uart == NULL || huart != s_uart) {
        return;
    }

    rx_push(s_it_rx_byte);
    (void)HAL_UART_Receive_IT(s_uart, &s_it_rx_byte, 1u);
}

UART_HandleTypeDef *McuLink_GetUart(void)
{
    return s_uart;
}

uint8_t McuLink_IsReady(void)
{
    return (s_uart != NULL) ? 1u : 0u;
}

uint16_t McuLink_RxAvailable(void)
{
    if (s_rx_head >= s_rx_tail) {
        return (uint16_t)(s_rx_head - s_rx_tail);
    }
    return (uint16_t)(MCU_LINK_RX_BUF_SIZE - s_rx_tail + s_rx_head);
}

int McuLink_ReadByte(uint8_t *out)
{
    if (out == NULL || s_rx_head == s_rx_tail) {
        return 0;
    }

    *out = s_rx_buf[s_rx_tail];
    s_rx_tail = (uint16_t)((s_rx_tail + 1u) % MCU_LINK_RX_BUF_SIZE);
    return 1;
}

void McuLink_RxFlush(void)
{
    s_rx_head = 0u;
    s_rx_tail = 0u;
}

HAL_StatusTypeDef McuLink_Write(const uint8_t *data, uint16_t len, uint32_t timeout_ms)
{
    HAL_StatusTypeDef st;

    if (s_uart == NULL || data == NULL || len == 0u) {
        return HAL_ERROR;
    }

    st = HAL_UART_Transmit(s_uart, (uint8_t *)data, len, timeout_ms);
    if (st == HAL_OK) {
        s_tx_count += (uint32_t)len;
    }
    return st;
}

HAL_StatusTypeDef McuLink_WriteByte(uint8_t byte, uint32_t timeout_ms)
{
    return McuLink_Write(&byte, 1u, timeout_ms);
}

uint32_t McuLink_GetRxCount(void)
{
    return s_rx_count;
}

uint32_t McuLink_GetTxCount(void)
{
    return s_tx_count;
}
