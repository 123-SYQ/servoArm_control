#include "rs485_bus_tx.h"
#include "go_m8010_port.h"  /* provides M8010_UART + DE/RE config */

volatile uint8_t g_rs485_tx_enable = 1u;

static inline void rs485_dir_tx(void)
{
#if RS485_AUTO_DIR
#else
    HAL_GPIO_WritePin(RS485_RE_GPIO_Port, RS485_RE_Pin,
                      RS485_RE_ACTIVE_LOW ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(RS485_DE_GPIO_Port, RS485_DE_Pin, GPIO_PIN_SET);
#endif
}

static inline void rs485_dir_rx(void)
{
#if RS485_AUTO_DIR
#else
    HAL_GPIO_WritePin(RS485_RE_GPIO_Port, RS485_RE_Pin,
                      RS485_RE_ACTIVE_LOW ? GPIO_PIN_RESET : GPIO_PIN_SET);
    HAL_GPIO_WritePin(RS485_DE_GPIO_Port, RS485_DE_Pin, GPIO_PIN_RESET);
#endif
}

/* Keep a short guard time after TX complete for transceiver turnaround. */
static inline void txrx_turnaround_us(void)
{
    for (volatile int i = 0; i < 800; ++i) {
        __NOP();
    }
}

void RS485_BusTx_SetEnable(uint8_t enable)
{
    g_rs485_tx_enable = (enable != 0u) ? 1u : 0u;
}

uint8_t RS485_BusTx_GetEnable(void)
{
    return g_rs485_tx_enable;
}

HAL_StatusTypeDef RS485_Bus_TxBytes(const uint8_t *data, uint16_t len, uint32_t timeout_ms)
{
    UART_HandleTypeDef *huart = M8010_UART;
    USART_TypeDef *u;
    uint32_t t0;

    if (huart == NULL || huart->Instance == NULL || data == NULL || len == 0u) {
        return HAL_ERROR;
    }
    if (g_rs485_tx_enable == 0u) {
        return HAL_OK;
    }

    u = huart->Instance;
    SET_BIT(u->CR1, USART_CR1_TE | USART_CR1_RE);

    rs485_dir_tx();

    for (uint16_t i = 0; i < len; ++i) {
        t0 = HAL_GetTick();
        while ((u->SR & USART_SR_TXE) == 0u) {
            if (timeout_ms != HAL_MAX_DELAY &&
                (HAL_GetTick() - t0) >= timeout_ms) {
                rs485_dir_rx();
                return HAL_TIMEOUT;
            }
        }
        u->DR = data[i];
    }

    t0 = HAL_GetTick();
    while ((u->SR & USART_SR_TC) == 0u) {
        if (timeout_ms != HAL_MAX_DELAY &&
            (HAL_GetTick() - t0) >= timeout_ms) {
            rs485_dir_rx();
            return HAL_TIMEOUT;
        }
    }

    rs485_dir_rx();
    txrx_turnaround_us();
    return HAL_OK;
}

void RS485_TxBytes(const uint8_t *data, uint16_t len)
{
    (void)RS485_Bus_TxBytes(data, len, 20u);
}
