#ifndef RS485_BUS_TX_H
#define RS485_BUS_TX_H

#include "stm32f1xx_hal.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Unified RS485 TX gate. 1=enabled, 0=drop all TX. */
extern volatile uint8_t g_rs485_tx_enable;

/* Enable/disable unified RS485 transmitter gate. */
void RS485_BusTx_SetEnable(uint8_t enable);
uint8_t RS485_BusTx_GetEnable(void);

/* Send raw bytes on RS485 bus.
 * - This function is protocol-agnostic and can be shared by all motor models.
 * - Baudrate must already be selected by upper-layer bus session manager.
 * - timeout_ms is used for TXE/TC polling timeout.
 */
HAL_StatusTypeDef RS485_Bus_TxBytes(const uint8_t *data, uint16_t len, uint32_t timeout_ms);

/* Backward-compatible API used by existing modules.
 * Uses a conservative default timeout.
 */
void RS485_TxBytes(const uint8_t *data, uint16_t len);

#ifdef __cplusplus
}
#endif

#endif /* RS485_BUS_TX_H */
