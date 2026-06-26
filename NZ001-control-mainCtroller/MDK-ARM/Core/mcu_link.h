#ifndef MCU_LINK_H
#define MCU_LINK_H

#include <stdint.h>
#include "stm32f1xx_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 主控 USART1 (PA9/PA10) <-> 从控 USART2 (PA2/PA3)，两侧须一致 */
#ifndef MCU_LINK_BAUD
#define MCU_LINK_BAUD  115200u
#endif

#ifndef MCU_LINK_RX_BUF_SIZE
#define MCU_LINK_RX_BUF_SIZE  256u
#endif

void McuLink_Init(UART_HandleTypeDef *huart);
void McuLink_RxCpltCallback(UART_HandleTypeDef *huart);

UART_HandleTypeDef *McuLink_GetUart(void);
uint8_t McuLink_IsReady(void);

uint16_t McuLink_RxAvailable(void);
int McuLink_ReadByte(uint8_t *out);
void McuLink_RxFlush(void);

HAL_StatusTypeDef McuLink_Write(const uint8_t *data, uint16_t len, uint32_t timeout_ms);
HAL_StatusTypeDef McuLink_WriteByte(uint8_t byte, uint32_t timeout_ms);

uint32_t McuLink_GetRxCount(void);
uint32_t McuLink_GetTxCount(void);

#ifdef __cplusplus
}
#endif

#endif /* MCU_LINK_H */
