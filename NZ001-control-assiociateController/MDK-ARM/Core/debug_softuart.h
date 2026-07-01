#ifndef DEBUG_SOFTUART_H
#define DEBUG_SOFTUART_H

#include "stm32f1xx_hal.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifndef DBG_UART_BAUD
#define DBG_UART_BAUD  9600u
#endif

void DBG_UART_Init(void);
int DBG_UART_RxDequeue(void);
void DBG_UART_PutChar(char ch);
void DBG_UART_PutString(const char *s);
void DBG_UART_Printf(const char *fmt, ...);
int DBG_UART_GetCharBlocking(uint32_t timeout_ms);

#ifdef __cplusplus
}
#endif

#endif /* DEBUG_SOFTUART_H */
