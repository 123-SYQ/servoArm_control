#include "debug_softuart.h"

#include <stdarg.h>

void DBG_UART_Init(void)
{
}

int DBG_UART_RxDequeue(void)
{
    return -1;
}

void DBG_UART_PutChar(char ch)
{
    (void)ch;
}

void DBG_UART_PutString(const char *s)
{
    (void)s;
}

void DBG_UART_Printf(const char *fmt, ...)
{
    (void)fmt;
}

int DBG_UART_GetCharBlocking(uint32_t timeout_ms)
{
    (void)timeout_ms;
    return -1;
}
