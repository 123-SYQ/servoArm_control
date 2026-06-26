#include "dbg_log.h"

static uint32_t s_dbg_log_mask = DBG_LOG_DEFAULT_MASK;

void DbgLog_Init(void)
{
    s_dbg_log_mask = DBG_LOG_DEFAULT_MASK;
}

uint32_t DbgLog_GetMask(void)
{
    return s_dbg_log_mask;
}

void DbgLog_SetMask(uint32_t m)
{
    s_dbg_log_mask = m;
}

int DbgLog_IsEnabled(uint32_t bit)
{
    return (s_dbg_log_mask & bit) != 0u ? 1 : 0;
}
