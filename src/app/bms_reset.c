#include "bms_reset.h"

#include <stdlib.h>
#include <string.h>

/* 顺序必须与 bms_reset_cause_t 一致，parse 与 name 都靠这张表 */
static const char *const g_names[] = {
    "power-on",
    "pin",
    "watchdog",
    "software",
    "brownout",
    "lockup",
    "unknown",
};

const char *bms_reset_cause_name(bms_reset_cause_t cause)
{
    unsigned idx = (unsigned)cause;

    if (idx > (unsigned)BMS_RESET_UNKNOWN)
        idx = (unsigned)BMS_RESET_UNKNOWN;

    return g_names[idx];
}

bms_reset_cause_t bms_reset_cause_parse(const char *text)
{
    int i;

    if (text == 0 || text[0] == '\0')
        return BMS_RESET_UNKNOWN;

    for (i = 0; i <= (int)BMS_RESET_UNKNOWN; i++)
    {
        if (strcmp(text, g_names[i]) == 0)
            return (bms_reset_cause_t)i;
    }

    return BMS_RESET_UNKNOWN;
}

bms_reset_cause_t bms_reset_cause_read(void)
{
    const char *env = getenv("BMS_RESET_CAUSE");
    bms_reset_cause_t cause;

    if (env == 0)
        return BMS_RESET_POWER_ON;

    cause = bms_reset_cause_parse(env);

    /*
     * 文本不认识时按上电处理。宁可少报一次异常，也不要报一个假原因——
     * 假原因会把排查引到错误的方向，比没有信息更糟。
     */
    return (cause == BMS_RESET_UNKNOWN) ? BMS_RESET_POWER_ON : cause;
}
