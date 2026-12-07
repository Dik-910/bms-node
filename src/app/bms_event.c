#include "bms_event.h"

#include <string.h>

/* 顺序必须与 bms_event_type_t 一致 */
static const char *const g_type_names[] = {
    "none",
    "reset",
    "wdt-trip",
    "nvm-rollback",
    "can-busoff",
    "protect-enter",
    "protect-exit",
    "flash-error",
    "ship-mode",
};

void bms_event_init(bms_event_log_t *log)
{
    if (log == 0)
        return;

    memset(log, 0, sizeof(*log));
}

void bms_event_push(bms_event_log_t *log, bms_event_type_t type, uint8_t arg, uint32_t now_ms)
{
    bms_event_t *e;

    if (log == 0)
        return;

    e = &log->slot[log->head];
    e->type = (uint16_t)type;
    e->arg = arg;
    e->reserved = 0;
    e->at_ms = now_ms;
    e->seq = log->seq;

    log->seq++;
    log->head = (log->head + 1) % BMS_EVENT_CAP;
    log->count++;
}

int bms_event_at(const bms_event_log_t *log, uint32_t i, bms_event_t *out)
{
    uint32_t retained;
    uint32_t start;

    if (log == 0 || out == 0)
        return 0;

    retained = bms_event_retained(log);
    if (i >= retained)
        return 0;

    /*
     * head 指向下一条要写的位置。未满时最旧的一条在 slot[0]；
     * 满了之后最旧的一条就在 head 上（它马上会被覆盖）。
     */
    start = (log->count >= BMS_EVENT_CAP) ? log->head : 0;

    *out = log->slot[(start + i) % BMS_EVENT_CAP];
    return 1;
}

uint32_t bms_event_retained(const bms_event_log_t *log)
{
    if (log == 0)
        return 0;

    return (log->count < BMS_EVENT_CAP) ? log->count : BMS_EVENT_CAP;
}

const char *bms_event_type_name(bms_event_type_t type)
{
    unsigned idx = (unsigned)type;

    if (idx >= (unsigned)(sizeof(g_type_names) / sizeof(g_type_names[0])))
        return "unknown";

    return g_type_names[idx];
}
