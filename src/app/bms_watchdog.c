#include "bms_watchdog.h"

#include <string.h>

void bms_watchdog_default_timeouts(uint32_t out[BMS_WD_TASK_COUNT])
{
    if (out == 0)
        return;

    /*
     * 留 2 到 3 倍余量。留太少会误判（主循环偶尔被一次刷写阻塞几十毫秒），
     * 留太多则失去意义（真的卡死了也要等半天才复位）。
     */
    out[BMS_WD_TASK_SAMPLE] = 30; /* 周期 10 ms */
    out[BMS_WD_TASK_COMM] = 6;    /* 周期 2 ms */
    out[BMS_WD_TASK_MAINT] = 600; /* 周期 200 ms */
    out[BMS_WD_TASK_LOOP] = 60;   /* 主循环 2 ms，但要容纳单轮的长处理 */
}

void bms_watchdog_init(bms_watchdog_t *wd, const uint32_t timeouts[BMS_WD_TASK_COUNT],
                       uint32_t now_ms)
{
    uint32_t fallback[BMS_WD_TASK_COUNT];
    int i;

    if (wd == 0)
        return;

    if (timeouts == 0)
    {
        bms_watchdog_default_timeouts(fallback);
        timeouts = fallback;
    }

    memset(wd, 0, sizeof(*wd));

    /*
     * 初始心跳取当前时间。若取 0，开机时 now 已经走了几十毫秒，
     * 第一次 check 会把所有任务判成超时。
     */
    for (i = 0; i < BMS_WD_TASK_COUNT; i++)
    {
        wd->timeout_ms[i] = timeouts[i];
        wd->last_beat_ms[i] = now_ms;
    }
}

void bms_watchdog_beat(bms_watchdog_t *wd, bms_wd_task_t task, uint32_t now_ms)
{
    unsigned idx = (unsigned)task;

    if (wd == 0 || idx >= (unsigned)BMS_WD_TASK_COUNT)
        return;

    wd->last_beat_ms[idx] = now_ms;
}

int bms_watchdog_check(bms_watchdog_t *wd, uint32_t now_ms)
{
    uint32_t stale = 0;
    int i;

    if (wd == 0)
        return 0;

    for (i = 0; i < BMS_WD_TASK_COUNT; i++)
    {
        /* 无符号相减：时间戳回绕时也能算对间隔 */
        if ((uint32_t)(now_ms - wd->last_beat_ms[i]) > wd->timeout_ms[i])
            stale |= (1u << (unsigned)i);
    }

    if (stale != 0)
    {
        /* 只在出现新的超时任务时计数，否则持续超时会把计数刷成没有意义的大数 */
        if ((stale & ~wd->trip_mask) != 0)
            wd->trip_count++;

        wd->trip_mask |= stale;
        return 0;
    }

    return 1;
}

uint32_t bms_watchdog_trip_mask(const bms_watchdog_t *wd)
{
    return (wd != 0) ? wd->trip_mask : 0;
}
