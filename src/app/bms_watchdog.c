#include "bms_watchdog.h"

#include <string.h>

void bms_watchdog_default_timeouts(uint32_t out[BMS_WD_TASK_COUNT])
{
    if (out == 0)
        return;

    /*
     * 超时值必须大于「任务单次最长阻塞」，否则正常干活也会被判成卡死。
     *
     * 最紧的是通信任务：一次多帧响应要按 500 us 一步推完，最多 50 步 ≈ 25 ms，
     * 所以它的阈值不能低于这个数。采样慢在 SOH 容量学习，维护慢在落盘。
     *
     * 这里的值是 PC 与联调环境用的宽松档。真实 MCU 上没有 POSIX 移植的
     * 调度抖动，可以按各任务周期的 2 到 3 倍收紧：采样 30 / 通信 50 /
     * 维护 600 / 主循环 20。
     */
    out[BMS_WD_TASK_SAMPLE] = 100; /* 周期 10 ms */
    out[BMS_WD_TASK_COMM] = 50;    /* 单次最长阻塞约 25 ms */
    out[BMS_WD_TASK_MAINT] = 2000; /* 周期 200 ms，含落盘 */
    out[BMS_WD_TASK_LOOP] = 200;   /* 单循环一轮含三个任务 */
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
