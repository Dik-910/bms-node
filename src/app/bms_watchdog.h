#ifndef BMS_WATCHDOG_H
#define BMS_WATCHDOG_H

#include <stdint.h>

/*
 * 软件看门狗：监控每个周期任务的心跳。
 *
 * 硬件看门狗只能发现「整个程序卡死」。三个任务里只有一个卡住时，
 * 主循环还在跑、还在喂狗，硬件看门狗永远不会动。
 * 所以喂狗条件必须是「所有任务都按时报到」，而不是「主循环还活着」。
 *
 * 这个模块只做判定，不碰硬件。调用方按 check 的返回值决定要不要喂狗：
 * 返回 0 时停止喂，让硬件看门狗复位；PC 上没有硬件看门狗，
 * 表现为返回 0 并置位 trip_mask，测试据此断言。
 */

#define BMS_WD_TASK_COUNT 4

typedef enum
{
    BMS_WD_TASK_SAMPLE = 0, /* 采样、估算、保护 */
    BMS_WD_TASK_COMM,       /* 诊断与周期上报 */
    BMS_WD_TASK_MAINT,      /* 持久化、均衡维护 */
    BMS_WD_TASK_LOOP        /* 主循环本身 */
} bms_wd_task_t;

typedef struct
{
    uint32_t last_beat_ms[BMS_WD_TASK_COUNT];
    uint32_t timeout_ms[BMS_WD_TASK_COUNT];
    uint32_t trip_mask;  /* 曾经超时的任务位，锁存到下次 init */
    uint32_t trip_count; /* 新增超时任务的次数，不是 check 次数 */
} bms_watchdog_t;

/*
 * 默认超时按各任务的实际周期给，留 2 到 3 倍余量：
 * 采样 10 ms、通信 2 ms、维护 200 ms、主循环 20 ms。
 */
void bms_watchdog_default_timeouts(uint32_t out[BMS_WD_TASK_COUNT]);

void bms_watchdog_init(bms_watchdog_t *wd, const uint32_t timeouts[BMS_WD_TASK_COUNT],
                       uint32_t now_ms);

/* 任务完成一轮后调用。必须传当次的时间戳，不能是缓存的旧值。 */
void bms_watchdog_beat(bms_watchdog_t *wd, bms_wd_task_t task, uint32_t now_ms);

/*
 * 检查全部任务。返回 1 表示都可以喂硬件看门狗，0 表示有任务超时。
 * 超时的任务会锁存到 trip_mask；只有当出现新的超时任务时才累加 trip_count，
 * 否则持续超时会把计数刷成无意义的大数。
 */
int bms_watchdog_check(bms_watchdog_t *wd, uint32_t now_ms);

uint32_t bms_watchdog_trip_mask(const bms_watchdog_t *wd);

#endif
