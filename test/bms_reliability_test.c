/*
 * bms_reliability_test.c —— 复位原因、软件看门狗、事件日志
 *
 * 这三样是「节点死机了怎么办」的答案，验证重点不在正常路径：
 *   1. 复位原因：名称与解析必须互逆，非法文本不能变成假原因
 *   2. 看门狗：只有全部任务都报到才能喂狗，单个任务卡死必须能发现
 *   3. 事件日志：满了以后覆盖最旧的，序号持续递增不回退
 */
#define _GNU_SOURCE

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "bms_event.h"
#include "bms_reset.h"
#include "bms_watchdog.h"

static int g_fail;
static int g_total;

static void check(int cond, const char *what, long got, long want)
{
    g_total++;
    if (!cond)
    {
        g_fail++;
        printf("  [FAIL] %s (got %ld, want %ld)\n", what, got, want);
    }
}

/* ---------------- 复位原因 ---------------- */

static void test_reset(void)
{
    int i;

    printf("-- 复位原因 --\n");

    check(strcmp(bms_reset_cause_name(BMS_RESET_WATCHDOG), "watchdog") == 0,
          "看门狗的名称", 0, 0);
    check(bms_reset_cause_parse("brownout") == BMS_RESET_BROWNOUT,
          "解析 brownout", (long)bms_reset_cause_parse("brownout"),
          (long)BMS_RESET_BROWNOUT);

    check(bms_reset_cause_parse("nonsense") == BMS_RESET_UNKNOWN,
          "未知文本", (long)bms_reset_cause_parse("nonsense"),
          (long)BMS_RESET_UNKNOWN);
    check(bms_reset_cause_parse(0) == BMS_RESET_UNKNOWN, "空指针", 0, 0);
    check(bms_reset_cause_parse("") == BMS_RESET_UNKNOWN, "空串", 0, 0);

    /* 名称与解析必须互逆，否则日志里看到的和读回来的不是同一个原因 */
    for (i = 0; i <= (int)BMS_RESET_UNKNOWN; i++)
    {
        int back = (int)bms_reset_cause_parse(bms_reset_cause_name((bms_reset_cause_t)i));
        check(back == i, "名称与解析互逆", back, i);
    }

    /* 越界的枚举值不能读出界外内存 */
    check(strcmp(bms_reset_cause_name((bms_reset_cause_t)99), "unknown") == 0,
          "越界枚举退化为 unknown", 0, 0);

    setenv("BMS_RESET_CAUSE", "watchdog", 1);
    check(bms_reset_cause_read() == BMS_RESET_WATCHDOG,
          "环境变量指定看门狗", (long)bms_reset_cause_read(),
          (long)BMS_RESET_WATCHDOG);

    setenv("BMS_RESET_CAUSE", "garbage", 1);
    check(bms_reset_cause_read() == BMS_RESET_POWER_ON,
          "非法文本按上电处理", (long)bms_reset_cause_read(),
          (long)BMS_RESET_POWER_ON);

    unsetenv("BMS_RESET_CAUSE");
    check(bms_reset_cause_read() == BMS_RESET_POWER_ON,
          "未设置按上电处理", (long)bms_reset_cause_read(),
          (long)BMS_RESET_POWER_ON);
}

/* ---------------- 软件看门狗 ---------------- */

static void test_watchdog(void)
{
    bms_watchdog_t wd;
    uint32_t to[BMS_WD_TASK_COUNT] = {30, 6, 600, 60};

    printf("-- 软件看门狗 --\n");

    bms_watchdog_init(&wd, to, 0);
    check(bms_watchdog_check(&wd, 0) == 1, "初始化后健康", 1, 1);

    bms_watchdog_beat(&wd, BMS_WD_TASK_SAMPLE, 10);
    bms_watchdog_beat(&wd, BMS_WD_TASK_COMM, 10);
    bms_watchdog_beat(&wd, BMS_WD_TASK_MAINT, 10);
    bms_watchdog_beat(&wd, BMS_WD_TASK_LOOP, 10);
    check(bms_watchdog_check(&wd, 10) == 1, "全部打卡后健康", 1, 1);

    /* 到 20 ms 时 COMM 已经 10 ms 没报到，超过 6 ms 的阈值 */
    check(bms_watchdog_check(&wd, 20) == 0, "单个任务超时要能发现", 0, 0);
    check(bms_watchdog_trip_mask(&wd) == (1u << BMS_WD_TASK_COMM),
          "只置 COMM 位", (long)bms_watchdog_trip_mask(&wd),
          (long)(1u << BMS_WD_TASK_COMM));
    check(wd.trip_count == 1, "首次超时计数", (long)wd.trip_count, 1);

    /* 持续超时不该反复计数 */
    check(bms_watchdog_check(&wd, 25) == 0, "仍然超时", 0, 0);
    check(wd.trip_count == 1, "持续超时不重复计数", (long)wd.trip_count, 1);

    /* 补一次心跳后恢复，但 latched 的 mask 不清 —— 它记录的是「这次运行期出过事」 */
    bms_watchdog_beat(&wd, BMS_WD_TASK_COMM, 25);
    check(bms_watchdog_check(&wd, 26) == 1, "补心跳后恢复", 1, 1);
    check(bms_watchdog_trip_mask(&wd) != 0, "恢复后 trip_mask 仍锁存", 1, 1);

    /* 70 ms 时 SAMPLE（30）与 LOOP（60）也超时了，属于新的超时任务 */
    check(bms_watchdog_check(&wd, 70) == 0, "多个任务同时超时", 0, 0);
    check(wd.trip_count == 2, "新增超时任务才计数", (long)wd.trip_count, 2);

    /* 时间戳回绕：无符号相减要能算对间隔 */
    bms_watchdog_init(&wd, to, 0xFFFFFFFEu);
    bms_watchdog_beat(&wd, BMS_WD_TASK_SAMPLE, 0xFFFFFFFEu);
    bms_watchdog_beat(&wd, BMS_WD_TASK_COMM, 0xFFFFFFFEu);
    bms_watchdog_beat(&wd, BMS_WD_TASK_MAINT, 0xFFFFFFFEu);
    bms_watchdog_beat(&wd, BMS_WD_TASK_LOOP, 0xFFFFFFFEu);
    check(bms_watchdog_check(&wd, 0x00000002u) == 1,
          "时间戳回绕后间隔仍是 4 ms", 1, 1);

    /* 空指针不能崩 */
    check(bms_watchdog_check(0, 0) == 0, "空对象返回不健康", 0, 0);
    bms_watchdog_beat(0, BMS_WD_TASK_COMM, 0);
    check(bms_watchdog_trip_mask(0) == 0, "空对象 mask 为 0", 0, 0);
}

/* ---------------- 事件日志 ---------------- */

static void test_event(void)
{
    bms_event_log_t log;
    bms_event_t e;
    int i;

    printf("-- 事件日志 --\n");

    bms_event_init(&log);
    check(bms_event_retained(&log) == 0, "初始为空", (long)bms_event_retained(&log), 0);
    check(bms_event_at(&log, 0, &e) == 0, "空日志取不到", 0, 0);
    check(bms_event_at(&log, 0, 0) == 0, "空输出指针", 0, 0);

    bms_event_push(&log, BMS_EVT_RESET, (uint8_t)BMS_RESET_WATCHDOG, 100);
    bms_event_push(&log, BMS_EVT_WDT_TRIP, 0x0A, 200);

    check(bms_event_retained(&log) == 2, "两条", (long)bms_event_retained(&log), 2);
    check(bms_event_at(&log, 0, &e) && e.type == BMS_EVT_RESET &&
              e.arg == (uint8_t)BMS_RESET_WATCHDOG && e.at_ms == 100,
          "最旧的是复位", (long)e.type, (long)BMS_EVT_RESET);
    check(bms_event_at(&log, 1, &e) && e.seq == 1, "序号递增", (long)e.seq, 1);
    check(bms_event_at(&log, 2, &e) == 0, "越界取不到", 0, 0);

    /* 写满再加：最旧的被覆盖，容量不涨，序号继续走 */
    for (i = 0; i < BMS_EVENT_CAP; i++)
        bms_event_push(&log, BMS_EVT_PROTECT_ENTER, (uint8_t)i, (uint32_t)(300 + i));

    check(bms_event_retained(&log) == BMS_EVENT_CAP, "容量封顶",
          (long)bms_event_retained(&log), BMS_EVENT_CAP);

    /* 总共写了 18 条，capacity 16，最旧的应该是第三批里的第 0 条 */
    check(bms_event_at(&log, 0, &e) && e.arg == 0, "最旧的是被保留下来的第一条",
          (long)e.arg, 0);
    check(e.seq == 2, "序号不因覆盖而回退", (long)e.seq, 2);

    /* 最后一条应当是刚写进去的 */
    check(bms_event_at(&log, BMS_EVENT_CAP - 1, &e) &&
              e.arg == (uint8_t)(BMS_EVENT_CAP - 1),
          "最新的是最后写入的", (long)e.arg, BMS_EVENT_CAP - 1);
    check(e.seq == 17, "序号连续", (long)e.seq, 17);

    check(strcmp(bms_event_type_name(BMS_EVT_WDT_TRIP), "wdt-trip") == 0, "事件名称", 0, 0);
    check(strcmp(bms_event_type_name((bms_event_type_t)99), "unknown") == 0,
          "越界类型退化为 unknown", 0, 0);

    bms_event_init(0);
    bms_event_push(0, BMS_EVT_RESET, 0, 0);
    check(bms_event_retained(0) == 0, "空对象不崩", 0, 0);
}

int main(void)
{
    printf("=== bms_reliability_test ===\n");

    test_reset();
    test_watchdog();
    test_event();

    printf("Result: %d checks, %d failed\n", g_total, g_fail);
    return g_fail ? 1 : 0;
}
