/*
 * bms_contactor_test.c —— 主继电器时序：预充、合闸、粘连
 *
 * 重点验证四件事：
 *   1. 预充没到门槛绝不合主继（合了就是拿触点挡涌流）
 *   2. 命令断开后母线仍带电，要能判成粘连并闩锁
 *   3. 有辅助触点时，它能区分「粘连」与「母线被外部带电」
 *   4. 故障清除必须建立在母线确实降下来的前提上
 */
#include <stdio.h>
#include <string.h>

#include "bms_contactor.h"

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

#define PACK_MV 52000u        /* 13 串 LFP，接近满电 */
#define BUS_DONE 48000u       /* 92% 包压，过预充门槛 */
#define BUS_HALF 26000u       /* 50%，预充没完成 */

static bms_contactor_t g_r;

/* 按 10 ms 一拍推进 n 拍，返回最后一次调用后的状态 */
static void tick(int n, int req, uint32_t pack, uint32_t bus, int aux)
{
    for (int i = 0; i < n; i++)
        bms_contactor_step(&g_r, req, pack, bus, aux, 10);
}

static void setup(void)
{
    bms_contactor_cfg_t cfg;

    bms_contactor_default_cfg(&cfg);
    bms_contactor_init(&g_r, &cfg);
}

/* ---------------- 正常时序 ---------------- */

static void test_boot_is_open(void)
{
    printf("\nBoot state\n");

    setup();

    check(g_r.state == BMS_CONTACTOR_OPEN, "starts open", g_r.state, BMS_CONTACTOR_OPEN);
    check(g_r.main_on == 0, "main off", g_r.main_on, 0);
    check(g_r.pre_on == 0, "precharge off", g_r.pre_on, 0);
    check(g_r.faults == 0, "no fault", g_r.faults, 0);
}

static void test_precharge_then_close(void)
{
    printf("\nPrecharge then close\n");

    setup();

    /* 请求合闸，母线还是 0：只能先走预充 */
    tick(1, 1, PACK_MV, 0, 0);
    check(g_r.state == BMS_CONTACTOR_PRECHARGE, "enters precharge", g_r.state,
          BMS_CONTACTOR_PRECHARGE);
    check(g_r.pre_on == 1, "precharge contactor on", g_r.pre_on, 1);
    check(g_r.main_on == 0, "main still off", g_r.main_on, 0);
    check(g_r.closes == 0, "not counted as closed", g_r.closes, 0);

    /* 母线升到 92%：合主继，断开预充 */
    tick(1, 1, PACK_MV, BUS_DONE, 0);
    check(g_r.state == BMS_CONTACTOR_CLOSED, "closes at 90 percent", g_r.state,
          BMS_CONTACTOR_CLOSED);
    check(g_r.main_on == 1, "main on", g_r.main_on, 1);
    check(g_r.pre_on == 0, "precharge off after close", g_r.pre_on, 0);
    check(g_r.closes == 1, "one close", g_r.closes, 1);
    check(g_r.faults == 0, "no fault", g_r.faults, 0);
}

static void test_precharge_timeout(void)
{
    printf("\nPrecharge timeout\n");

    setup();

    /* 母线只到 50%，一直不涨 */
    tick(290, 1, PACK_MV, BUS_HALF, 0);
    check(g_r.state == BMS_CONTACTOR_PRECHARGE, "still precharging at 2.9 s",
          g_r.state, BMS_CONTACTOR_PRECHARGE);
    check(g_r.faults == 0, "no fault yet", g_r.faults, 0);

    tick(20, 1, PACK_MV, BUS_HALF, 0);
    check(g_r.state == BMS_CONTACTOR_FAULT, "times out at 3 s", g_r.state,
          BMS_CONTACTOR_FAULT);
    check((g_r.faults & BMS_CF_CLOSE_FAIL) != 0, "close failure latched",
          g_r.faults & BMS_CF_CLOSE_FAIL, BMS_CF_CLOSE_FAIL);
    check(g_r.main_on == 0, "main never closed", g_r.main_on, 0);
    check(g_r.pre_on == 0, "precharge released", g_r.pre_on, 0);
    check(g_r.closes == 0, "no close event", g_r.closes, 0);
}

static void test_open_releases_immediately(void)
{
    printf("\nOpen releases immediately\n");

    setup();
    tick(1, 1, PACK_MV, 0, -1);
    tick(1, 1, PACK_MV, BUS_DONE, -1);
    check(g_r.state == BMS_CONTACTOR_CLOSED, "closed first", g_r.state, BMS_CONTACTOR_CLOSED);

    tick(1, 0, PACK_MV, BUS_DONE, -1);
    check(g_r.state == BMS_CONTACTOR_OPEN, "opens on request", g_r.state, BMS_CONTACTOR_OPEN);
    check(g_r.main_on == 0, "main off at once", g_r.main_on, 0);
}

static void test_request_drop_during_precharge(void)
{
    printf("\nRequest dropped during precharge\n");

    setup();
    tick(1, 1, PACK_MV, 0, -1);
    check(g_r.pre_on == 1, "precharging", g_r.pre_on, 1);

    tick(1, 0, PACK_MV, BUS_HALF, -1);
    check(g_r.state == BMS_CONTACTOR_OPEN, "back to open", g_r.state, BMS_CONTACTOR_OPEN);
    check(g_r.pre_on == 0, "precharge released", g_r.pre_on, 0);
    check(g_r.faults == 0, "abort is not a fault", g_r.faults, 0);
}

/* ---------------- 粘连 ---------------- */

static void test_weld_by_bus_voltage(void)
{
    printf("\nWeld detected by bus voltage\n");

    setup();

    /* 上电时母线已经是包压，且没有辅助触点可用 */
    tick(40, 1, PACK_MV, PACK_MV, -1);
    check(g_r.state == BMS_CONTACTOR_OPEN, "waits out the observation window",
          g_r.state, BMS_CONTACTOR_OPEN);
    check(g_r.main_on == 0, "never attempted to close", g_r.main_on, 0);
    check(g_r.faults == 0, "no fault inside the window", g_r.faults, 0);

    tick(15, 1, PACK_MV, PACK_MV, -1);
    check(g_r.state == BMS_CONTACTOR_FAULT, "welded after 500 ms", g_r.state,
          BMS_CONTACTOR_FAULT);
    check((g_r.faults & BMS_CF_WELD) != 0, "weld latched",
          g_r.faults & BMS_CF_WELD, BMS_CF_WELD);
    check(g_r.weld_trips == 1, "weld counted", g_r.weld_trips, 1);
    check(g_r.closes == 0, "never closed", g_r.closes, 0);
}

static void test_weld_by_aux(void)
{
    printf("\nWeld detected by auxiliary contact\n");

    setup();

    /* 命令断开，辅助触点报闭合：直接证据，消抖 300 ms 后判定 */
    tick(25, 0, PACK_MV, 0, 1);
    check(g_r.state == BMS_CONTACTOR_OPEN, "debouncing", g_r.state, BMS_CONTACTOR_OPEN);

    tick(10, 0, PACK_MV, 0, 1);
    check(g_r.state == BMS_CONTACTOR_FAULT, "aux contact decides weld",
          g_r.state, BMS_CONTACTOR_FAULT);
    check((g_r.faults & BMS_CF_WELD) != 0, "weld latched",
          g_r.faults & BMS_CF_WELD, BMS_CF_WELD);
}

static void test_external_bus_is_not_weld(void)
{
    printf("\nExternally energised bus is not a weld\n");

    setup();

    /*
     * 母线带电但辅助触点报断开：说明主触点没闭合，母线是外部带进来的。
     * 这种情况不能判粘连，否则并机运行的系统永远合不上闸。
     */
    tick(1, 1, PACK_MV, PACK_MV, 0);
    check(g_r.state == BMS_CONTACTOR_PRECHARGE, "proceeds to precharge",
          g_r.state, BMS_CONTACTOR_PRECHARGE);
    check(g_r.faults == 0, "no weld fault", g_r.faults, 0);

    tick(2, 1, PACK_MV, PACK_MV, 0);
    check(g_r.state == BMS_CONTACTOR_CLOSED, "closes onto a live bus", g_r.state,
          BMS_CONTACTOR_CLOSED);
    check(g_r.closes == 1, "one close", g_r.closes, 1);
}

static void test_low_pack_skips_weld_check(void)
{
    printf("\nLow pack voltage skips the weld check\n");

    setup();

    /* 15 V 的包，母线也是 15 V：低压下母线噪声占比大，不判粘连 */
    tick(1, 1, 15000, 15000, -1);
    check(g_r.state == BMS_CONTACTOR_PRECHARGE, "goes to precharge", g_r.state,
          BMS_CONTACTOR_PRECHARGE);

    /* 母线已经等于包压，预充下一拍就完成，全程不该出现粘连判定 */
    tick(200, 1, 15000, 15000, -1);
    check(g_r.faults == 0, "no weld at low voltage", g_r.faults, 0);
    check(g_r.state == BMS_CONTACTOR_CLOSED, "closes normally", g_r.state,
          BMS_CONTACTOR_CLOSED);
}

/* ---------------- 合闸失败 ---------------- */

static void test_close_fail_by_aux(void)
{
    printf("\nMain contactor fails to close\n");

    setup();

    /* 正常合闸到 CLOSED，但辅助触点一直报断开 */
    tick(1, 1, PACK_MV, 0, 0);
    tick(1, 1, PACK_MV, BUS_DONE, 0);
    check(g_r.state == BMS_CONTACTOR_CLOSED, "commanded closed", g_r.state,
          BMS_CONTACTOR_CLOSED);

    tick(25, 1, PACK_MV, BUS_DONE, 0);
    check(g_r.faults == 0, "debouncing aux", g_r.faults, 0);

    tick(10, 1, PACK_MV, BUS_DONE, 0);
    check(g_r.state == BMS_CONTACTOR_FAULT, "aux never closes -> fault",
          g_r.state, BMS_CONTACTOR_FAULT);
    check((g_r.faults & BMS_CF_CLOSE_FAIL) != 0, "close failure latched",
          g_r.faults & BMS_CF_CLOSE_FAIL, BMS_CF_CLOSE_FAIL);
    check(g_r.main_on == 0, "coil released", g_r.main_on, 0);
}

static void test_no_bus_sensor_is_not_silently_closed(void)
{
    printf("\nNo bus measurement is not silently closed\n");

    bms_contactor_cfg_t cfg;

    bms_contactor_default_cfg(&cfg);
    cfg.blind_precharge_ms = 0;      /* 默认就不给盲预充 */
    bms_contactor_init(&g_r, &cfg);

    /* 没有母线电压，也没有辅助触点：一路走到超时 */
    tick(310, 1, PACK_MV, 0, -1);

    check(g_r.state == BMS_CONTACTOR_FAULT, "refuses to close blind", g_r.state,
          BMS_CONTACTOR_FAULT);
    check(g_r.closes == 0, "never closed", g_r.closes, 0);
    check((g_r.faults & BMS_CF_CLOSE_FAIL) != 0, "reported as close failure",
          g_r.faults & BMS_CF_CLOSE_FAIL, BMS_CF_CLOSE_FAIL);
}

static void test_blind_precharge_when_configured(void)
{
    printf("\nBlind precharge when explicitly configured\n");

    bms_contactor_cfg_t cfg;

    bms_contactor_default_cfg(&cfg);
    cfg.blind_precharge_ms = 800;
    bms_contactor_init(&g_r, &cfg);

    tick(79, 1, PACK_MV, 0, -1);
    check(g_r.state == BMS_CONTACTOR_PRECHARGE, "waits the configured time",
          g_r.state, BMS_CONTACTOR_PRECHARGE);

    tick(2, 1, PACK_MV, 0, -1);
    check(g_r.state == BMS_CONTACTOR_CLOSED, "closes after 800 ms", g_r.state,
          BMS_CONTACTOR_CLOSED);
    check(g_r.main_on == 1, "main on", g_r.main_on, 1);
}

/* ---------------- 故障清除 ---------------- */

static void test_clear_requires_low_bus(void)
{
    printf("\nClearing a fault requires a collapsed bus\n");

    setup();
    tick(60, 1, PACK_MV, PACK_MV, -1);
    check(g_r.state == BMS_CONTACTOR_FAULT, "in fault", g_r.state, BMS_CONTACTOR_FAULT);

    /* 母线仍然带电：不许清 */
    check(bms_contactor_clear_fault(&g_r, PACK_MV, PACK_MV) == -1,
          "refuses while bus is live", 0, 0);
    check(g_r.state == BMS_CONTACTOR_FAULT, "still latched", g_r.state, BMS_CONTACTOR_FAULT);

    /* 没有测量值：同样不许清 */
    check(bms_contactor_clear_fault(&g_r, PACK_MV, 0) == -1,
          "refuses without measurement", 0, 0);

    /* 母线降下来：允许清 */
    check(bms_contactor_clear_fault(&g_r, PACK_MV, 1000) == 0,
          "clears once the bus is down", 0, 0);
    check(g_r.state == BMS_CONTACTOR_OPEN, "back to open", g_r.state, BMS_CONTACTOR_OPEN);
    check(g_r.faults == 0, "faults cleared", g_r.faults, 0);

    /* 清除之后可以正常合闸 */
    tick(1, 1, PACK_MV, 0, 0);
    tick(1, 1, PACK_MV, BUS_DONE, 0);
    check(g_r.state == BMS_CONTACTOR_CLOSED, "closes after recovery", g_r.state,
          BMS_CONTACTOR_CLOSED);
}

static void test_state_names(void)
{
    printf("\nState names\n");

    check(strcmp(bms_contactor_state_name(BMS_CONTACTOR_OPEN), "OPEN") == 0, "open", 0, 0);
    check(strcmp(bms_contactor_state_name(BMS_CONTACTOR_PRECHARGE), "PRE") == 0, "pre", 0, 0);
    check(strcmp(bms_contactor_state_name(BMS_CONTACTOR_CLOSED), "CLOSED") == 0, "closed", 0, 0);
    check(strcmp(bms_contactor_state_name(BMS_CONTACTOR_FAULT), "FAULT") == 0, "fault", 0, 0);
}


/* ---------------- 断开后的母线残余 ---------------- */

static void test_discharge_grace(void)
{
    printf("\nDischarge grace period\n");

    setup();

    /* 无辅助触点：正常合闸一次，然后断开，母线还带着残余电荷 */
    tick(1, 1, PACK_MV, 0, -1);
    tick(1, 1, PACK_MV, BUS_DONE, -1);
    check(g_r.closes == 1, "closed once", g_r.closes, 1);

    tick(1, 0, PACK_MV, BUS_DONE, -1);
    check(g_r.state == BMS_CONTACTOR_OPEN, "opened", g_r.state, BMS_CONTACTOR_OPEN);

    /* 宽限期内母线还高：不能判粘连，否则每次正常断闸都会误报 */
    tick(90, 0, PACK_MV, BUS_DONE, -1);
    check(g_r.faults == 0, "no weld during the grace window", g_r.faults, 0);

    /* 母线放电到阈值以下：继续保持正常 */
    tick(50, 0, PACK_MV, 30000, -1);
    check(g_r.faults == 0, "no weld after discharge", g_r.faults, 0);
}

static void test_weld_after_discharge_window(void)
{
    printf("\nWeld confirmed after the discharge window\n");

    setup();

    tick(1, 1, PACK_MV, 0, -1);
    tick(1, 1, PACK_MV, BUS_DONE, -1);
    tick(1, 0, PACK_MV, BUS_DONE, -1);

    /* 宽限期走完仍在包压：开始累计粘连时间 */
    tick(100, 0, PACK_MV, PACK_MV, -1);
    check(g_r.faults == 0, "still inside the observation window", g_r.faults, 0);

    tick(60, 0, PACK_MV, PACK_MV, -1);
    check(g_r.state == BMS_CONTACTOR_FAULT, "welded once the window passes",
          g_r.state, BMS_CONTACTOR_FAULT);
    check((g_r.faults & BMS_CF_WELD) != 0, "weld latched",
          g_r.faults & BMS_CF_WELD, BMS_CF_WELD);
    check(g_r.main_on == 0, "coil stays off", g_r.main_on, 0);
}

static void test_aux_exonerates_live_bus_after_open(void)
{
    printf("\nAux contact exonerates a live bus after opening\n");

    setup();

    /* 有辅助触点：合闸、断开，母线因外部带电仍高，但辅助触点报断开 */
    tick(1, 1, PACK_MV, 0, 0);
    tick(1, 1, PACK_MV, BUS_DONE, 0);
    tick(1, 0, PACK_MV, BUS_DONE, 0);

    tick(300, 0, PACK_MV, PACK_MV, 0);
    check(g_r.faults == 0, "aux open means no weld", g_r.faults, 0);
    check(g_r.state == BMS_CONTACTOR_OPEN, "stays open", g_r.state,
          BMS_CONTACTOR_OPEN);
}

int main(void)
{
    printf("=== bms_contactor_test ===\n");

    test_boot_is_open();
    test_precharge_then_close();
    test_precharge_timeout();
    test_open_releases_immediately();
    test_request_drop_during_precharge();
    test_weld_by_bus_voltage();
    test_weld_by_aux();
    test_external_bus_is_not_weld();
    test_low_pack_skips_weld_check();
    test_close_fail_by_aux();
    test_no_bus_sensor_is_not_silently_closed();
    test_blind_precharge_when_configured();
    test_discharge_grace();
    test_weld_after_discharge_window();
    test_aux_exonerates_live_bus_after_open();
    test_clear_requires_low_bus();
    test_state_names();

    printf("\nResult: %d checks, %d failed\n", g_total, g_fail);
    return g_fail == 0 ? 0 : 1;
}
