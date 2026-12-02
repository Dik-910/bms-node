/*
 * bms_balance_test.c —— 被动均衡策略
 *
 * 重点不在「谁该均衡」，而在三条约束：
 *   1. 回差：均衡会拉低电压，没有回差就会在阈值边缘反复开关
 *   2. 相邻两节不能同时开：BQ769x0 相邻单体共用采样引脚，同开会短接
 *   3. 有电流、温度越界时不做：此刻的压差里混着内阻差，均衡没有意义
 */
#include <stdio.h>
#include <string.h>

#include "bms_balance.h"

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

static bms_balance_t g_b;

static void setup(void)
{
    bms_balance_cfg_t cfg;

    bms_balance_default_cfg(&cfg);
    bms_balance_init(&g_b, &cfg);
}

static uint16_t step(const uint16_t *mv, uint8_t n, int32_t ma, int16_t dc)
{
    return bms_balance_step(&g_b, mv, n, ma, dc, 1000);
}

static void test_no_gap(void)
{
    uint16_t v[3] = { 3300, 3310, 3305 };

    printf("\nNo balancing when the spread is small\n");
    setup();

    /* 最大压差 10 mV，低于 30 mV 的起点 */
    check(step(v, 3, 0, 250) == 0, "mask stays empty", 0, 0);
    check(g_b.active_ms == 0, "no active time", g_b.active_ms, 0);
}

static void test_start_threshold(void)
{
    uint16_t v[3] = { 3300, 3335, 3300 };

    printf("\nStarts at the configured gap\n");
    setup();

    /* 35 mV >= 30 mV，第 2 节（bit1）开始均衡 */
    check(step(v, 3, 0, 250) == 0x02, "middle cell balanced", 0x02, 0x02);
    check(g_b.active_ms == 1000, "active time accumulates", g_b.active_ms, 1000);
}

static void test_hysteresis(void)
{
    uint16_t hi[3] = { 3300, 3340, 3300 };   /* 40 mV */
    uint16_t mid[3] = { 3300, 3320, 3300 };  /* 20 mV */
    uint16_t low[3] = { 3300, 3310, 3300 };  /* 10 mV */

    printf("\nHysteresis keeps it from chattering\n");
    setup();

    check(step(hi, 3, 0, 250) == 0x02, "starts at 40 mV", 0x02, 0x02);

    /*
     * 均衡把压差拉到 20 mV：低于 30 mV 的起点，但仍高于 15 mV 的停止点，
     * 所以继续 —— 否则会「开-关-开-关」地抖。
     */
    check(step(mid, 3, 0, 250) == 0x02, "keeps going at 20 mV", 0x02, 0x02);

    /* 掉到 10 mV 才停 */
    check(step(low, 3, 0, 250) == 0x00, "stops below 15 mV", 0, 0);
}

static void test_adjacent_conflict(void)
{
    uint16_t same[4] = { 3300, 3340, 3340, 3300 };
    uint16_t diff[3] = { 3300, 3340, 3360 };

    printf("\nAdjacent cells never share a mask\n");
    setup();

    /* 两节压差相同，只能选一节；排序稳定，选下标小的 */
    check(step(same, 4, 0, 250) == 0x02, "one of two adjacent", 0x02, 0x02);

    setup();
    /* 压差大的优先：第 3 节 60 mV 胜过第 2 节 40 mV */
    check(step(diff, 3, 0, 250) == 0x04, "larger gap wins", 0x04, 0x04);

    /* 任何情况下都不允许出现相邻位 */
    {
        uint16_t all_high[6] = { 3300, 3350, 3350, 3350, 3350, 3350 };
        uint16_t m = step(all_high, 6, 0, 250);

        check((m & (uint16_t)(m << 1)) == 0, "no adjacent bits", m, 0);
    }
}

static void test_gating(void)
{
    uint16_t v[3] = { 3300, 3350, 3300 };

    printf("\nGating by current and temperature\n");
    setup();

    check(step(v, 3, 2000, 250) == 0, "2 A load disables balancing", 0, 0);

    setup();
    check(step(v, 3, 0, 0) == 0, "0 C disables balancing", 0, 0);

    setup();
    check(step(v, 3, 0, 500) == 0, "50 C disables balancing", 0, 0);

    /* 小电流仍允许：静置判定阈值是 0.5 A */
    setup();
    check(step(v, 3, 300, 250) == 0x02, "300 mA still allowed", 0x02, 0x02);
}

static void test_multiple_cells(void)
{
    uint16_t v[13];
    uint16_t m;

    printf("\nMultiple non-adjacent cells\n");

    setup();
    for (int i = 0; i < 13; i++)
        v[i] = (i % 2 == 1) ? 3360 : 3300;   /* 奇数节高 60 mV */

    m = step(v, 13, 0, 250);

    /* 期望 1,3,5,7,9,11 全部；偶数节是基准 */
    check(m == 0x0AAA, "alternating cells balanced", m, 0x0AAA);
    check((m & (uint16_t)(m << 1)) == 0, "still no adjacent bits", m, 0);

    /* 掩码不能越过串数：13 节只允许 bit0..12 */
    check((m & 0xE000u) == 0, "no bits beyond the pack", m, 0);
}

static void test_empty(void)
{
    uint16_t v[1] = { 3300 };

    printf("\nDegenerate inputs\n");
    setup();

    check(step(v, 0, 0, 250) == 0, "zero cells", 0, 0);
    check(bms_balance_step(0, v, 1, 0, 250, 100) == 0, "null state", 0, 0);
    check(bms_balance_step(&g_b, 0, 1, 0, 250, 100) == 0, "null cells", 0, 0);

    /* 单节没有可比对象，永远不均衡 */
    setup();
    check(step(v, 1, 0, 250) == 0, "single cell never balances", 0, 0);
}

int main(void)
{
    printf("=== bms_balance_test ===\n");

    test_no_gap();
    test_start_threshold();
    test_hysteresis();
    test_adjacent_conflict();
    test_gating();
    test_multiple_cells();
    test_empty();

    printf("\nResult: %d checks, %d failed\n", g_total, g_fail);
    return g_fail == 0 ? 0 : 1;
}
