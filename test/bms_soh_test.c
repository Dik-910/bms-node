/*
 * bms_soh_test.c —— 吞吐量与容量学习
 *
 * 测试把 bms_soc 和 bms_soh 串成真实主循环的样子跑：
 * 每一步先推 SOC，再用「corrections 计数有没有变」判断刚才是不是 OCV 锚点，
 * 然后把 SOC 与锚点标志交给 SOH。
 *
 * 核心想验证的是一件事：容量学习之所以成立，靠的是**端点由电压独立确定**。
 * 没有锚点、或者锚点来自积分本身，算出来的永远是标称值——看起来收敛，
 * 实际什么也没测到。用例 no_anchor_never_learns 就是钉这一点的。
 */
#include <stdio.h>
#include <string.h>

#include "bms_soh.h"
#include "bms_soc.h"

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

/* 13 串，单节 mV */
#define PACK(cell_mv) (13u * (cell_mv))

/* 3200 mV -> SOC 100‰，3350 mV -> 900‰ */
#define PACK_LOW   PACK(3200u)
#define PACK_HIGH  PACK(3350u)

typedef struct
{
    bms_soc_t soc;
    bms_soh_t soh;
} rig_t;

static void rig_init(rig_t *r, uint32_t q_rated_mah)
{
    bms_soc_cfg_t cfg;

    bms_soc_default_cfg(&cfg);

    bms_soc_init(&r->soc, &cfg, q_rated_mah, 13, 500);
    bms_soh_init(&r->soh, q_rated_mah);
}

/* 推进 n 步，每一步把「刚刚发生了 OCV 修正」告诉 SOH */
static void rig_run(rig_t *r, int32_t ma, uint32_t pack_mv,
                    int16_t temp_dc, uint32_t dt_ms, int n)
{
    for (int i = 0; i < n; i++)
    {
        uint32_t before = r->soc.corrections;

        bms_soc_step(&r->soc, ma, pack_mv, temp_dc, dt_ms);
        bms_soh_step(&r->soh, ma, bms_soc_get(&r->soc),
                     r->soc.corrections != before, dt_ms);
    }
}

static void test_init(void)
{
    bms_soh_t s;

    printf("\nInitial state\n");

    bms_soh_init(&s, 100000);

    check(bms_soh_get(&s) == 1000, "unknown SOH reports full", bms_soh_get(&s), 1000);
    check(s.q_est_mah == 0, "no capacity learned yet", s.q_est_mah, 0);
    check(bms_soh_efc_milli(&s) == 0, "no cycles yet", bms_soh_efc_milli(&s), 0);
}

/*
 * 吞吐量与充放电方向无关：充 50 Ah 再放 50 Ah 就是 1 个等效循环。
 */
static void test_throughput(void)
{
    rig_t r;

    printf("\nThroughput and equivalent full cycles\n");

    rig_init(&r, 100000);

    rig_run(&r, 10000, PACK(3300), 250, 1000, 18000);    /* 10 A × 5 h = +50 Ah */
    rig_run(&r, -10000, PACK(3300), 250, 1000, 18000);   /* -50 Ah */

    check(bms_soh_efc_milli(&r.soh) == 1000, "100 Ah on 100 Ah = 1.0 cycle",
          bms_soh_efc_milli(&r.soh), 1000);
    check(bms_soh_throughput_mah(&r.soh) == 100000, "throughput in mAh",
          bms_soh_throughput_mah(&r.soh), 100000);

    /* 全程没有静置，一个锚点都没有，因此不该学到任何东西 */
    check(r.soh.learns == 0, "no learning without anchors", r.soh.learns, 0);
    check(bms_soh_get(&r.soh) == 1000, "SOH stays unknown", bms_soh_get(&r.soh), 1000);
}

/*
 * 主用例：一组实际只有 90 Ah 的电芯，固件按 100 Ah 标称在算。
 *
 * 从 SOC 100‰ 充到 900‰（跨度 800‰），实际只充进去 72 Ah，
 * 于是反推容量 = 72 / 0.8 = 90 Ah，SOH = 900‰。
 *
 * 注意这里两个端点的 SOC 都来自电压（3200 mV / 3350 mV），
 * 与积分路径无关，所以这个除法是有意义的。
 */
static void test_learn_smaller_pack(void)
{
    rig_t r;

    printf("\nCapacity learning: 90 Ah pack rated as 100 Ah\n");

    rig_init(&r, 100000);

    /* 静置到 OCV 修正，SOC 定为 100‰ */
    rig_run(&r, 0, PACK_LOW, 250, 10000, 31);
    check(r.soc.corrections == 1, "anchored at low end", r.soc.corrections, 1);
    check(bms_soc_get(&r.soc) == 100, "soc pinned to 100", bms_soc_get(&r.soc), 100);

    /* 充 72 Ah，中间一直有电流，不会触发修正 */
    rig_run(&r, 10000, PACK(3300), 250, 1000, 25920);    /* 7.2 h × 10 A = 72 Ah */
    check(r.soc.corrections == 1, "no correction while charging",
          r.soc.corrections, 1);

    /* 静置到第二次修正，SOC 定为 900‰ */
    rig_run(&r, 0, PACK_HIGH, 250, 10000, 31);
    check(r.soc.corrections == 2, "anchored at high end", r.soc.corrections, 2);
    check(bms_soc_get(&r.soc) == 900, "soc pinned to 900", bms_soc_get(&r.soc), 900);

    check(r.soh.learns == 1, "one learning event", r.soh.learns, 1);
    check(r.soh.q_est_mah == 90000, "capacity estimated as 90 Ah",
          r.soh.q_est_mah, 90000);
    check(bms_soh_get(&r.soh) == 900, "SOH 900 permille", bms_soh_get(&r.soh), 900);
    check(r.soh.last_span == 800, "span recorded", r.soh.last_span, 800);
}

/*
 * 第二次学习要按跨度加权，不能一步跳到新值。
 * 上一次估出 90 Ah，这次测到 100 Ah、跨度 800‰ → 权重 400‰ → 94000。
 */
static void test_learning_smoothing(void)
{
    rig_t r;

    printf("\nSecond learning is smoothed\n");

    rig_init(&r, 100000);

    rig_run(&r, 0, PACK_LOW, 250, 10000, 31);
    rig_run(&r, 10000, PACK(3300), 250, 1000, 25920);    /* 72 Ah */
    rig_run(&r, 0, PACK_HIGH, 250, 10000, 31);
    check(r.soh.q_est_mah == 90000, "first estimate 90 Ah", r.soh.q_est_mah, 90000);

    /* 从 900‰ 放到 100‰，放掉 80 Ah */
    rig_run(&r, -10000, PACK(3300), 250, 1000, 28800);
    rig_run(&r, 0, PACK_LOW, 250, 10000, 31);

    check(r.soh.learns == 2, "second learning event", r.soh.learns, 2);
    check(r.soh.q_est_mah == 94000, "smoothed to 94 Ah", r.soh.q_est_mah, 94000);
    check(bms_soh_get(&r.soh) == 940, "SOH 940 permille", bms_soh_get(&r.soh), 940);
}

/*
 * 没有 OCV 锚点，只靠积分跑再久也学不到东西。
 * 这一条是整个模块的立论：容量学习必须有一个独立于积分的端点。
 */
static void test_no_anchor_never_learns(void)
{
    rig_t r;

    printf("\nNo anchor, no learning\n");

    rig_init(&r, 100000);

    /* 连续充放电 10 小时，其间没有静置 */
    rig_run(&r, 10000, PACK(3300), 250, 1000, 18000);
    rig_run(&r, -10000, PACK(3300), 250, 1000, 18000);

    check(r.soh.learns == 0, "nothing learned", r.soh.learns, 0);
    check(r.soh.q_est_mah == 0, "capacity still unknown", r.soh.q_est_mah, 0);
    check(bms_soh_get(&r.soh) == 1000, "SOH reports full", bms_soh_get(&r.soh), 1000);

    /* 但吞吐量是照常统计的 */
    check(bms_soh_efc_milli(&r.soh) == 1000, "cycles still counted",
          bms_soh_efc_milli(&r.soh), 1000);
}

/*
 * 离谱的测量必须丢弃：充了 200 Ah 而 SOC 只涨 800‰，反推 250 Ah，
 * 超出标称的 1.5 倍。这种情况更可能是电流采样或 SOC 端点出了问题，
 * 采信它会让后面所有估算都跟着错。
 */
static void test_reject_implausible(void)
{
    rig_t r;

    printf("\nImplausible measurement is rejected\n");

    rig_init(&r, 100000);

    rig_run(&r, 0, PACK_LOW, 250, 10000, 31);
    rig_run(&r, 10000, PACK(3300), 250, 1000, 72000);    /* 200 Ah */
    rig_run(&r, 0, PACK_HIGH, 250, 10000, 31);

    check(r.soh.learns == 0, "no learning accepted", r.soh.learns, 0);
    check(r.soh.q_est_mah == 0, "estimate untouched", r.soh.q_est_mah, 0);
}

/*
 * 跨度不足不学：从 100‰ 只充到 400‰，两端锚点误差占比太大。
 */
static void test_short_span_ignored(void)
{
    rig_t r;

    printf("\nShort span is ignored\n");

    rig_init(&r, 100000);

    rig_run(&r, 0, PACK_LOW, 250, 10000, 31);          /* SOC 100 */
    rig_run(&r, 0, PACK(3250), 250, 10000, 400);       /* 再静置到 SOC 300 */
    rig_run(&r, 10000, PACK(3300), 250, 1000, 7200);   /* 20 Ah */
    rig_run(&r, 0, PACK(3300), 250, 10000, 31);        /* SOC 500 */

    /* 100 -> 500 只有 400‰，低于 500‰ 的门槛 */
    check(r.soh.learns == 0, "span too small to learn", r.soh.learns, 0);
}

static void test_export_import(void)
{
    bms_soh_t a;
    bms_soh_t b;
    bms_soh_state_t st;

    printf("\nExport and import\n");

    bms_soh_init(&a, 100000);
    a.q_est_mah = 92000;
    a.through_ma_ms = 3600000LL * 45000;

    check(bms_soh_export(&a, &st) == 0, "export ok", 0, 0);

    bms_soh_init(&b, 100000);
    check(bms_soh_import(&b, &st) == 0, "import ok", 0, 0);
    check(bms_soh_get(&b) == 920, "SOH restored", bms_soh_get(&b), 920);
    check(bms_soh_throughput_mah(&b) == 45000, "throughput restored",
          bms_soh_throughput_mah(&b), 45000);

    /* 越界容量整份拒绝，标称值保持不变 */
    st.q_est_mah = 5000;
    bms_soh_init(&b, 100000);
    check(bms_soh_import(&b, &st) == -1, "implausible stored capacity rejected", -1, -1);
    check(bms_soh_get(&b) == 1000, "falls back to full", bms_soh_get(&b), 1000);
}


/*
 * 容量回流判定：学习次数够 + 差异超过 2% 才更新 SOC。
 * 每次更新都会把积分电荷清零，轻微差异不值得付这个代价。
 */
static void test_pending_capacity(void)
{
    bms_soh_t s;
    uint32_t q = 0;

    printf("\nCapacity feedback decision\n");

    bms_soh_init(&s, 100000);

    check(bms_soh_pending_capacity(&s, 100000, &q) == 0, "nothing learned yet", 0, 0);

    /* 只学过一次：误差最大，不回流 */
    s.q_est_mah = 90000;
    s.learns = 1;
    check(bms_soh_pending_capacity(&s, 100000, &q) == 0, "one learn is not enough", 0, 0);

    /* 学过两次，但只差 1%：低于门槛 */
    s.learns = 2;
    s.q_est_mah = 99000;
    check(bms_soh_pending_capacity(&s, 100000, &q) == 0, "1 percent is below threshold", 0, 0);

    /* 差 5%：回流 */
    s.q_est_mah = 95000;
    check(bms_soh_pending_capacity(&s, 100000, &q) == 1, "5 percent triggers update", 0, 0);
    check(q == 95000, "proposed capacity", q, 95000);

    /* 已经在用这个值：不重复更新 */
    check(bms_soh_pending_capacity(&s, 95000, &q) == 0, "already applied", 0, 0);
}

int main(void)
{
    printf("=== bms_soh_test ===\n");

    test_init();
    test_throughput();
    test_learn_smaller_pack();
    test_learning_smoothing();
    test_no_anchor_never_learns();
    test_reject_implausible();
    test_short_span_ignored();
    test_export_import();
    test_pending_capacity();

    printf("\nResult: %d checks, %d failed\n", g_total, g_fail);
    return g_fail == 0 ? 0 : 1;
}
