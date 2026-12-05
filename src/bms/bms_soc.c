/*
 * bms_soc.c —— SOC 估算实现
 */
#include "bms_soc.h"

#include <string.h>

/*
 * LiFePO4 单节 OCV-SOC 表（25℃）。
 *
 * 选磷酸铁锂而不是三元：储能场景主流是 LFP。
 *
 * 注意这张表的**平台期问题**：3.25V~3.32V 覆盖了 30%~70% 的容量，
 * 电压变化只有 70mV —— 采样精度 ±5mV 就意味着 ±4% 的 SOC 误差。
 * 所以 OCV 修正只在静置足够久时才可信，而且低温下这张表更平，
 * 修正价值更低（见 docs/design.md 的「局限与边界」）。
 */
typedef struct
{
    uint16_t mv;
    uint16_t permille;
} ocv_point_t;

static const ocv_point_t g_ocv[] =
{
    {3000,    0},
    {3200,  100},
    {3250,  300},
    {3300,  500},
    {3320,  700},
    {3350,  900},
    {3400, 1000},
};

#define OCV_POINTS (sizeof(g_ocv) / sizeof(g_ocv[0]))

int32_t bms_ocv_lookup(uint32_t cell_mv)
{
    /*
     * 超出表范围不能钳位，必须返回 -1（不可信）。
     *
     * 这是演示中发现的真问题：过压保护后回落到 3423mV，
     * 高于表的顶端 3400mV。如果钳位成 100%，OCV 修正会把 SOC 直接拉到满值 ——
     * 而物理上此时电池只是刚脱离充电，端电压还带着表面电荷，根本不是静置 OCV。
     *
     * 留一点容差（下限 200mV、上限 20mV，约 4 个采样 LSB）给误差，
     * 但明显超出就是「这个电压不能用来估 SOC」。
     */
    if (cell_mv <= g_ocv[0].mv)
        return (cell_mv + 200u < g_ocv[0].mv) ? -1 : g_ocv[0].permille;

    if (cell_mv >= g_ocv[OCV_POINTS - 1].mv)
        return (cell_mv > g_ocv[OCV_POINTS - 1].mv + 20u) ? -1 : g_ocv[OCV_POINTS - 1].permille;

    for (size_t i = 1; i < OCV_POINTS; i++)
    {
        if (cell_mv > g_ocv[i].mv)
            continue;

        {
            uint32_t lo_mv = g_ocv[i - 1].mv;
            uint32_t hi_mv = g_ocv[i].mv;
            int32_t  lo_soc = g_ocv[i - 1].permille;
            int32_t  hi_soc = g_ocv[i].permille;

            /* 线性插值：soc = lo + (mv − lo_mv)·(hi_soc − lo_soc)/(hi_mv − lo_mv) */
            return lo_soc + (int32_t)((cell_mv - lo_mv) * (uint32_t)(hi_soc - lo_soc) /
                                      (hi_mv - lo_mv));
        }
    }

    return g_ocv[OCV_POINTS - 1].permille;
}

/* ---------------- 温度特性 ---------------- */

/*
 * 磷酸铁锂的温度特性，两条曲线都是千分比。
 *
 * 这两张表是**材料特性近似值**，不是实测标定 —— 与 OCV 表同级别的工程假设。
 * 真实项目里它们来自电芯厂的规格书或自建的 HPPC 测试数据；
 * 这里给出的形状是业界共识（低温容量衰减比效率衰减更陡），数值量级有据。
 */
typedef struct
{
    int16_t  dc;        /* 0.1 ℃ */
    uint16_t permille;
} temp_point_t;

/* 可用容量系数：-20℃ 约剩 70%，这是 LFP 的典型值 */
static const temp_point_t g_cap_derate[] =
{
    {-300,  650},
    {-200,  700},
    {-100,  820},
    {   0,  930},
    { 100,  970},
    { 250, 1000},
};

/* 充电库仑效率：低温副反应增多，充进去的电荷有一部分不变成电量 */
static const temp_point_t g_chg_eff[] =
{
    {-300,  820},
    {-200,  850},
    {-100,  900},
    {   0,  950},
    { 100,  980},
    { 250, 1000},
};

#define TEMP_POINTS(t) ((int)(sizeof(t) / sizeof((t)[0])))

/* 在温度曲线上线性插值，超出两端按端点饱和 */
static uint16_t curve_lookup(const temp_point_t *pts, int n, int16_t dc)
{
    if (dc <= pts[0].dc)
        return pts[0].permille;

    if (dc >= pts[n - 1].dc)
        return pts[n - 1].permille;

    for (int i = 1; i < n; i++)
    {
        if (dc > pts[i].dc)
            continue;

        {
            int32_t span_dc = (int32_t)pts[i].dc - pts[i - 1].dc;
            int32_t span_p  = (int32_t)pts[i].permille - pts[i - 1].permille;

            return (uint16_t)(pts[i - 1].permille +
                              ((int32_t)dc - pts[i - 1].dc) * span_p / span_dc);
        }
    }

    return pts[n - 1].permille;
}

/*
 * 电荷权重，Q10 定点（1024 = 1.0）。
 *
 *   w = η(T) / k(T)
 *
 * 放电时 η 取 1：放电不存在「充进去的电荷有一部分被副反应吃掉」这回事，
 * 只是可用容量变少，那一半已经由 k(T) 表达。
 *
 * 用 Q10 而不是千分比，是为了让常温下权重恰好等于 1024，
 * 加权运算退化成一次右移，不会给常温工况引入任何舍入误差。
 */
static uint16_t charge_weight_q10(int16_t temp_dc, int32_t current_ma)
{
    uint32_t cap = curve_lookup(g_cap_derate, TEMP_POINTS(g_cap_derate), temp_dc);
    uint32_t eta = (current_ma > 0)
                   ? curve_lookup(g_chg_eff, TEMP_POINTS(g_chg_eff), temp_dc)
                   : 1000u;

    if (cap == 0)
        cap = 1000u;

    return (uint16_t)((eta * 1024u + cap / 2u) / cap);
}

void bms_soc_default_cfg(bms_soc_cfg_t *cfg)
{
    if (cfg == 0)
        return;

    cfg->rest_current_ma = 100;          /* 0.1 A */
    cfg->rest_time_ms    = 300000u;      /* 5 分钟 */
    cfg->min_interval_ms = 600000u;      /* 10 分钟 */
    cfg->temp_min_dc     = 0;            /* 0℃ */
    cfg->temp_max_dc     = 450;          /* 45℃ */

    cfg->cold_dc         = 100;          /* 10℃ 以下按低温对待 */
    cfg->cold_rest_scale = 3;            /* 静置时间要求 ×3 */
}

void bms_soc_init(bms_soc_t *s, const bms_soc_cfg_t *cfg,
                  uint32_t q_mah, uint8_t cells, int32_t soc0_permille)
{
    if (s == 0)
        return;

    memset(s, 0, sizeof(*s));

    if (cfg != 0)
        s->cfg = *cfg;
    else
        bms_soc_default_cfg(&s->cfg);

    s->q_mah = (q_mah != 0) ? q_mah : 100000u;
    s->cells = (cells != 0) ? cells : 1;

    if (soc0_permille < 0)
        soc0_permille = 0;
    if (soc0_permille > BMS_SOC_MAX_PERMILLE)
        soc0_permille = BMS_SOC_MAX_PERMILLE;

    s->soc0_permille = soc0_permille;

    /*
     * 开机时把「距上次修正」设为已满足最小间隔，
     * 这样只要静置够久就能立刻修正一次 —— 上电时电池通常正处在静置状态，
     * 这是拿到可信基准的最好时机。错过它，要再等到下次停机。
     */
    s->since_fix_ms = s->cfg.min_interval_ms;
}

static int32_t soc_compute(const bms_soc_t *s)
{
    /*
     * soc = soc0 + charge_ma_ms · 1000 / (3600000 · q_mah)
     *
     * 3600000 = 每小时毫秒数，用来把 mA·ms 换成 mAh；
     * 乘 1000 是换成千分比。分子用 int64：满载 100Ah 时约 3.6e12，
     * 32 位放不下。
     */
    int64_t denom = 3600000LL * (int64_t)s->q_mah;
    int64_t delta = (s->charge_ma_ms * 1000LL) / denom;
    int64_t soc = (int64_t)s->soc0_permille + delta;

    if (soc < 0)
        soc = 0;
    if (soc > BMS_SOC_MAX_PERMILLE)
        soc = BMS_SOC_MAX_PERMILLE;

    return (int32_t)soc;
}

void bms_soc_step(bms_soc_t *s, int32_t current_ma, uint32_t pack_mv,
                  int16_t temp_dc, uint32_t dt_ms)
{
    int32_t  abs_i;
    uint32_t need_rest;

    if (s == 0 || dt_ms == 0)
        return;

    /*
     * 1. 安时积分：充电为正，SOC 增加。
     *
     * 温度通过权重进入，分母 Q 不动。常温下 weight 恰为 1024，
     * 走的是移位而不是除法，与没有温度修正时的结果逐位一致。
     */
    {
        int64_t delta = (int64_t)current_ma * (int64_t)dt_ms;
        uint16_t w = charge_weight_q10(temp_dc, current_ma);

        if (w != 1024u)
        {
            int64_t scaled = delta * (int64_t)w;

            /* 四舍五入到最近整数；负数要按绝对值处理，否则会朝 -∞ 偏 */
            if (scaled >= 0)
                delta = (scaled + 512) >> 10;
            else
                delta = -((-scaled + 512) >> 10);
        }

        s->charge_ma_ms += delta;
    }

    /* 2. 静置计时 */
    abs_i = (current_ma < 0) ? -current_ma : current_ma;
    if (abs_i <= s->cfg.rest_current_ma)
    {
        if (s->rest_ms < 0xFFFFFFFFu - dt_ms)
            s->rest_ms += dt_ms;
    }
    else
    {
        s->rest_ms = 0;
    }

    if (s->since_fix_ms < 0xFFFFFFFFu - dt_ms)
        s->since_fix_ms += dt_ms;

    /*
     * 低温下极化消退慢，按常温门槛判会拿到还带极化的端电压。
     * 温度回升时要求自动恢复常温值 —— 这里用当前温度算，不做记忆。
     */
    need_rest = s->cfg.rest_time_ms;
    if (temp_dc <= s->cfg.cold_dc && s->cfg.cold_rest_scale > 1u)
    {
        uint32_t scaled = need_rest * s->cfg.cold_rest_scale;

        need_rest = (scaled / s->cfg.cold_rest_scale == s->cfg.rest_time_ms)
                    ? scaled : 0xFFFFFFFFu;   /* 溢出就当成「等不到」 */
    }

    /* 3. OCV 修正：三个条件缺一不可 */
    if (s->rest_ms >= need_rest &&
        s->since_fix_ms >= s->cfg.min_interval_ms &&
        temp_dc >= s->cfg.temp_min_dc &&
        temp_dc <= s->cfg.temp_max_dc)
    {
        uint32_t cell_mv = pack_mv / s->cells;
        int32_t  ocv_soc = bms_ocv_lookup(cell_mv);

        if (ocv_soc >= 0)
        {
            s->soc0_permille = ocv_soc;
            s->charge_ma_ms = 0;          /* 把累积误差清零 */
            s->since_fix_ms = 0;
            s->rest_ms = 0;
            s->corrections++;
        }
    }
}

int32_t bms_soc_get(const bms_soc_t *s)
{
    if (s == 0)
        return 0;

    return soc_compute(s);
}

int bms_soc_export(const bms_soc_t *s, bms_soc_state_t *out)
{
    if (s == 0 || out == 0)
        return -1;

    out->soc0_permille = s->soc0_permille;
    out->charge_ma_ms  = s->charge_ma_ms;
    out->corrections   = s->corrections;
    out->q_mah         = s->q_mah;

    return 0;
}

int bms_soc_import(bms_soc_t *s, const bms_soc_state_t *in)
{
    if (s == 0 || in == 0)
        return -1;

    if (in->soc0_permille < 0 || in->soc0_permille > BMS_SOC_MAX_PERMILLE)
        return -1;

    /*
     * 先恢复容量，再恢复锚点。导入是「原样还原」，不做重新定基准 ——
     * 锚点本来就是按下这个 q 算出来的。
     * q_mah 为 0 表示旧版本数据，保持当前配置值。
     */
    if (in->q_mah != 0)
    {
        if (in->q_mah < 1000u || in->q_mah > 1000000u)
            return -1;

        s->q_mah = in->q_mah;
    }

    s->soc0_permille = in->soc0_permille;
    s->charge_ma_ms  = in->charge_ma_ms;
    s->corrections   = in->corrections;

    /*
     * 静置计时与「距上次修正」不恢复：
     * 断电期间电池是静置还是被人搬动过，这里无从得知。
     * rest_ms 保持 bms_soc_init 给的 0，等下一次真正的静置；
     * since_fix_ms 保持 init 给的 min_interval，上电时若确实静置够久，
     * 这一次 OCV 修正是可信的，也是拿到基准的最好时机。
     */
    return 0;
}

int bms_soc_set_capacity(bms_soc_t *s, uint32_t q_mah)
{
    int32_t now;

    if (s == 0 || q_mah < 1000u || q_mah > 1000000u)
        return -1;

    if (q_mah == s->q_mah)
        return 0;

    /* 先按旧容量算出当前 SOC，把它作为新坐标系的原点 */
    now = soc_compute(s);

    s->q_mah = q_mah;
    s->soc0_permille = now;
    s->charge_ma_ms = 0;

    return 0;
}
