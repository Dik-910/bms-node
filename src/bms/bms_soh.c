/*
 * bms_soh.c —— 吞吐量统计与容量学习
 */
#include "bms_soh.h"

#include <string.h>

void bms_soh_init(bms_soh_t *s, uint32_t q_rated_mah)
{
    if (s == 0)
        return;

    memset(s, 0, sizeof(*s));

    s->q_rated_mah = (q_rated_mah != 0) ? q_rated_mah : 1u;
    s->q_est_mah = 0;
    s->anchor_valid = 0;
}

static int64_t abs64(int64_t v)
{
    return (v < 0) ? -v : v;
}

/*
 * 用两个锚点之间的电荷与 SOC 差反推容量。
 *
 *   q_mAh = Δcharge(mA·ms) / 3600000 / ΔSOC
 *
 * 只在 Δ 方向一致、跨度够大、结果落在合理区间时才接受。
 * 任一条不满足就整次丢弃 —— 学错一次容量，后面所有 SOC 都跟着偏，
 * 而且看不出是哪里出的问题。
 */
static void soh_learn(bms_soh_t *s, int64_t d_net, int32_t d_soc)
{
    int64_t q;
    int32_t span = (d_soc < 0) ? -d_soc : d_soc;

    if (span < BMS_SOH_MIN_SPAN_PERMILLE)
        return;

    /* 电荷与 SOC 反向变化，说明中间有没被计入的充放电，这组数据不可用 */
    if ((d_net > 0) != (d_soc > 0) || d_net == 0)
        return;

    q = abs64(d_net) * 1000 / (3600000LL * (int64_t)span);
    if (q <= 0)
        return;

    if (q * 10 < (int64_t)s->q_rated_mah * BMS_SOH_Q_MIN_RATIO)
        return;
    if (q * 10 > (int64_t)s->q_rated_mah * BMS_SOH_Q_MAX_RATIO)
        return;

    if (s->q_est_mah == 0)
    {
        /* 第一次学到，直接采用 */
        s->q_est_mah = (uint32_t)q;
    }
    else
    {
        /*
         * 按跨度加权：跨度越大，两端锚点的相对误差越小，越该相信这次测量。
         * 权重上限 500‰，避免一次测量就把估计完全推翻。
         */
        uint32_t w = (uint32_t)span / 2u;

        if (w > 500u)
            w = 500u;

        s->q_est_mah = (uint32_t)(((int64_t)s->q_est_mah * (1000 - (int64_t)w) +
                                   q * (int64_t)w) / 1000);
    }

    s->learns++;
    s->last_span = span;
}

void bms_soh_step(bms_soh_t *s, int32_t current_ma, int32_t soc_permille,
                  int ocv_anchored, uint32_t dt_ms)
{
    int32_t i_abs;

    if (s == 0 || dt_ms == 0)
        return;

    /* 净电荷：有符号，用于两个锚点之间做差 */
    s->net_ma_ms += (int64_t)current_ma * (int64_t)dt_ms;

    /* 吞吐量：只增不减，与充放电方向无关 */
    i_abs = (current_ma < 0) ? -current_ma : current_ma;
    s->through_ma_ms += (int64_t)i_abs * (int64_t)dt_ms;

    if (!ocv_anchored)
        return;

    /*
     * 锚点时刻：SOC 刚被 OCV 定死。
     * 若上一个锚点还在，先尝试学习 —— 中间这段时间的电荷是有意义的，
     * 因为两端都不是积分推出来的。
     */
    if (s->anchor_valid)
        soh_learn(s, s->net_ma_ms - s->anchor_net, soc_permille - s->anchor_soc);

    s->anchor_soc = soc_permille;
    s->anchor_net = s->net_ma_ms;
    s->anchor_valid = 1;
}

int32_t bms_soh_get(const bms_soh_t *s)
{
    int64_t soh;

    if (s == 0 || s->q_rated_mah == 0)
        return 1000;

    /* 还没学到：按满值上报。报 0 会被上层当成「电池报废」 */
    if (s->q_est_mah == 0)
        return 1000;

    soh = (int64_t)s->q_est_mah * 1000 / (int64_t)s->q_rated_mah;

    if (soh > 1000)
        soh = 1000;
    if (soh < 0)
        soh = 0;

    return (int32_t)soh;
}

uint32_t bms_soh_efc_milli(const bms_soh_t *s)
{
    if (s == 0 || s->q_rated_mah == 0)
        return 0;

    return (uint32_t)(s->through_ma_ms / 3600000LL * 1000 /
                      (int64_t)s->q_rated_mah);
}

uint32_t bms_soh_throughput_mah(const bms_soh_t *s)
{
    if (s == 0)
        return 0;

    return (uint32_t)(s->through_ma_ms / 3600000LL);
}

int bms_soh_export(const bms_soh_t *s, bms_soh_state_t *out)
{
    if (s == 0 || out == 0)
        return -1;

    out->q_est_mah = s->q_est_mah;
    out->through_ma_ms = s->through_ma_ms;

    return 0;
}

int bms_soh_import(bms_soh_t *s, const bms_soh_state_t *in)
{
    if (s == 0 || in == 0)
        return -1;

    if (in->through_ma_ms < 0)
        return -1;

    /* 学到的容量必须在合理区间，否则整份拒绝，保留标称值 */
    if (in->q_est_mah != 0)
    {
        int64_t q = (int64_t)in->q_est_mah;

        if (q * 10 < (int64_t)s->q_rated_mah * BMS_SOH_Q_MIN_RATIO ||
            q * 10 > (int64_t)s->q_rated_mah * BMS_SOH_Q_MAX_RATIO)
            return -1;
    }

    s->q_est_mah = in->q_est_mah;
    s->through_ma_ms = in->through_ma_ms;

    return 0;
}

int bms_soh_pending_capacity(const bms_soh_t *s, uint32_t q_used,
                             uint32_t *q_out)
{
    int64_t diff;

    if (s == 0 || q_out == 0 || s->q_est_mah == 0 || q_used == 0)
        return 0;

    if (s->learns < BMS_SOH_MIN_LEARNS_FOR_APPLY)
        return 0;

    diff = (int64_t)s->q_est_mah - (int64_t)q_used;
    if (diff < 0)
        diff = -diff;

    /* diff / 标称 < 2% 时不更新 */
    if (diff * 1000 < (int64_t)s->q_rated_mah * BMS_SOH_Q_APPLY_PERMILLE)
        return 0;

    *q_out = s->q_est_mah;
    return 1;
}
