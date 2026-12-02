/*
 * bms_balance.c —— 被动均衡策略实现
 */
#include "bms_balance.h"

#include <string.h>

#define BAL_MAX_CELLS 16

void bms_balance_default_cfg(bms_balance_cfg_t *cfg)
{
    if (cfg == 0)
        return;

    cfg->start_mv       = 30;      /* 30 mV 起均衡，约 1% 的 SOC 差 */
    cfg->stop_mv        = 15;      /* 降到 15 mV 停，回差 15 mV */
    cfg->max_current_ma = 500;     /* 0.5 A 以上认为端电压受内阻影响 */
    cfg->temp_min_dc    = 50;      /* 5℃ */
    cfg->temp_max_dc    = 450;     /* 45℃ */
}

void bms_balance_init(bms_balance_t *b, const bms_balance_cfg_t *cfg)
{
    if (b == 0)
        return;

    memset(b, 0, sizeof(*b));

    if (cfg != 0)
        b->cfg = *cfg;
    else
        bms_balance_default_cfg(&b->cfg);
}

/* 按压差从大到小排序，压差相同则下标小的优先 */
static void sort_by_gap(uint16_t *gap, uint8_t *idx, int n)
{
    for (int i = 1; i < n; i++)
    {
        uint16_t g = gap[i];
        uint8_t  k = idx[i];
        int j = i - 1;

        while (j >= 0 && gap[j] < g)
        {
            gap[j + 1] = gap[j];
            idx[j + 1] = idx[j];
            j--;
        }

        gap[j + 1] = g;
        idx[j + 1] = k;
    }
}

uint16_t bms_balance_step(bms_balance_t *b, const uint16_t *cells_mv, uint8_t n,
                          int32_t current_ma, int16_t temp_dc, uint32_t dt_ms)
{
    uint16_t gap[BAL_MAX_CELLS];
    uint8_t  idx[BAL_MAX_CELLS];
    uint16_t mask = 0;
    uint16_t min_mv;
    int32_t  abs_i;
    int      count = 0;
    uint16_t old;

    if (b == 0 || cells_mv == 0)
        return 0;

    old = b->mask;

    if (n == 0 || n > BAL_MAX_CELLS)
    {
        b->mask = 0;
        return 0;
    }

    /* 门控：这三个条件任意一条不满足就全部关掉 */
    abs_i = (current_ma < 0) ? -current_ma : current_ma;

    if (abs_i > b->cfg.max_current_ma ||
        temp_dc < b->cfg.temp_min_dc ||
        temp_dc > b->cfg.temp_max_dc)
    {
        if (old != 0)
            b->switches++;

        b->mask = 0;
        return 0;
    }

    min_mv = cells_mv[0];
    for (int i = 1; i < (int)n; i++)
    {
        if (cells_mv[i] < min_mv)
            min_mv = cells_mv[i];
    }

    for (int i = 0; i < (int)n; i++)
    {
        uint16_t g = (uint16_t)(cells_mv[i] - min_mv);
        uint16_t need = (old & (uint16_t)(1u << i)) ? b->cfg.stop_mv
                                                    : b->cfg.start_mv;

        if (g >= need && g > 0)
        {
            gap[count] = g;
            idx[count] = (uint8_t)i;
            count++;
        }
    }

    if (count == 0)
    {
        if (old != 0)
            b->switches++;

        b->mask = 0;
        return 0;
    }

    sort_by_gap(gap, idx, count);

    /*
     * 贪心解决相邻冲突：压差大的优先占用，邻居被挤掉。
     * 这样每轮最多牺牲掉一半候选，但保证不会出现相邻位。
     */
    for (int i = 0; i < count; i++)
    {
        uint8_t c = idx[i];
        uint16_t bit = (uint16_t)(1u << c);

        if (c > 0 && (mask & (uint16_t)(bit >> 1)))
            continue;
        if (c + 1 < (int)n && (mask & (uint16_t)(bit << 1)))
            continue;

        mask |= bit;
    }

    if (mask != old)
        b->switches++;

    b->mask = mask;

    if (mask != 0 && b->active_ms < 0xFFFFFFFFu - dt_ms)
        b->active_ms += dt_ms;

    return mask;
}

void bms_balance_off(bms_balance_t *b)
{
    if (b == 0)
        return;

    if (b->mask != 0)
        b->switches++;

    b->mask = 0;
}
