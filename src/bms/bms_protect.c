/*
 * bms_protect.c —— 保护状态机实现
 */
#include "bms_protect.h"

#include <string.h>

/*
 * 每个量的「置位」与「清除」判断。
 *
 * 置位：raw 与 filt 同时越限（抗单次毛刺 + 不漏真实快变）
 * 清除：filt 回到 阈值 ∓ 迟滞 以内（防止在阈值附近反复翻转）
 *
 * 这两个条件不对称是故意的。对称写会得到一个「进得慢、出得快」的怪状态机。
 */

static void eval_high(uint32_t raw, uint32_t filt, uint32_t thresh, uint32_t hyst,
                      uint16_t bit, uint16_t *faults)
{
    if ((*faults & bit) != 0)
    {
        /* 已置位：要降到 阈值−迟滞 以下才清 */
        if (filt + hyst < thresh)
            *faults = (uint16_t)(*faults & ~bit);
    }
    else if (raw > thresh && filt > thresh)
    {
        *faults = (uint16_t)(*faults | bit);
    }
}

static void eval_low(uint32_t raw, uint32_t filt, uint32_t thresh, uint32_t hyst,
                     uint16_t bit, uint16_t *faults)
{
    if ((*faults & bit) != 0)
    {
        /* 已置位：要升到 阈值+迟滞 以上才清 */
        if (filt > thresh + hyst)
            *faults = (uint16_t)(*faults & ~bit);
    }
    else if (raw < thresh && filt < thresh)
    {
        *faults = (uint16_t)(*faults | bit);
    }
}

/* 电流按方向比较：charging 为正，discharging 用 −current */
static void eval_cur(int32_t raw, int32_t filt, int32_t thresh, int32_t hyst,
                     uint16_t bit, uint16_t *faults)
{
    if ((*faults & bit) != 0)
    {
        if (filt < thresh - hyst)
            *faults = (uint16_t)(*faults & ~bit);
    }
    else if (raw > thresh && filt > thresh)
    {
        *faults = (uint16_t)(*faults | bit);
    }
}


/*
 * 线性降额，返回千分比。t 在 [lo, hi] 之间按 lo_p → hi_p 插值，
 * 区间外钳位。hi 可以小于 lo，用于「温度越高、限额越低」的方向。
 */
static int32_t scale_permille(int32_t t, int32_t lo, int32_t hi,
                              int32_t lo_p, int32_t hi_p)
{
    if (hi == lo)
        return lo_p;

    if (t <= lo)
        return lo_p;
    if (t >= hi)
        return hi_p;

    return lo_p + (hi_p - lo_p) * (t - lo) / (hi - lo);
}

void bms_prot_default_cfg(bms_prot_cfg_t *cfg)
{
    if (cfg == 0)
        return;

    memset(cfg, 0, sizeof(*cfg));

    /* 13 串 LFP：单节 3.65V 满、2.8V 空 -> 包级 47450 / 36400 mV */
    cfg->ov_warn_mv = 46150;   /* 单节约 3.55V */
    cfg->ov_prot_mv = 47450;   /* 单节 3.65V */
    cfg->uv_warn_mv = 39000;   /* 单节 3.00V */
    cfg->uv_prot_mv = 36400;   /* 单节 2.80V */
    cfg->hyst_mv    = 500;     /* 单节约 38mV，约为噪声峰峰值的 2 倍 */

    cfg->oc_warn_ma = 50000;   /* 50 A */
    cfg->oc_prot_ma = 80000;   /* 80 A */
    cfg->od_warn_ma = 100000;  /* 100 A */
    cfg->od_prot_ma = 150000;  /* 150 A */
    cfg->hyst_ma    = 2000;    /* 2 A */

    cfg->ot_warn_dc = 450;     /* 45℃ */
    cfg->ot_prot_dc = 550;     /* 55℃ */
    cfg->ut_warn_dc = 0;       /* 0℃ */
    cfg->ut_prot_dc = -100;    /* −10℃ */
    cfg->hyst_dc    = 20;      /* 2℃ */

    /*
     * 充电许可低于 UT_WARN 一档：0℃ 以下禁止充电，但 −10℃ 才整体保护。
     * 两档之间是「可以放电、不能充电」，这正是低温工况应有的行为。
     */
    cfg->chg_min_dc = 0;
    cfg->dt_warn_dc = 100;     /* 单体间 10℃ */

    /*
     * 额定连续电流与降额区间。50 A / 100 A 是 100 Ah 包常见的 0.5C / 1C；
     * 跳闸点在 oc_prot / od_prot，比这里高一档 —— 先降额、再跳闸。
     */
    cfg->chg_limit_ma = 50000;
    cfg->dsg_limit_ma = 100000;
    cfg->chg_full_dc  = 100;    /* 10℃ 恢复满额充电 */
    cfg->dsg_min_dc   = -200;   /* −20℃ 降到 30% 放电 */

    cfg->recover_delay_ms = 10000u;  /* 10 秒 */
}

void bms_prot_init(bms_prot_t *p, const bms_prot_cfg_t *cfg)
{
    if (p == 0)
        return;

    memset(p, 0, sizeof(*p));

    if (cfg != 0)
        p->cfg = *cfg;
    else
        bms_prot_default_cfg(&p->cfg);

    p->state = BMS_PROT_NORMAL;
    p->chg_limit_now = p->cfg.chg_limit_ma;
    p->dsg_limit_now = p->cfg.dsg_limit_ma;
}


/*
 * 把单节极值折算成「等效包压」，与包级判据合并。
 *
 *   过压：max(包压, 最高单体 × 串数)
 *   欠压：min(包压, 最低单体 × 串数)
 *
 * 为什么折算而不是另立一套状态位：
 *
 *   一节 4.30V、其余 3.10V 时，包压 42.7V 完全正常，保护不会动作 ——
 *   但那一节已经在析锂。折算后等效包压 4.30×13 = 55.9V，必然越过 47.45V
 *   的保护线，用同一套比较逻辑就能抓住它。
 *
 *   好处是不用改状态机、不用加故障位、DTC 映射表也不用动。
 *   全部单体均衡时，最高单体 × 串数 与实际包压接近，不会误动作。
 *
 * 前提：包级阈值等于单节阈值 × 串数。默认值就是按这个关系配的
 * （47450 = 3650 × 13）。
 *
 * 单节没有滤波值。单体过压是最后一道线，滑窗平均会带来滞后；
 * 抗毛刺交给迟滞带，而不是交给滤波。
 */
static void cell_extrapolate(const bms_sample_t *raw,
                             uint32_t *hi, uint32_t *hi_f,
                             uint32_t *lo, uint32_t *lo_f)
{
    uint16_t mx = 0;
    uint16_t mn = 0xFFFFu;
    uint32_t n;
    uint32_t cell_hi, cell_lo;

    /*
     * 少于两节时折算没有意义（单节包就是那一节）。
     * 超过上限说明数据是坏的 —— 宁可退回只用包压，也不能拿垃圾值去跳闸。
     */
    if (raw->cells_n < 2 || raw->cells_n > BMS_CELLS_MAX)
        return;

    n = raw->cells_n;

    for (uint8_t i = 0; i < raw->cells_n; i++)
    {
        if (raw->cell_mv[i] > mx)
            mx = raw->cell_mv[i];
        if (raw->cell_mv[i] < mn)
            mn = raw->cell_mv[i];
    }

    cell_hi = (uint32_t)mx * n;
    cell_lo = (uint32_t)mn * n;

    if (cell_hi > *hi)
    {
        *hi = cell_hi;
        *hi_f = cell_hi;
    }

    if (cell_lo < *lo)
    {
        *lo = cell_lo;
        *lo_f = cell_lo;
    }
}

bms_prot_state_t bms_prot_step(bms_prot_t *p, const bms_sample_t *raw,
                               const bms_sample_t *filt, uint32_t dt_ms)
{
    uint16_t f;
    int32_t  charge_raw, charge_filt, dis_raw, dis_filt;
    int has_warn, has_prot;

    if (p == 0 || raw == 0 || filt == 0)
        return BMS_PROT_NORMAL;

    f = p->faults;

    /* ---- 电压：包级 + 单节折算（见 cell_extrapolate） ---- */
    {
        uint32_t v_hi = raw->pack_mv, v_hi_f = filt->pack_mv;
        uint32_t v_lo = raw->pack_mv, v_lo_f = filt->pack_mv;

        cell_extrapolate(raw, &v_hi, &v_hi_f, &v_lo, &v_lo_f);

        eval_high(v_hi, v_hi_f, p->cfg.ov_warn_mv, p->cfg.hyst_mv, BMS_F_OV_WARN, &f);
        eval_low(v_lo, v_lo_f, p->cfg.uv_warn_mv, p->cfg.hyst_mv, BMS_F_UV_WARN, &f);
        eval_high(v_hi, v_hi_f, p->cfg.ov_prot_mv, p->cfg.hyst_mv, BMS_F_OV_PROT, &f);
        eval_low(v_lo, v_lo_f, p->cfg.uv_prot_mv, p->cfg.hyst_mv, BMS_F_UV_PROT, &f);
    }

    /* ---- 电流：拆成充电/放电两个方向，各自独立判断 ---- */
    charge_raw  = (raw->current_ma  > 0) ? raw->current_ma  : 0;
    charge_filt = (filt->current_ma > 0) ? filt->current_ma : 0;
    dis_raw     = (raw->current_ma  < 0) ? -raw->current_ma  : 0;
    dis_filt    = (filt->current_ma < 0) ? -filt->current_ma : 0;

    eval_cur(charge_raw, charge_filt, p->cfg.oc_warn_ma, p->cfg.hyst_ma,
             BMS_F_OC_WARN, &f);
    eval_cur(charge_raw, charge_filt, p->cfg.oc_prot_ma, p->cfg.hyst_ma,
             BMS_F_OC_PROT, &f);
    eval_cur(dis_raw, dis_filt, p->cfg.od_warn_ma, p->cfg.hyst_ma,
             BMS_F_OD_WARN, &f);
    eval_cur(dis_raw, dis_filt, p->cfg.od_prot_ma, p->cfg.hyst_ma,
             BMS_F_OD_PROT, &f);

    /* ---- 温度 ---- */
    if (f & BMS_F_OT_WARN)
    {
        if ((int32_t)filt->temp_dc + p->cfg.hyst_dc < p->cfg.ot_warn_dc)
            f = (uint16_t)(f & ~BMS_F_OT_WARN);
    }
    else if (raw->temp_dc > p->cfg.ot_warn_dc && filt->temp_dc > p->cfg.ot_warn_dc)
    {
        f = (uint16_t)(f | BMS_F_OT_WARN);
    }

    if (f & BMS_F_OT_PROT)
    {
        if ((int32_t)filt->temp_dc + p->cfg.hyst_dc < p->cfg.ot_prot_dc)
            f = (uint16_t)(f & ~BMS_F_OT_PROT);
    }
    else if (raw->temp_dc > p->cfg.ot_prot_dc && filt->temp_dc > p->cfg.ot_prot_dc)
    {
        f = (uint16_t)(f | BMS_F_OT_PROT);
    }

    if (f & BMS_F_UT_WARN)
    {
        if ((int32_t)filt->temp_dc - p->cfg.hyst_dc > p->cfg.ut_warn_dc)
            f = (uint16_t)(f & ~BMS_F_UT_WARN);
    }
    else if (raw->temp_dc < p->cfg.ut_warn_dc && filt->temp_dc < p->cfg.ut_warn_dc)
    {
        f = (uint16_t)(f | BMS_F_UT_WARN);
    }

    if (f & BMS_F_UT_PROT)
    {
        if ((int32_t)filt->temp_dc - p->cfg.hyst_dc > p->cfg.ut_prot_dc)
            f = (uint16_t)(f & ~BMS_F_UT_PROT);
    }
    else if (raw->temp_dc < p->cfg.ut_prot_dc && filt->temp_dc < p->cfg.ut_prot_dc)
    {
        f = (uint16_t)(f | BMS_F_UT_PROT);
    }

    /*
     * ---- 单体间温差 ----
     *
     * 只有一路温感时不判：最大值与最小值是同一个数，温差恒为 0。
     * 多路时用于发现冷却不均、接触不良这类问题；它是告警而不是保护，
     * 因为温差本身不会立刻损坏电芯，但持续存在会加速局部老化。
     */
    {
        int16_t dt = 0;

        if (raw->temps >= 2)
            dt = (int16_t)(raw->temp_dc - raw->temp_min_dc);

        p->dt_dc = dt;

        if (f & BMS_F_DT_WARN)
        {
            if (dt + p->cfg.hyst_dc < p->cfg.dt_warn_dc)
                f = (uint16_t)(f & ~BMS_F_DT_WARN);
        }
        else if (raw->temps >= 2 && dt >= p->cfg.dt_warn_dc)
        {
            f = (uint16_t)(f | BMS_F_DT_WARN);
        }
    }

    /*
     * ---- 低温禁充 ----
     *
     * 用最低单体温度，不用最高值：局部过冷的那一节同样会析锂。
     * 门槛与释放之间留迟滞，避免在 0℃ 附近反复开关充电管。
     * 没有温度数据（temps == 0）时不锁存 —— 宁可依赖 AFE 的硬件保护，
     * 也不能因为传感器缺失就永久禁止充电。
     */
    if (raw->temps != 0)
    {
        int16_t tmin = (raw->temps >= 2) ? raw->temp_min_dc : raw->temp_dc;

        if (!p->chg_inhibit)
        {
            if (tmin < p->cfg.chg_min_dc)
                p->chg_inhibit = 1;
        }
        else if (tmin > (int16_t)(p->cfg.chg_min_dc + p->cfg.hyst_dc))
        {
            p->chg_inhibit = 0;
        }
    }

    p->faults = f;

    has_warn = (f & BMS_F_WARN_MASK) != 0;
    has_prot = (f & BMS_F_PROT_MASK) != 0;

    /* ---- 状态迁移 ---- */
    switch (p->state)
    {
    case BMS_PROT_NORMAL:
        if (has_prot)
        {
            p->state = BMS_PROT_PROTECT;
            p->state_ms = 0;
            p->trips++;
        }
        else if (has_warn)
        {
            p->state = BMS_PROT_WARN;
            p->state_ms = 0;
        }
        else
        {
            if (p->state_ms < 0xFFFFFFFFu - dt_ms)
                p->state_ms += dt_ms;
        }
        break;

    case BMS_PROT_WARN:
        if (has_prot)
        {
            p->state = BMS_PROT_PROTECT;
            p->state_ms = 0;
            p->trips++;
        }
        else if (!has_warn)
        {
            p->state = BMS_PROT_NORMAL;
            p->state_ms = 0;
        }
        else
        {
            if (p->state_ms < 0xFFFFFFFFu - dt_ms)
                p->state_ms += dt_ms;
        }
        break;

    case BMS_PROT_PROTECT:
        if (!has_prot)
        {
            /* 保护条件解除，进入恢复确认期。此时仍然断开主回路 */
            p->state = BMS_PROT_RECOVER;
            p->state_ms = 0;
        }
        else
        {
            p->state_ms = 0;
        }
        break;

    case BMS_PROT_RECOVER:
        if (has_prot)
        {
            /* 期间再次越限：重新断开，计时清零 */
            p->state = BMS_PROT_PROTECT;
            p->state_ms = 0;
            p->trips++;
        }
        else
        {
            p->state_ms += dt_ms;

            /*
             * 必须同时满足「延时到」和「无告警」才回正常。
             * 只看延时的话，带着告警合闸会立刻又跳，等于白等。
             */
            if (p->state_ms >= p->cfg.recover_delay_ms && !has_warn)
            {
                p->state = BMS_PROT_NORMAL;
                p->state_ms = 0;
            }
        }
        break;

    default:
        p->state = BMS_PROT_NORMAL;
        p->state_ms = 0;
        break;
    }

    /*
     * ---- 允许电流 ----
     *
     * 两级：先按温度降额，再被保护状态与禁充覆盖。
     * 跳闸点（oc_prot / od_prot）比额定值高一档，顺序是「先降额、再跳闸」。
     */
    {
        int32_t tmin = (raw->temps >= 2) ? raw->temp_min_dc : raw->temp_dc;
        int32_t tmax = raw->temp_dc;
        int32_t cf, df;

        /* 充电：低温侧从 0 线性升到满额；高温侧从满额降到 0 */
        cf = scale_permille(tmin, p->cfg.chg_min_dc, p->cfg.chg_full_dc, 0, 1000);
        {
            int32_t hi = scale_permille(tmax, p->cfg.ot_warn_dc, p->cfg.ot_prot_dc,
                                        1000, 0);
            if (hi < cf)
                cf = hi;
        }

        /* 放电：低温侧从 30% 升到满额；高温侧同充电 */
        df = scale_permille(tmin, p->cfg.dsg_min_dc, p->cfg.chg_min_dc, 300, 1000);
        {
            int32_t hi = scale_permille(tmax, p->cfg.ot_warn_dc, p->cfg.ot_prot_dc,
                                        1000, 0);
            if (hi < df)
                df = hi;
        }

        p->chg_limit_now = (int32_t)(((int64_t)p->cfg.chg_limit_ma * cf) / 1000);
        p->dsg_limit_now = (int32_t)(((int64_t)p->cfg.dsg_limit_ma * df) / 1000);

        if (p->chg_inhibit)
            p->chg_limit_now = 0;

        if (p->state == BMS_PROT_PROTECT || p->state == BMS_PROT_RECOVER)
        {
            p->chg_limit_now = 0;
            p->dsg_limit_now = 0;
        }
    }

    return p->state;
}

bms_prot_state_t bms_prot_state(const bms_prot_t *p)
{
    return (p != 0) ? p->state : BMS_PROT_NORMAL;
}

uint16_t bms_prot_faults(const bms_prot_t *p)
{
    return (p != 0) ? p->faults : 0;
}

bms_relay_t bms_prot_relay(const bms_prot_t *p)
{
    if (p == 0)
        return BMS_RELAY_CLOSED;

    return (p->state == BMS_PROT_PROTECT || p->state == BMS_PROT_RECOVER)
               ? BMS_RELAY_OPEN
               : BMS_RELAY_CLOSED;
}

const char *bms_prot_fault_name(uint16_t bit)
{
    switch (bit)
    {
    case BMS_F_OV_WARN: return "OV_WARN";
    case BMS_F_UV_WARN: return "UV_WARN";
    case BMS_F_OC_WARN: return "OC_WARN";
    case BMS_F_OD_WARN: return "OD_WARN";
    case BMS_F_OT_WARN: return "OT_WARN";
    case BMS_F_UT_WARN: return "UT_WARN";
    case BMS_F_DT_WARN: return "DT_WARN";
    case BMS_F_OV_PROT: return "OV_PROT";
    case BMS_F_UV_PROT: return "UV_PROT";
    case BMS_F_OC_PROT: return "OC_PROT";
    case BMS_F_OD_PROT: return "OD_PROT";
    case BMS_F_OT_PROT: return "OT_PROT";
    case BMS_F_UT_PROT: return "UT_PROT";
    default: return "?";
    }
}

int bms_prot_charge_allowed(const bms_prot_t *p)
{
    if (p == 0)
        return 1;

    return p->chg_inhibit ? 0 : 1;
}

int bms_prot_chg_inhibited(const bms_prot_t *p)
{
    return (p != 0) ? p->chg_inhibit : 0;
}

int16_t bms_prot_dt_dc(const bms_prot_t *p)
{
    return (p != 0) ? p->dt_dc : 0;
}

void bms_prot_current_limits(const bms_prot_t *p, int32_t *chg_ma, int32_t *dsg_ma)
{
    if (p == 0)
    {
        if (chg_ma != 0)
            *chg_ma = 0;
        if (dsg_ma != 0)
            *dsg_ma = 0;
        return;
    }

    if (chg_ma != 0)
        *chg_ma = p->chg_limit_now;
    if (dsg_ma != 0)
        *dsg_ma = p->dsg_limit_now;
}
