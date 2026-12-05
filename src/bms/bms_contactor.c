#include "bms_contactor.h"

#include <stddef.h>

/* 时间累加的饱和上限，避免长跑之后回绕 */
#define T_MAX 0xFFFFFFFFu

static uint32_t sat_add(uint32_t a, uint32_t b)
{
    return (a > T_MAX - b) ? T_MAX : (a + b);
}

void bms_contactor_default_cfg(bms_contactor_cfg_t *cfg)
{
    if (cfg == 0)
        return;

    cfg->precharge_done_permille = 900;
    cfg->weld_permille           = 700;
    cfg->precharge_timeout_ms    = 3000;
    cfg->weld_ms                 = 500;
    cfg->aux_timeout_ms          = 300;
    cfg->min_pack_mv             = 20000;
    cfg->discharge_ms            = 1000;
    cfg->blind_precharge_ms      = 0;
}

void bms_contactor_init(bms_contactor_t *r, const bms_contactor_cfg_t *cfg)
{
    bms_contactor_cfg_t def;

    if (r == 0)
        return;

    if (cfg == 0)
    {
        bms_contactor_default_cfg(&def);
        cfg = &def;
    }

    r->cfg = *cfg;

    /* 上电永远是断开状态：上次是不是闭合的，不影响这次要走的时序 */
    r->state = BMS_CONTACTOR_OPEN;
    r->t_ms = 0;
    r->weld_acc_ms = 0;
    r->aux_acc_ms = 0;
    r->main_on = 0;
    r->pre_on = 0;
    r->faults = 0;
    r->closes = 0;
    r->weld_trips = 0;
    r->have_aux = 0;
}

/* 母线电压是否已经接近包压（判粘连用） */
static int bus_high(const bms_contactor_t *r, uint32_t pack_mv, uint32_t bus_mv)
{
    if (pack_mv < r->cfg.min_pack_mv || bus_mv == 0)
        return 0;

    return (uint64_t)bus_mv * 1000u >= (uint64_t)pack_mv * (uint64_t)r->cfg.weld_permille;
}

/* 母线电压是否已到预充完成门槛 */
static int bus_ready(const bms_contactor_t *r, uint32_t pack_mv, uint32_t bus_mv)
{
    if (bus_mv == 0 || pack_mv == 0)
        return 0;

    return (uint64_t)bus_mv * 1000u >= (uint64_t)pack_mv * (uint64_t)r->cfg.precharge_done_permille;
}

static void trip(bms_contactor_t *r, uint16_t fault)
{
    r->faults |= fault;
    r->state = BMS_CONTACTOR_FAULT;
    r->main_on = 0;
    r->pre_on = 0;
    r->t_ms = 0;

    if (fault == BMS_CF_WELD)
        r->weld_trips++;
}

void bms_contactor_step(bms_contactor_t *r, int request_closed,
                    uint32_t pack_mv, uint32_t bus_mv, int aux_closed,
                    uint32_t dt_ms)
{
    if (r == 0)
        return;

    if (aux_closed >= 0)
        r->have_aux = 1;

    r->t_ms = sat_add(r->t_ms, dt_ms);

    if (r->state == BMS_CONTACTOR_FAULT)
    {
        /* 闩锁：输出保持断开，等上层显式清除 */
        r->main_on = 0;
        r->pre_on = 0;
        return;
    }

    switch (r->state)
    {
    case BMS_CONTACTOR_OPEN:
    {
        int pending = 0;

        r->main_on = 0;
        r->pre_on = 0;

        /*
         * 粘连观察窗。主继命令断开时母线不该有电压，除非：
         *   - 触点真的粘住了；
         *   - 母线被外部（另一路电池、变流器）带电。
         *
         * 两种情况只能靠辅助触点区分：辅助触点报闭合是粘连的直接证据；
         * 辅助触点报断开则说明主触点没闭合，母线是外部带进来的。
         * 没有辅助触点时只能按母线判断，此时等满 weld_ms 再下结论。
         */
        if (aux_closed == 1)
        {
            /*
             * 辅助触点报闭合，而主继命令是断开：这是粘连的直接证据，
             * 不必再看母线电压 —— 母线可能刚好被外部放空，触点照样是粘的。
             */
            r->aux_acc_ms = sat_add(r->aux_acc_ms, dt_ms);
            r->weld_acc_ms = 0;
            pending = 1;

            if (r->aux_acc_ms >= r->cfg.aux_timeout_ms)
            {
                trip(r, BMS_CF_WELD);
                return;
            }
        }
        else if (!r->have_aux && bus_high(r, pack_mv, bus_mv) &&
                 (r->closes == 0 || r->t_ms >= r->cfg.discharge_ms))
        {
            /*
             * 没有辅助触点时才用母线判据。刚断开的 discharge_ms 内不判：
             * 母线电容还在放电，此时电压高是正常的。过了宽限期仍然高，
             * 才说明触点真的没断开。上电自检（从未合过闸）不受宽限期限制。
             */
            r->weld_acc_ms = sat_add(r->weld_acc_ms, dt_ms);
            pending = 1;

            if (r->weld_acc_ms >= r->cfg.weld_ms)
            {
                trip(r, BMS_CF_WELD);
                return;
            }
        }
        else
        {
            r->weld_acc_ms = 0;
            r->aux_acc_ms = 0;
        }


        if (!request_closed)
            return;

        /* 观察窗没走完不许动：带着疑似粘连合闸，等于把两路电源并在一起 */
        if (pending)
            return;

        /* 进入预充。母线已经带电时，下一拍就会满足完成条件，不会多等 */
        r->state = BMS_CONTACTOR_PRECHARGE;
        r->t_ms = 0;
        r->pre_on = 1;
        return;
    }

    case BMS_CONTACTOR_PRECHARGE:
        r->main_on = 0;
        r->pre_on = 1;

        if (!request_closed)
        {
            r->state = BMS_CONTACTOR_OPEN;
            r->pre_on = 0;
            r->t_ms = 0;
            return;
        }

        if (bus_mv != 0)
        {
            if (bus_ready(r, pack_mv, bus_mv))
            {
                r->state = BMS_CONTACTOR_CLOSED;
                r->pre_on = 0;
                r->main_on = 1;
                r->t_ms = 0;
                r->closes++;
                return;
            }
        }
        else if (r->cfg.blind_precharge_ms > 0 &&
                 r->t_ms >= r->cfg.blind_precharge_ms)
        {
            /* 盲预充：没有母线测量，按固定时长合闸，风险由配置方承担 */
            r->state = BMS_CONTACTOR_CLOSED;
            r->pre_on = 0;
            r->main_on = 1;
            r->t_ms = 0;
            r->closes++;
            return;
        }

        /*
         * 超时仍未到位：预充电阻开路、负载侧短路、或根本没有母线测量。
         * 无论哪种，都不允许合主继 —— 涌流会超过触点额定值。
         */
        if (r->t_ms >= r->cfg.precharge_timeout_ms)
        {
            trip(r, BMS_CF_CLOSE_FAIL);
        }
        return;

    case BMS_CONTACTOR_CLOSED:
        r->pre_on = 0;
        r->main_on = 1;
        r->weld_acc_ms = 0;

        if (!request_closed)
        {
            /* 断闸优先：不等待，立即释放 */
            r->state = BMS_CONTACTOR_OPEN;
            r->main_on = 0;
            r->t_ms = 0;
            r->aux_acc_ms = 0;
            r->t_ms = 0;            /* 从这里开始计放电宽限期 */
            return;
        }

        /*
         * 已命令合闸但辅助触点报断开：线圈断、机构卡滞或触点没到位。
         * 此时包压与母线之间的关系看不出来（母线可能已经被预充抬起），
         * 所以这条只能靠辅助触点发现。
         */
        if (aux_closed == 0 && r->have_aux)
        {
            r->aux_acc_ms = sat_add(r->aux_acc_ms, dt_ms);

            if (r->aux_acc_ms >= r->cfg.aux_timeout_ms)
                trip(r, BMS_CF_CLOSE_FAIL);
        }
        else
        {
            r->aux_acc_ms = 0;
        }
        return;

    default:
        r->state = BMS_CONTACTOR_OPEN;
        r->main_on = 0;
        r->pre_on = 0;
        return;
    }
}

int bms_contactor_clear_fault(bms_contactor_t *r, uint32_t pack_mv, uint32_t bus_mv)
{
    if (r == 0 || r->state != BMS_CONTACTOR_FAULT)
        return -1;

    /*
     * 只允许在母线确实降下来之后清除。母线仍然带电就清除，等于把粘连
     * 当成没发生 —— 下一次合闸会把两路电源并在一起。
     *
     * 没有母线测量时不给清：无法确认状态就不该解除闩锁，断电重启即可。
     */
    if (bus_mv == 0 || bus_high(r, pack_mv, bus_mv))
        return -1;

    r->faults = 0;
    r->state = BMS_CONTACTOR_OPEN;
    r->t_ms = 0;
    r->weld_acc_ms = 0;
    r->aux_acc_ms = 0;
    r->main_on = 0;
    r->pre_on = 0;

    return 0;
}

uint16_t bms_contactor_faults(const bms_contactor_t *r)
{
    return (r != 0) ? r->faults : 0;
}

const char *bms_contactor_state_name(bms_contactor_state_t st)
{
    switch (st)
    {
    case BMS_CONTACTOR_OPEN:      return "OPEN";
    case BMS_CONTACTOR_PRECHARGE: return "PRE";
    case BMS_CONTACTOR_CLOSED:    return "CLOSED";
    case BMS_CONTACTOR_FAULT:     return "FAULT";
    default:                  return "?";
    }
}
