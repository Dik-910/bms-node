/*
 * bms_contactor.h —— 主继电器时序：预充、合闸、粘连检测
 *
 * 为什么单独一层：
 *
 *   保护状态机回答的是「该不该断开」，它给的是一个期望值。真实主回路上
 *   还有一个执行问题：直流母线上挂着大电容，直接合主继电器等于把电容
 *   短接到电池上，瞬间电流可达上千安，触点会烧结。所以要先把预充回路
 *   合上，通过电阻把母线电压抬到接近包压，再合主继电器。
 *
 *   这一层不判断该不该断，只执行：给定「请求闭合」，按安全时序动作，
 *   并把执行结果（粘连、合不上、预充失效）报回去。
 *
 * 三个故障的判定依据各不相同：
 *
 *   粘连（WELD）—— 已命令断开，但辅助触点报闭合，或母线电压仍接近包压。
 *
 *                  有辅助触点时以它为准：触点报断开就说明主触点没闭合，
 *                  母线带电只能是外部带进来的（并机、变流器预充），
 *                  这种情况不能判粘连，否则并机系统永远合不上闸。
 *
 *                  没有辅助触点时才用母线判据，并留一段放电宽限期：
 *                  刚断开时母线还有残余电荷，此时判粘连会误报；过了宽限期
 *                  仍然接近包压，才说明触点没断开。
 *
 *   合闸失败（CLOSE_FAIL）—— 预充超时母线仍不上升（预充电阻开路、负载短路），
 *                  或已命令合闸但辅助触点一直不闭合（线圈断、机构卡滞）。
 *
 *   预充的意义不在「慢一点合闸」，而在于把涌流限在继电器额定范围内。
 *   所以预充只要没到门槛，就绝不允许合主继电器 —— 宁可报故障停在那里。
 */
#ifndef BMS_CONTACTOR_H
#define BMS_CONTACTOR_H

#include <stdint.h>

/*
 * 故障位。放在 16 位的高段（14/15），与 bms_protect.h 的告警位（0–6）
 * 和保护位（8–13）不重叠，两个模块的故障字可以直接按位或后交给 DTC 层。
 */
#define BMS_CF_WELD        (1u << 14)   /* 主继电器粘连 */
#define BMS_CF_CLOSE_FAIL  (1u << 15)   /* 主继电器合闸失败 */

typedef enum
{
    BMS_CONTACTOR_OPEN = 0,      /* 主继与预充均断开 */
    BMS_CONTACTOR_PRECHARGE,     /* 预充闭合，等母线电压上升 */
    BMS_CONTACTOR_CLOSED,        /* 主继闭合，预充已断开 */
    BMS_CONTACTOR_FAULT          /* 粘连或合闸失败，禁止再次动作 */
} bms_contactor_state_t;

typedef struct
{
    /* 母线达到包压的多少算预充完成。取 900（90%）：剩下的 10% 由主继闭合后补上 */
    int32_t  precharge_done_permille;

    /* 命令断开时，母线高于包压的多少判为粘连。取 700：低于此值可能只是容性残余 */
    int32_t  weld_permille;

    /* 预充超时。3 s 够把常见变流器母线电容充到 90%，再长说明回路有问题 */
    uint32_t precharge_timeout_ms;

    /* 母线偏高需要持续多久才判粘连。500 ms 覆盖容性放电时间 */
    uint32_t weld_ms;

    /* 辅助触点与命令不一致的消抖时间 */
    uint32_t aux_timeout_ms;

    /* 低于这个包压不做粘连判断：低压时母线噪声占比大，且没有危险 */
    uint32_t min_pack_mv;

    /*
     * 断开后的母线放电宽限期。主回路断开后母线电容要放电，刚断开的
     * 一两秒内电压高是正常的；过了这段仍然高，才说明触点没断开。
     * 没有辅助触点时这条是母线判据的唯一依据。
     */
    uint32_t discharge_ms;

    /*
     * 无母线电压测量时的盲预充时长。0 表示不允许盲预充 ——
     * 拿不到母线电压就没法确认预充到位，此时合主继等于赌。
     * 只有确认硬件上「预充回路与主回路同时受控且阻抗固定」的系统才该填它。
     */
    uint32_t blind_precharge_ms;
} bms_contactor_cfg_t;

typedef struct
{
    bms_contactor_cfg_t  cfg;
    bms_contactor_state_t state;

    uint32_t t_ms;          /* 当前状态已持续的时间 */
    uint32_t weld_acc_ms;   /* 母线持续偏高的累计时间 */
    uint32_t aux_acc_ms;    /* 辅助触点与命令不一致的累计时间 */

    uint8_t  main_on;       /* 主继电器线圈 */
    uint8_t  pre_on;        /* 预充继电器线圈 */

    uint16_t faults;        /* BMS_CF_* */

    uint32_t closes;        /* 成功合闸次数，供观测 */
    uint32_t weld_trips;    /* 粘连判定次数 */

    int      have_aux;      /* 是否见过辅助触点输入（一次为 -1 之外即算有） */


} bms_contactor_t;

void bms_contactor_default_cfg(bms_contactor_cfg_t *cfg);
void bms_contactor_init(bms_contactor_t *r, const bms_contactor_cfg_t *cfg);

/*
 * 推进一拍。
 *
 *   request_closed  保护层的期望：1 = 允许合闸
 *   pack_mv         包压；低于 cfg.min_pack_mv 时不做粘连判断
 *   bus_mv          母线（负载侧）电压；0 表示没有测量
 *   aux_closed      辅助触点：1 闭合、0 断开、-1 未知
 *   dt_ms           距上一拍的时间
 *
 * 每个采样周期调用一次。输出看 main_on / pre_on / state。
 */
void bms_contactor_step(bms_contactor_t *r, int request_closed,
                    uint32_t pack_mv, uint32_t bus_mv, int aux_closed,
                    uint32_t dt_ms);

/*
 * 清除故障。仅在「母线确实已经降下来」时允许，否则等于把粘连当没发生。
 * 返回 0 表示已清除，-1 表示仍不满足条件。
 */
int bms_contactor_clear_fault(bms_contactor_t *r, uint32_t pack_mv, uint32_t bus_mv);

uint16_t bms_contactor_faults(const bms_contactor_t *r);
const char *bms_contactor_state_name(bms_contactor_state_t st);

#endif /* BMS_CONTACTOR_H */
