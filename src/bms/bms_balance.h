/*
 * bms_balance.h —— 被动均衡策略
 *
 * 只做一件事：根据单体电压决定「哪几节该开旁路电阻」。
 * 真正开关在 AFE 里（BQ769x0 的 CELLBAL 寄存器），这里只管判据。
 *
 * 三个必须有的约束：
 *
 * 1. 回差。均衡本身会把电压往下拉，没有回差会在阈值附近反复开关，
 *    旁路电阻和芯片内部开关都受不了。
 *
 * 2. 相邻两节不能同时开。BQ769x0 的相邻单体共用采样引脚，
 *    同时导通等于把两节短接 —— 这是硬件约束，不是策略偏好。
 *    驱动层也会拒绝，但策略层应当先选出合法组合，而不是靠报错兜底。
 *
 * 3. 充放电时不做。电流在的时候端电压被内阻抬升/压低，
 *    此刻的压差里混着内阻差，均衡完一撤电流压差又回来了。
 */
#ifndef BMS_BALANCE_H
#define BMS_BALANCE_H

#include <stdint.h>

typedef struct
{
    uint16_t start_mv;        /* 与最低单体的差值达到这里才开始 */
    uint16_t stop_mv;         /* 低于这里停止，形成回差 */
    int32_t  max_current_ma;  /* |I| 超过此值不做均衡 */
    int16_t  temp_min_dc;     /* 低温不均衡：电压平台难判，且充电受限 */
    int16_t  temp_max_dc;     /* 高温不均衡：旁路电阻自身发热 */
} bms_balance_cfg_t;

typedef struct
{
    bms_balance_cfg_t cfg;

    uint16_t mask;            /* 当前均衡掩码，bit i = 第 i+1 节 */
    uint32_t active_ms;       /* 累计处于均衡状态的时间 */
    uint32_t switches;        /* 掩码变化的次数，供观测 */
} bms_balance_t;

void bms_balance_default_cfg(bms_balance_cfg_t *cfg);

void bms_balance_init(bms_balance_t *b, const bms_balance_cfg_t *cfg);

/*
 * 推进一步，返回新的均衡掩码（bit i = 第 i+1 节）。
 *
 * cells_mv 是本次采样到的各节电压；n 为串数。
 * 返回的掩码保证不含相邻位，且不超出 n。
 */
uint16_t bms_balance_step(bms_balance_t *b, const uint16_t *cells_mv, uint8_t n,
                          int32_t current_ma, int16_t temp_dc, uint32_t dt_ms);

/*
 * 强制关闭。保护动作、测量失效这类「轮不到均衡判断」的情况用它，
 * 而不是伪造一个电流值去骗门控 —— 那种写法下次改门控条件就失效了。
 */
void bms_balance_off(bms_balance_t *b);

#endif /* BMS_BALANCE_H */
