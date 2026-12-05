/*
 * bms_soh.h —— SOH（健康状态）
 *
 * 两件事，性质完全不同，不要混：
 *
 *   1. 吞吐量统计：Σ|I|·Δt。纯计数，永远可信，用来算等效全循环。
 *   2. 容量学习：用两次 OCV 基准点之间的电荷与 SOC 差反推实际容量。
 *
 * 为什么容量学习必须以 OCV 基准点为端点：
 *
 *   SOC 是 bms_soc 用「电荷 ÷ 额定容量」算出来的。如果拿它自己的输出去反推
 *   容量，等于解一个恒等式 —— 算出来永远是额定值，看着收敛得很稳，
 *   实际什么也没测到。这是容量估计最典型的自我论证陷阱。
 *
 *   只有端点由电压（OCV）独立确定时，ΔSOC 才与积分路径无关，
 *   除法才有意义。本实现只在这两个时刻之间学习。
 *
 * 没有 OCV 基准点时的行为是明确的：只统计吞吐量，SOH 报 1000（未知按满值），
 * 不做任何猜测。
 */
#ifndef BMS_SOH_H
#define BMS_SOH_H

#include <stdint.h>

/* 学习窗口的最小 SOC 跨度。跨度越小，两端锚点的误差占比越大 */
#define BMS_SOH_MIN_SPAN_PERMILLE 500

/* 学习结果的可接受区间，相对标称容量 */
#define BMS_SOH_Q_MIN_RATIO 3     /* 0.3 倍 */
#define BMS_SOH_Q_MAX_RATIO 15    /* 1.5 倍 */

/*
 * 回流门槛：学习值与当前使用值相差超过标称的 2% 才更新 SOC 的容量。
 * 小于这个差异时改容量只会引入抖动，收益抵不过风险。
 */
#define BMS_SOH_Q_APPLY_PERMILLE 20

/* 至少成功学习几次才允许回流。第一次样本的误差最大 */
#define BMS_SOH_MIN_LEARNS_FOR_APPLY 2

typedef struct
{
    uint32_t q_rated_mah;      /* 标称容量 */

    uint32_t q_est_mah;        /* 学到的实际容量，0 表示还没学到 */
    int64_t  through_ma_ms;    /* 累计吞吐量 Σ|I|·Δt */
    int64_t  net_ma_ms;        /* 从开机起的净电荷，只在两个锚点之间做差用 */

    /* 上一个 OCV 基准点 */
    int32_t  anchor_soc;
    int64_t  anchor_net;
    uint8_t  anchor_valid;

    uint32_t learns;           /* 成功学习的次数 */
    int32_t  last_span;        /* 最近一次学习的 SOC 跨度，供观测 */
} bms_soh_t;

/* 跨复位保存的部分 */
typedef struct
{
    uint32_t q_est_mah;
    int64_t  through_ma_ms;
} bms_soh_state_t;

void bms_soh_init(bms_soh_t *s, uint32_t q_rated_mah);

/*
 * 推进一步。
 *
 * ocv_anchored 表示「这一步 bms_soc 刚做完 OCV 修正」——由调用方比较
 * corrections 计数得出。bms_soh 不直接读 bms_soc 的内部状态，
 * 这样它的输入只有「电流」「SOC」「有没有锚点」三件事，便于单独测试。
 */
void bms_soh_step(bms_soh_t *s, int32_t current_ma, int32_t soc_permille,
                  int ocv_anchored, uint32_t dt_ms);

/* SOH 千分比。没学到之前返回 1000（按满值上报，不是按 0） */
int32_t bms_soh_get(const bms_soh_t *s);

/* 等效全循环 ×1000：吞吐量 100 Ah 对 100 Ah 额定就是 1000 */
uint32_t bms_soh_efc_milli(const bms_soh_t *s);

/* 累计吞吐量，mAh，供上报 */
uint32_t bms_soh_throughput_mah(const bms_soh_t *s);

/*
 * 是否应当把学到的容量回流给 SOC。
 *
 * q_used 是 SOC 当前使用的容量。返回 1 时把 q_out 交给
 * bms_soc_set_capacity；返回 0 表示不更新。
 *
 * 判断依据是「学习次数足够」且「差异超过门槛」：第一次学习误差最大，
 * 轻微的差异不值得改坐标系 —— 每次改都会把积分电荷清零。
 */
int bms_soh_pending_capacity(const bms_soh_t *s, uint32_t q_used,
                             uint32_t *q_out);

int bms_soh_export(const bms_soh_t *s, bms_soh_state_t *out);
int bms_soh_import(bms_soh_t *s, const bms_soh_state_t *in);

#endif /* BMS_SOH_H */
