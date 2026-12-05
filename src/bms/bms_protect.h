/*
 * bms_protect.h —— 四级保护状态机
 *
 * 状态与迁移严格对应 docs/design.md 第 1 节的表：
 *
 *   正常 --告警--> 告警 --全部回到阈值−迟滞--> 正常
 *   正常/告警 --保护--> 保护 --全部回到阈值−迟滞--> 恢复 --稳定 T 秒--> 正常
 *   恢复 --再次越限--> 保护（计时清零）
 *
 * 三个设计点，每个都有具体的失效模式作为理由：
 *
 * 1. 迟滞（hysteresis）
 *    阈值附近有采样噪声。没有迟滞带，值在阈值上下抖动会造成状态高频翻转：
 *    继电器反复吸合、故障码疯狂刷写。迟滞宽度取噪声峰峰值的 2 倍。
 *
 * 2. 恢复延时
 *    保护动作后立刻恢复，若故障仍存在就变成「断开—恢复—再断开」，
 *    对接触器寿命伤害很大。延时确认等于一次软件滤波。
 *
 * 3. 双路判断（原始值 + 滤波值都要越限）
 *    只看滤波值：真实故障快速上升时会被平滑掉，动作滞后。
 *    只看原始值：单次采样毛刺就跳闸，误动作。
 *    两者同时越限才动作，兼顾速度与抗扰 —— 这是 docs/design.md 第 2 节的要求。
 *
 * 注意：双路只用于**进入**判断。退出判断用滤波值 + 迟滞，
 * 否则毛刺会让保护状态反复退出又进入。
 */
#ifndef BMS_PROTECT_H
#define BMS_PROTECT_H

#include <stdint.h>

#include "bms_types.h"

typedef enum
{
    BMS_PROT_NORMAL  = 0,
    BMS_PROT_WARN    = 1,
    BMS_PROT_PROTECT = 2,
    BMS_PROT_RECOVER = 3,
} bms_prot_state_t;

/* 故障位。低位是告警，高位是保护，便于用掩码区分 */
#define BMS_F_OV_WARN   (1u << 0)
#define BMS_F_UV_WARN   (1u << 1)
#define BMS_F_OC_WARN   (1u << 2)   /* 充电过流 */
#define BMS_F_OD_WARN   (1u << 3)   /* 放电过流 */
#define BMS_F_OT_WARN   (1u << 4)
#define BMS_F_UT_WARN   (1u << 5)
#define BMS_F_DT_WARN   (1u << 6)   /* 单体间温差过大 */

#define BMS_F_OV_PROT   (1u << 8)
#define BMS_F_UV_PROT   (1u << 9)
#define BMS_F_OC_PROT   (1u << 10)
#define BMS_F_OD_PROT   (1u << 11)
#define BMS_F_OT_PROT   (1u << 12)
#define BMS_F_UT_PROT   (1u << 13)

#define BMS_F_WARN_MASK 0x007Fu
#define BMS_F_PROT_MASK 0x3F00u

typedef struct
{
    /* 电压（包级，mV） */
    uint32_t ov_warn_mv, ov_prot_mv;
    uint32_t uv_warn_mv, uv_prot_mv;
    uint32_t hyst_mv;

    /* 电流（mA，均为正值，内部按方向比较） */
    int32_t  oc_warn_ma, oc_prot_ma;   /* 充电方向：current > 阈值 */
    int32_t  od_warn_ma, od_prot_ma;   /* 放电方向：−current > 阈值 */
    int32_t  hyst_ma;

    /* 温度（0.1℃） */
    int16_t  ot_warn_dc, ot_prot_dc;
    int16_t  ut_warn_dc, ut_prot_dc;
    int16_t  hyst_dc;

    /*
     * 低温禁充门槛。充电时锂离子在负极析出的风险从 0℃ 附近开始，
     * 与放电无关，因此不并入 UT_PROT，而是单独一条充电许可。
     */
    int16_t  chg_min_dc;

    /* 单体间温差告警门槛：多路温感才有意义，单点不判 */
    int16_t  dt_warn_dc;

    /*
     * 额定连续电流。保护阈值（oc_prot/dsg_prot）是跳闸点，
     * 不是可持续输出的能力，两者不能混用。
     */
    int32_t  chg_limit_ma;
    int32_t  dsg_limit_ma;

    /* 低温降额区间：chg_min_dc 处为 0，chg_full_dc 处恢复满额 */
    int16_t  chg_full_dc;

    /* 放电低温降额起点：该温度以下开始降额，到 chg_min_dc 恢复满额 */
    int16_t  dsg_min_dc;

    /* 恢复确认时间 */
    uint32_t recover_delay_ms;
} bms_prot_cfg_t;

typedef struct
{
    bms_prot_cfg_t cfg;

    bms_prot_state_t state;
    uint32_t state_ms;      /* 处于当前状态的累计时间 */
    uint16_t faults;        /* 当前活跃故障位 */
    uint32_t trips;         /* 累计进入保护次数，用于观测 */

    /*
     * 充电许可。带迟滞的锁存：低于门槛置位，回到门槛+迟滞后才释放。
     * 单独存而不是每次现算，避免在门槛附近反复开关 CHG FET。
     */
    uint8_t  chg_inhibit;
    int16_t  dt_dc;         /* 最近一次温差，供上报 */

    /* 降额后的允许电流，随每次采样更新 */
    int32_t  chg_limit_now;
    int32_t  dsg_limit_now;
} bms_prot_t;

/* 默认参数：13 串 LFP、100Ah */
void bms_prot_default_cfg(bms_prot_cfg_t *cfg);

void bms_prot_init(bms_prot_t *p, const bms_prot_cfg_t *cfg);

/*
 * 推进一步，返回新状态。
 * raw 为未滤波采样，filt 为滤波后采样（都要提供，见头文件开头第 3 点）。
 */
bms_prot_state_t bms_prot_step(bms_prot_t *p, const bms_sample_t *raw,
                               const bms_sample_t *filt, uint32_t dt_ms);

bms_prot_state_t bms_prot_state(const bms_prot_t *p);
uint16_t bms_prot_faults(const bms_prot_t *p);

/* 充电许可：低温禁充生效时为 0。放电不受影响 */
int bms_prot_charge_allowed(const bms_prot_t *p);

/* 是否处于低温禁充状态，供上报与日志区分「禁止充电」与「保护断开」 */
int bms_prot_chg_inhibited(const bms_prot_t *p);

/* 最近一次单体间温差，0.1℃；单路温感时为 0 */
int16_t bms_prot_dt_dc(const bms_prot_t *p);

/*
 * 当前允许的充放电电流（mA，均为正值）。
 * 由温度降额、低温禁充与保护状态共同决定；保护断开时为 0。
 */
void bms_prot_current_limits(const bms_prot_t *p, int32_t *chg_ma, int32_t *dsg_ma);

/* 只有 PROTECT 与 RECOVER 期间断开主回路 */
bms_relay_t bms_prot_relay(const bms_prot_t *p);

/* 故障位对应的名字，用于日志与 UDS 上报 */
const char *bms_prot_fault_name(uint16_t bit);

#endif
