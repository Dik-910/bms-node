/*
 * bms_soc.h —— SOC 估算（安时积分 + OCV 静置修正 + 温度修正）
 *
 * 对应 docs/design.md 第 3 节，但**符号约定与文档原文不一致，以代码为准**：
 *
 *   design.md 写的是 SOC = SOC₀ − (1/Q)∫I dt，同时又说 I 充电为正。
 *   这两条互相矛盾：充电时 I > 0，减号会让 SOC 下降。
 *   本实现统一为「充电为正，SOC 用加号」，与 can-node 的 DBC 一致。
 *
 * 实现要点：
 *
 * 1. 电荷累积不除以 1000，单位保持 mA·ms。
 *    先除会截断：50mA × 10ms = 0.5 → 0，长期下来 SOC 会莫名其妙地不动。
 *
 * 2. 从「基准点」算，不逐次累加：
 *      SOC = SOC₀ + charge_since_anchor · 1000 / (3600000 · Q_mAh)
 *    逐次累加每次都有一次整数除法截断，误差会单向累积；
 *    从基准点算只有最后一次截断。OCV 修正时把基准点挪过去、电荷清零。
 *
 * 3. OCV 修正的三个条件（docs/design.md）：
 *    静置够久 + 距上次修正够久 + 温度在表有效范围内。
 *    三条缺一不可 —— 少任何一条，都会在某些工况下用不可信的 OCV 覆盖积分值。
 *
 * 4. 温度进入积分的方式是「给每一步的电荷加权」，不改分母：
 *      Δcharge = η(T) / k(T) · I · Δt
 *    k(T) 是可用容量系数、η(T) 是充电库仑效率。这样温度变化时 SOC 不会跳变
 *    —— 若改成 SOC = ∫I dt /(Q·k(T))，环境温度一降 SOC 就会凭空上涨，
 *    而电池里的电量根本没变。
 *
 *    低温下同样的安时数对应更大的 SOC 变化，物理含义是「可用窗口变窄了」，
 *    这正是容量折减应有的表现。
 */
#ifndef BMS_SOC_H
#define BMS_SOC_H

#include <stdint.h>

#define BMS_SOC_MAX_PERMILLE  1000   /* 100.0% */

typedef struct
{
    int32_t  rest_current_ma;   /* 判定静置的电流阈值（绝对值） */
    uint32_t rest_time_ms;      /* 需要持续静置多久才允许修正 */
    uint32_t min_interval_ms;   /* 两次修正的最小间隔 */
    int16_t  temp_min_dc;       /* OCV 表有效温度下限，0.1℃ */
    int16_t  temp_max_dc;       /* 上限 */

    /*
     * 低温静置要求。温度不高于 cold_dc 时，静置时间门槛乘以 cold_rest_scale。
     *
     * 低温下极化消退慢，电压弛豫到开路要更久。按常温的 5 分钟判，
     * 低温时拿到的还是带极化的端电压，查表结果会系统性偏高。
     */
    int16_t  cold_dc;
    uint16_t cold_rest_scale;
} bms_soc_cfg_t;

typedef struct
{
    bms_soc_cfg_t cfg;

    uint32_t q_mah;             /* 额定容量 */
    uint8_t  cells;             /* 串联节数，用于把包压换算成单节电压 */

    int32_t  soc0_permille;     /* 基准点 SOC */
    int64_t  charge_ma_ms;      /* 自基准点以来的电荷，mA·ms，充电为正 */

    uint32_t rest_ms;           /* 已连续静置时间 */
    uint32_t since_fix_ms;      /* 距上次修正的时间 */
    uint32_t corrections;       /* 修正次数，用来判断"这台设备有没有机会修正" */
} bms_soc_t;

/* 默认配置：0.1A 静置阈值、5 分钟静置、10 分钟最小间隔、0~45℃ */
void bms_soc_default_cfg(bms_soc_cfg_t *cfg);

void bms_soc_init(bms_soc_t *s, const bms_soc_cfg_t *cfg,
                  uint32_t q_mah, uint8_t cells, int32_t soc0_permille);

/*
 * 推进一步。dt_ms 由调用方给出（采样周期累加），不在这里读时钟 ——
 * 这样测试可以精确推进时间，不用真等 5 分钟。
 */
void bms_soc_step(bms_soc_t *s, int32_t current_ma, uint32_t pack_mv,
                  int16_t temp_dc, uint32_t dt_ms);

int32_t bms_soc_get(const bms_soc_t *s);

/*
 * 单节 OCV 查表，返回 SOC permille。
 * 返回 -1 表示电压超出表的范围（此时不能用它修正）。
 */
int32_t bms_ocv_lookup(uint32_t cell_mv);

/*
 * 跨复位保存的状态。
 *
 * 存「基准点 + 自基准点以来的电荷」而不是直接存 SOC：
 * SOC 由这两者算出，只存结果会丢掉锚点，下次上电等于重新开始积分，
 * 而基准点若没同步保存，累计误差就再也清不掉了。
 *
 * 字段顺序是持久化格式的一部分，改动要同步递增 bms_persist 的版本号。
 */
typedef struct
{
    int32_t  soc0_permille;
    int64_t  charge_ma_ms;
    uint32_t corrections;

    /*
     * 保存锚点时正在使用的容量。0 表示旧版本数据没有这个字段，
     * 恢复时沿用以配置为准的标称值。
     *
     * 它必须与锚点一起存：soc0 只有配上当时的 q 才有意义，
     * 换 q 等于换坐标系，历史 charge 会全部失真。
     */
    uint32_t q_mah;
} bms_soc_state_t;

/* 导出当前状态。s 或 out 为空返回 -1 */
int bms_soc_export(const bms_soc_t *s, bms_soc_state_t *out);

/*
 * 用保存的状态覆盖当前估计。
 *
 * soc0 超出 0–1000 时拒绝并返回 -1，s 保持原样 ——
 * 存储坏了就让 SOC 从默认基准重新开始，而不是带着一个不可能的锚点继续跑。
 * q_mah / cells / cfg 属于配置，不由这里恢复。
 */
int bms_soc_import(bms_soc_t *s, const bms_soc_state_t *in);

/*
 * 运行中更换容量。用于 SOH 学到的实际容量回流。
 *
 * 换容量等于换坐标系，必须同时把基准点挪到当前 SOC、电荷清零，
 * 否则历史电荷会按新容量重新解释，SOC 立刻跳变。
 * 返回 0 表示成功，-1 表示参数不合法或 s 为空。
 */
int bms_soc_set_capacity(bms_soc_t *s, uint32_t q_mah);

#endif
