/*
 * bms_persist.h —— 节点跨复位状态
 *
 * 存三样东西，打包成一个 blob 写进参数区：
 *
 *   1. SOC 的锚点（基准点 + 自基准点以来的电荷 + 修正次数）
 *   2. 标定参数（单体过压阈值，DID 0x0201）
 *   3. 故障存储器（含操作循环号）
 *
 * 合在一起的理由：它们共享「上电时该恢复成什么样」的语义。分开就要在
 * 参数区里管两套页和两份 CRC，而一次写入只能保证一个 blob 的原子性，
 * 分开存会出现「参数是新的、故障历史是旧的」这种半更新状态。
 *
 * 写频率控制与 can-node 同思路：故障的 status 位每 10 ms 就变，
 * 逐字节比较会天天写 Flash。这里只比「值得留存」的部分，见 bms_persist.c。
 */
#ifndef BMS_PERSIST_H
#define BMS_PERSIST_H

#include <stdint.h>

#include "bms_soc.h"
#include "bms_soh.h"
#include "dtc.h"
#include "nvm_store.h"

/*
 * 负载第一字节。字段或含义变化必须递增。
 *
 * 版本 2 在末尾追加了 SOH 段。版本 3 把 SOC 段从 16 字节扩到 20 字节，
 * 增加「锚点所用的容量」——SOH 回流后，soc0 必须配上当时的 q 才能还原。
 *
 * 布局按长度跳转，所以 v3 解析器能原样读 v1/v2 的数据：
 * 较短的 SOC 段视为 q 未知，沿用以配置为准的标称值。
 */
#define BMS_PERSIST_VERSION 3u

/* 能读懂的最老版本 */
#define BMS_PERSIST_VERSION_MIN 1u

/* 两次写入的最小间隔。真实 Flash 单页擦写寿命 1 万~10 万次，
 * 这个间隔把最坏情况压到 0.5 次/秒 */
#define BMS_PERSIST_MIN_INTERVAL_MS 2000u

/* 各段预留长度。加字段时只要不超过，旧数据仍可读 */
#define BMS_PERSIST_SOC_MAX   24
#define BMS_PERSIST_PARAM_MAX 16
#define BMS_PERSIST_SOH_MAX   16

/* ver(1) + soc_len(2) + soc + param_len(2) + params + dtc_len(2) + dtc
 *        + soh_len(2) + soh        （v2 起才有，v1 读到 dtc 就结束） */
#define BMS_PERSIST_BLOB_MAX (1u + 2u + BMS_PERSIST_SOC_MAX + 2u + \
                              BMS_PERSIST_PARAM_MAX + 2u + DTC_BLOB_MAX + \
                              2u + BMS_PERSIST_SOH_MAX)

typedef struct
{
    uint32_t ov_mv;      /* 单体过压保护阈值，mV */
} bms_persist_params_t;

typedef struct
{
    nvm_store_t *nvm;
    dtc_store_t *dtcs;
    bms_soc_t   *soc;
    bms_soh_t   *soh;

    bms_persist_params_t params;

    /* 上次落盘时的关键状态签名 */
    uint32_t last_sig;
    int      last_valid;
    uint32_t last_save_ms;
    uint32_t writes;      /* 累计落盘次数，供观测 */

    /*
     * 本次上电是否真的读到了旧数据。
     * 与「参数区可用」不是一回事：首次上电会写一份默认值并正常返回，
     * 但什么都没恢复。用这个标志区分，否则日志会把两种情况说成一样。
     */
    int      loaded;
} bms_persist_t;

/*
 * 上电引导：需要时擦除 → 挂载块设备 → 恢复状态 → 推进操作循环。
 *
 * 成功返回时**已经推进了一个操作循环**，调用方不要再自己调
 * dtc_operation_cycle —— 顺序反了会把刚恢复的循环号又盖回去。
 *
 * reset 非 0 时先擦除整片参数区，等价于一块新板子。
 * 返回 0 成功，负值表示设备不可用；调用方应当降级运行而不是退出。
 */
int bms_persist_boot(bms_persist_t *p, nvm_store_t *nvm, const nvm_dev_t *dev,
                     int reset, dtc_store_t *dtcs, bms_soc_t *soc, bms_soh_t *soh,
                     const bms_persist_params_t *def, uint32_t now_ms);

/*
 * 定期调用。有值得留存的变化、且距上次写入超过最小间隔时落盘。
 * 返回 1 表示本次写了，0 表示没写，负值写失败。
 */
int bms_persist_flush(bms_persist_t *p, uint32_t now_ms);

/* 强制落盘，忽略最小间隔。参数写入与正常退出时用这个 */
int bms_persist_save_now(bms_persist_t *p, uint32_t now_ms);

#endif /* BMS_PERSIST_H */
