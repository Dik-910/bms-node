/*
 * bms_persist.c —— 跨复位状态打包与落盘
 */
#include "bms_persist.h"

#include <string.h>

/*
 * 参数区容量必须装得下最坏情况：满表故障 + 参数段 + SOC 锚点。
 * 编译期就拦住 —— 到板子上才发现装不下，是要改分区表的。
 */
typedef char bms_persist_blob_fits[
    (BMS_PERSIST_BLOB_MAX <= NVM_PAYLOAD_MAX) ? 1 : -1];

/* ---------------- 小端打包 ---------------- */

static void put_u16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

static uint16_t get_u16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static void put_u32(uint8_t *p, uint32_t v)
{
    for (int i = 0; i < 4; i++)
        p[i] = (uint8_t)((v >> (8 * i)) & 0xFFu);
}

static uint32_t get_u32(const uint8_t *p)
{
    uint32_t v = 0;

    for (int i = 0; i < 4; i++)
        v |= (uint32_t)p[i] << (8 * i);

    return v;
}

static void put_u64(uint8_t *p, uint64_t v)
{
    for (int i = 0; i < 8; i++)
        p[i] = (uint8_t)((v >> (8 * i)) & 0xFFu);
}

static uint64_t get_u64(const uint8_t *p)
{
    uint64_t v = 0;

    for (int i = 0; i < 8; i++)
        v |= (uint64_t)p[i] << (8 * i);

    return v;
}

/* ---------------- 打包 ---------------- */

#define SOC_WIRE_MIN  16u   /* v1/v2：soc0(4) + charge(8) + corrections(4) */
#define SOC_WIRE_SIZE 20u   /* v3 起增加 q(4) */
#define SOH_WIRE_SIZE 12u   /* q_est(4) + throughput(8) */
#define PARAM_WIRE_SIZE 4u

static void pack_params(const bms_persist_params_t *pp, uint8_t *out)
{
    put_u32(out, pp->ov_mv);
}

/* 旧数据的参数段较短时保留默认值，只覆盖读到的部分 */
static void unpack_params(const uint8_t *in, uint32_t len, bms_persist_params_t *pp)
{
    if (len >= 4u)
        pp->ov_mv = get_u32(in);
}

static int pack(bms_persist_t *p, uint8_t *buf, uint16_t size)
{
    uint32_t pos = 0;
    int dtc_len;
    bms_soc_state_t st;

    if (size < (uint16_t)(1u + 2u + SOC_WIRE_SIZE + 2u + PARAM_WIRE_SIZE + 2u))
        return -1;

    /*
     * 经 bms_soc_export 取快照，不直接摸 soc 的字段。
     * 「哪几个量要落盘」由 SOC 模块决定，持久化只负责排字节；
     * 新增一个落盘量时改一处，而不是两处。
     */
    if (bms_soc_export(p->soc, &st) != 0)
        return -1;

    buf[pos++] = (uint8_t)BMS_PERSIST_VERSION;

    put_u16(&buf[pos], (uint16_t)SOC_WIRE_SIZE);
    pos += 2;

    put_u32(&buf[pos], (uint32_t)st.soc0_permille);
    pos += 4;
    put_u64(&buf[pos], (uint64_t)st.charge_ma_ms);
    pos += 8;
    put_u32(&buf[pos], st.corrections);
    pos += 4;
    put_u32(&buf[pos], st.q_mah);
    pos += 4;

    put_u16(&buf[pos], (uint16_t)PARAM_WIRE_SIZE);
    pos += 2;
    pack_params(&p->params, &buf[pos]);
    pos += PARAM_WIRE_SIZE;

    dtc_len = dtc_export(p->dtcs, &buf[pos + 2], (uint16_t)(size - pos - 2));
    if (dtc_len < 0)
        return -1;

    put_u16(&buf[pos], (uint16_t)dtc_len);
    pos += 2u + (uint32_t)dtc_len;

    /* SOH 段放在最后：v1 的解析器读到 dtc 就结束，不会因为多出来的尾巴报错 */
    if ((uint32_t)size < pos + 2u + SOH_WIRE_SIZE)
        return -1;

    put_u16(&buf[pos], (uint16_t)SOH_WIRE_SIZE);
    pos += 2;

    put_u32(&buf[pos], p->soh->q_est_mah);
    pos += 4;
    put_u64(&buf[pos], (uint64_t)p->soh->through_ma_ms);
    pos += 8;

    return (int)pos;
}

/* 学到的容量是否落在可接受区间。0 表示还没学到，永远是合法的 */
static int soh_q_ok(const bms_soh_t *s, uint32_t q_est)
{
    if (q_est == 0)
        return 1;

    return (q_est * 10u >= s->q_rated_mah * BMS_SOH_Q_MIN_RATIO &&
            q_est * 10u <= s->q_rated_mah * BMS_SOH_Q_MAX_RATIO);
}

/*
 * 解包。任何一段的长度对不上都整份拒绝：
 * 半份数据比没有数据更危险 —— 它会让恢复出来的状态自相矛盾。
 *
 * 结构先全部校验、再动状态。这一点是测试逼出来的：
 * 原实现边解析边 import，遇到后半段损坏时 SOC 已经被改成坏值了，
 * 结果是「拒绝了这份数据」却用上了它的一部分。
 *
 * v1 与 v2 的差别只有末尾的 SOH 段：v1 读到 dtc 结束，
 * v2 允许再跟一段 SOH。两个版本都能读，升级不会把已存的 SOC 清掉。
 */
static int unpack(bms_persist_t *p, const uint8_t *buf, uint16_t len)
{
    uint32_t total = (uint32_t)len;
    uint32_t ver;
    uint32_t soc_len;
    uint32_t param_len;
    uint32_t dtc_len;
    uint32_t soh_len = 0;
    uint32_t soc_off;
    uint32_t param_off;
    uint32_t dtc_off;
    uint32_t dtc_end;
    uint32_t soh_off = 0;

    if (total < 7u)
        return -1;

    ver = buf[0];
    if (ver < BMS_PERSIST_VERSION_MIN || ver > BMS_PERSIST_VERSION)
        return -1;

    soc_len = get_u16(&buf[1]);
    if (soc_len > BMS_PERSIST_SOC_MAX)
        return -1;

    soc_off = 3u;
    if (soc_off + soc_len + 2u > total)
        return -1;

    param_len = get_u16(&buf[soc_off + soc_len]);
    if (param_len > BMS_PERSIST_PARAM_MAX)
        return -1;

    param_off = soc_off + soc_len + 2u;
    if (param_off + param_len + 2u > total)
        return -1;

    dtc_len = get_u16(&buf[param_off + param_len]);
    dtc_off = param_off + param_len + 2u;
    dtc_end = dtc_off + dtc_len;
    if (dtc_end > total)
        return -1;

    if (ver == 1u)
    {
        /* v1 没有后继段，必须正好用完 */
        if (dtc_end != total)
            return -1;
    }
    else if (dtc_end < total)
    {
        if (dtc_end + 2u > total)
            return -1;

        soh_len = get_u16(&buf[dtc_end]);
        soh_off = dtc_end + 2u;

        if (soh_len > BMS_PERSIST_SOH_MAX)
            return -1;
        if (soh_off + soh_len != total)
            return -1;

        if (soh_len >= SOH_WIRE_SIZE &&
            !soh_q_ok(p->soh, get_u32(&buf[soh_off])))
            return -1;
    }

    /* ---- 到这里结构可信，才开始覆盖运行态 ---- */

    if (soc_len >= SOC_WIRE_MIN)
    {
        bms_soc_state_t st;

        st.soc0_permille = (int32_t)get_u32(&buf[soc_off]);
        st.charge_ma_ms  = (int64_t)get_u64(&buf[soc_off + 4]);
        st.corrections   = get_u32(&buf[soc_off + 12]);
        /* 旧版本没有这一段：0 表示沿用配置的标称容量 */
        st.q_mah         = (soc_len >= SOC_WIRE_SIZE) ? get_u32(&buf[soc_off + 16]) : 0u;

        if (bms_soc_import(p->soc, &st) != 0)
            return -1;
    }

    unpack_params(&buf[param_off], param_len, &p->params);

    if (dtc_import(p->dtcs, &buf[dtc_off], (uint16_t)dtc_len) < 0)
        return -1;

    if (soh_len >= SOH_WIRE_SIZE)
    {
        bms_soh_state_t st;

        st.q_est_mah    = get_u32(&buf[soh_off]);
        st.through_ma_ms = (int64_t)get_u64(&buf[soh_off + 4]);

        if (bms_soh_import(p->soh, &st) != 0)
            return -1;
    }

    return 0;
}

/* ---------------- 写频率控制 ---------------- */

static uint32_t mix(uint32_t h, uint32_t v)
{
    return (h ^ v) * 16777619u;
}

/*
 * SOC 的落盘粒度：电荷量折成「千分比」的整数桶。
 *
 * 直接用 charge_ma_ms 做签名等于每 10 ms 都变，2 秒一写、一天四万次，
 * Flash 撑不过一个月。按 1‰ 分桶后，满充满放最多写 1000 次，
 * 实际受最小间隔约束还要更少。
 */
static uint32_t soc_bucket(const bms_soc_t *s)
{
    /* 1‰ 对应的电荷 = 3600 × Q_mAh，单位 mA·ms */
    int64_t per = (int64_t)3600 * (int64_t)s->q_mah;

    if (per <= 0)
        return 0;

    return (uint32_t)(int32_t)(s->charge_ma_ms / per);
}

/*
 * 关键状态签名。
 *
 * 不能拿整个 blob 比：dtc 的 status 里有「本循环测过没」「本次失败没」这类位，
 * 每 10 ms 的 dtc_report 都会改动，blob 于是永远在变。
 * 这里只取真正影响下次上电判定的部分。
 */
static uint32_t state_signature(const bms_persist_t *p)
{
    const dtc_store_t *st = p->dtcs;
    uint32_t h = 2166136261u;

    h = mix(h, (uint32_t)p->soc->soc0_permille);
    h = mix(h, p->soc->q_mah);
    h = mix(h, soc_bucket(p->soc));
    h = mix(h, p->soc->corrections);
    h = mix(h, p->params.ov_mv);

    /*
     * 学到的容量要进签名（它变化就意味着该落盘），
     * 但吞吐量不进：它每一步都在涨，进了签名等于永久处于「有变化」状态，
     * 会把写频率顶到最小间隔上去。吞吐量本身靠其他变化顺带存下 ——
     * 空闲时它也不涨，所以不会丢。
     */
    h = mix(h, p->soh->q_est_mah);

    h = mix(h, st->cycle);
    h = mix(h, st->count);

    for (uint16_t i = 0; i < st->count; i++)
    {
        const dtc_entry_t *e = dtc_get(st, i);

        if (e == 0)
            continue;

        h = mix(h, e->code);
        h = mix(h, (uint32_t)(e->status & (DTC_STATUS_PENDING |
                                           DTC_STATUS_CONFIRMED |
                                           DTC_STATUS_WARNING_INDICATOR)));
        h = mix(h, e->occurrence);
        h = mix(h, e->aging_cycles);
    }

    return h;
}

static int do_save(bms_persist_t *p, uint32_t now_ms)
{
    uint8_t buf[BMS_PERSIST_BLOB_MAX];
    int n = pack(p, buf, sizeof(buf));

    if (n < 0)
        return -1;

    if (nvm_store_save(p->nvm, buf, (uint16_t)n) != 0)
        return -1;

    p->last_sig = state_signature(p);
    p->last_valid = 1;
    p->last_save_ms = now_ms;
    p->writes++;

    return 1;
}

/* ---------------- 对外接口 ---------------- */

/*
 * 挂载参数区。返回 void 是刻意的：数据缺失或读不懂都不算失败 ——
 * 两种情况都回默认值并重写一份，节点照常启动。
 * 掉电后起不来，比带着默认阈值跑更糟。
 */
static void persist_mount(bms_persist_t *p, nvm_store_t *nvm, dtc_store_t *dtcs,
                          bms_soc_t *soc, bms_soh_t *soh,
                          const bms_persist_params_t *def, uint32_t now_ms)
{
    const uint8_t *data;
    uint16_t len = 0;
    int restored;

    memset(p, 0, sizeof(*p));
    p->nvm = nvm;
    p->dtcs = dtcs;
    p->soc = soc;
    p->soh = soh;
    p->params = *def;

    /* nvm 必须已经 mount 过：那一层会重置自身状态，顺序反了会清掉刚读到的数据 */
    data = nvm_store_data(nvm, &len);
    if (data == 0 || len == 0)
    {
        /* 首次上电或两页都坏：立刻写一份默认值，下次至少能读到结构正确的东西 */
        do_save(p, now_ms);
        return;
    }

    restored = unpack(p, data, len);
    if (restored < 0)
    {
        /*
         * 数据存在但读不懂（版本不对、结构损坏、SOC 锚点越界）。
         * 回默认值并重写。此时 SOC 由调用方的 bms_soc_init 给过默认值，
         * 靠 bms_soc_import 的拒绝语义保持原样，这里不再动它。
         */
        p->params = *def;
        do_save(p, now_ms);
        return;
    }

    p->last_valid = 1;
    p->last_sig = state_signature(p);
    p->last_save_ms = now_ms;
    p->loaded = 1;
}

int bms_persist_boot(bms_persist_t *p, nvm_store_t *nvm, const nvm_dev_t *dev,
                     int reset, dtc_store_t *dtcs, bms_soc_t *soc, bms_soh_t *soh,
                     const bms_persist_params_t *def, uint32_t now_ms)
{
    if (p == 0 || nvm == 0 || dev == 0 || dtcs == 0 || soc == 0 || soh == 0 || def == 0)
        return -1;

    if (dev->erase == 0 || dev->read == 0 || dev->write == 0)
        return -1;

    if (reset && dev->erase(dev->ctx, 0, dev->size) != 0)
        return -1;

    if (nvm_store_mount(nvm, dev) != 0)
        return -1;

    persist_mount(p, nvm, dtcs, soc, soh, def, now_ms);

    /*
     * 恢复完成，本次上电才算一个新的操作循环。
     *
     * 必须在 import 之后：import 会把 cycle 覆盖成存储里的值，
     * 先推进再恢复的话刚加的那一次就被抹掉了 —— 表现为「重启后循环号永远是 1」。
     * 顺序耦合，所以收在这里，不留给调用方。
     */
    dtc_operation_cycle(dtcs);

    return 0;
}

int bms_persist_flush(bms_persist_t *p, uint32_t now_ms)
{
    if (p == 0 || p->nvm == 0 || p->soc == 0)
        return -1;

    if (p->last_valid && state_signature(p) == p->last_sig)
        return 0;

    /* 变化确实有，但离上次写入太近，等下一轮 */
    if (p->last_valid &&
        (uint32_t)(now_ms - p->last_save_ms) < BMS_PERSIST_MIN_INTERVAL_MS)
        return 0;

    return do_save(p, now_ms);
}

int bms_persist_save_now(bms_persist_t *p, uint32_t now_ms)
{
    if (p == 0 || p->nvm == 0 || p->soc == 0)
        return -1;

    return do_save(p, now_ms);
}
