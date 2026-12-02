/*
 * bms_persist_test.c —— 跨复位状态
 *
 * 用文件模拟参数区，把「上电 → 运行 → 断电 → 再上电」跑成真实的两段进程内序列：
 * 每次 board_boot 都新建 nvm_store / dtc_store / bms_soc，只保留磁盘上的字节，
 * 这样测的是「断电后还能不能接上」，而不是内存里换个指针。
 *
 * 覆盖：
 *   1. 首次上电写默认值
 *   2. SOC 锚点跨复位（不是重置成 80%）
 *   3. 操作循环号跨复位递增（不是回到 1）
 *   4. 故障条目跨复位
 *   5. 版本不符 / 截断 / 锚点越界 → 整份拒绝并回默认
 *   6. 写频率：签名不变不写、间隔不到不写
 *   7. reset 擦除
 */
#include <stdio.h>
#include <string.h>
#include <unistd.h>

#include "bms_dtc.h"
#include "bms_persist.h"
#include "bms_soc.h"
#include "nvm_file.h"

#define NVM_PATH "test/.persist.bin"
#define NVM_SIZE 4096u

static int g_fail;
static int g_total;

static void check(int cond, const char *what, long got, long want)
{
    g_total++;
    if (!cond)
    {
        g_fail++;
        printf("  [FAIL] %s (got %ld, want %ld)\n", what, got, want);
    }
}

static void fresh_file(void)
{
    unlink(NVM_PATH);
}

typedef struct
{
    nvm_file_ctx_t file;
    nvm_store_t    nvm;
    dtc_store_t    dtcs;
    bms_soc_t      soc;
    bms_persist_t  persist;
} board_t;

/*
 * 一次上电：开参数区 → 建故障存储器 → SOC 从默认 80% 起 → 引导恢复。
 * SOC 先 init 再 boot 是有意的：没有有效数据时就用 init 的默认值，
 * 有数据时由 bms_soc_import 覆盖。
 */
static int board_boot(board_t *b, int reset, uint32_t now_ms)
{
    dtc_config_t dcfg;
    bms_soc_cfg_t scfg;
    bms_persist_params_t def;

    memset(b, 0, sizeof(*b));

    if (nvm_file_open(&b->file, NVM_PATH, NVM_SIZE) != 0)
        return -1;

    bms_dtc_default_config(&dcfg);
    if (dtc_init(&b->dtcs, &dcfg) != 0)
        return -1;

    bms_soc_default_cfg(&scfg);
    bms_soc_init(&b->soc, &scfg, 100000, 5, 800);

    def.ov_mv = 4250;

    return bms_persist_boot(&b->persist, &b->nvm, nvm_file_dev(&b->file),
                            reset, &b->dtcs, &b->soc, &def, now_ms);
}

static void board_shutdown(board_t *b, uint32_t now_ms)
{
    (void)bms_persist_save_now(&b->persist, now_ms);
    nvm_file_close(&b->file);
}

static void write_raw_blob(const uint8_t *buf, uint16_t len)
{
    nvm_file_ctx_t f;
    nvm_store_t st;

    if (nvm_file_open(&f, NVM_PATH, NVM_SIZE) != 0)
        return;

    if (nvm_store_mount(&st, nvm_file_dev(&f)) == 0)
        (void)nvm_store_save(&st, buf, len);

    nvm_file_close(&f);
}

static void put_u16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

static void put_u32(uint8_t *p, uint32_t v)
{
    for (int i = 0; i < 4; i++)
        p[i] = (uint8_t)((v >> (8 * i)) & 0xFFu);
}

static void test_first_boot(void)
{
    board_t b;

    printf("\nFirst boot\n");
    fresh_file();

    check(board_boot(&b, 0, 1000) == 0, "boot succeeds", 0, 0);
    check(b.persist.writes == 1, "writes defaults immediately", b.persist.writes, 1);
    check(b.persist.loaded == 0, "nothing was restored", b.persist.loaded, 0);
    check(bms_soc_get(&b.soc) == 800, "soc stays at init default",
          bms_soc_get(&b.soc), 800);
    check(b.dtcs.cycle == 1, "one operation cycle", b.dtcs.cycle, 1);

    board_shutdown(&b, 2000);
}

static void test_soc_survives(void)
{
    board_t b;
    uint32_t pack = 5 * 3300;

    printf("\nSOC across power cycle\n");
    fresh_file();

    board_boot(&b, 0, 1000);

    /* 10 A 放电 1 小时 = 10 Ah，100 Ah 的 10% → 800 - 100 = 700 */
    for (int i = 0; i < 3600; i++)
        bms_soc_step(&b.soc, -10000, pack, 250, 1000);

    check(bms_soc_get(&b.soc) == 700, "soc after discharge", bms_soc_get(&b.soc), 700);
    check(b.soc.corrections == 0, "no OCV correction while loaded",
          b.soc.corrections, 0);

    board_shutdown(&b, 2000);

    /* 重新上电，所有内存状态重新构造，只剩磁盘 */
    {
        board_t b2;

        check(board_boot(&b2, 0, 3000) == 0, "reboot succeeds", 0, 0);
        check(b2.persist.loaded == 1, "recognised stored data", b2.persist.loaded, 1);
        check(bms_soc_get(&b2.soc) == 700, "soc restored exactly",
              bms_soc_get(&b2.soc), 700);
        check(b2.soc.soc0_permille == 800, "anchor restored, not recomputed",
              b2.soc.soc0_permille, 800);
        check(b2.soc.charge_ma_ms == b.soc.charge_ma_ms, "charge restored",
              (long)b2.soc.charge_ma_ms, (long)b.soc.charge_ma_ms);
        check(b2.dtcs.cycle == 2, "cycle advanced to 2", b2.dtcs.cycle, 2);

        board_shutdown(&b2, 4000);
    }
}

static void test_dtc_survives(void)
{
    board_t b;

    printf("\nFault entries across power cycle\n");
    fresh_file();

    board_boot(&b, 0, 1000);

    /*
     * dtc_init 会为定义表里每个码预建一条运行态（0x19 0A 要返回「支持的码」
     * 而不是「有故障的码」），所以看 count 没有意义，要看状态位。
     */
    check(dtc_count_by_mask(&b.dtcs, DTC_STATUS_PENDING) == 0,
          "nothing pending before report", 0, 0);

    check(dtc_report(&b.dtcs, 0x00A001u, 1, 1100) >= 0, "report accepted", 0, 0);
    check(dtc_count_by_mask(&b.dtcs, DTC_STATUS_PENDING) == 1,
          "one pending fault",
          dtc_count_by_mask(&b.dtcs, DTC_STATUS_PENDING), 1);

    board_shutdown(&b, 2000);

    {
        board_t b2;
        const dtc_entry_t *e;

        board_boot(&b2, 0, 3000);

        check(dtc_count_by_mask(&b2.dtcs, DTC_STATUS_PENDING) == 1,
              "pending fault survived",
              dtc_count_by_mask(&b2.dtcs, DTC_STATUS_PENDING), 1);

        e = dtc_find(&b2.dtcs, 0x00A001u);
        check(e != 0, "fault code found", 0, 0);
        if (e != 0)
        {
            check(e->occurrence == 1, "occurrence counter kept", e->occurrence, 1);
            check((e->status & DTC_STATUS_PENDING) != 0, "still pending",
                  e->status, DTC_STATUS_PENDING);
        }

        check(b2.dtcs.cycle == 2, "cycle continues from stored value",
              b2.dtcs.cycle, 2);

        board_shutdown(&b2, 4000);
    }

    /* 第三次上电，循环号必须继续往上走而不是被恢复值盖回去 */
    {
        board_t b3;

        board_boot(&b3, 0, 5000);
        check(b3.dtcs.cycle == 3, "cycle increments every boot", b3.dtcs.cycle, 3);
        board_shutdown(&b3, 6000);
    }
}

static void test_bad_version(void)
{
    board_t b;
    uint8_t blob[8];

    printf("\nUnknown layout version\n");
    fresh_file();

    board_boot(&b, 0, 1000);
    board_shutdown(&b, 2000);

    /* 版本 0x7F 读不懂：整份拒绝，回到默认并重写 */
    memset(blob, 0, sizeof(blob));
    blob[0] = 0x7Fu;
    put_u16(&blob[1], 16);

    write_raw_blob(blob, sizeof(blob));

    check(board_boot(&b, 0, 3000) == 0, "boot still succeeds", 0, 0);
    check(bms_soc_get(&b.soc) == 800, "soc fell back to default",
          bms_soc_get(&b.soc), 800);
    check(dtc_count_by_mask(&b.dtcs, DTC_STATUS_PENDING) == 0,
          "nothing pending", 0, 0);
    check(b.dtcs.cycle == 1, "cycle starts over", b.dtcs.cycle, 1);

    board_shutdown(&b, 4000);
}

static void test_truncated(void)
{
    board_t b;
    uint8_t blob[40];

    printf("\nTruncated blob\n");
    fresh_file();

    board_boot(&b, 0, 1000);
    board_shutdown(&b, 2000);

    /*
     * 头部声明 soc 16 + params 4 + dtc 10，实际只给到 dtc 的开始。
     * 半份数据比没有更危险，必须整份拒绝。
     */
    memset(blob, 0, sizeof(blob));
    blob[0] = 1;
    put_u16(&blob[1], 16);
    put_u32(&blob[3], 500);
    put_u32(&blob[19], 4);
    put_u32(&blob[21], 4250);
    put_u16(&blob[25], 10);          /* 声明 10 字节故障数据，实际没有 */

    write_raw_blob(blob, 27);

    check(board_boot(&b, 0, 3000) == 0, "boot succeeds", 0, 0);
    check(bms_soc_get(&b.soc) == 800, "truncated data ignored",
          bms_soc_get(&b.soc), 800);

    board_shutdown(&b, 4000);
}

static void test_bad_anchor(void)
{
    board_t b;
    uint8_t blob[64];

    printf("\nOut-of-range SOC anchor\n");
    fresh_file();

    board_boot(&b, 0, 1000);
    board_shutdown(&b, 2000);

    /* 锚点 5000‰ 不可能存在。带入这种值会让 SOC 一直钳在 1000 */
    memset(blob, 0, sizeof(blob));
    blob[0] = 1;
    put_u16(&blob[1], 16);
    put_u32(&blob[3], 5000);
    put_u32(&blob[19], 4);
    put_u32(&blob[21], 4250);

    write_raw_blob(blob, 25);

    check(board_boot(&b, 0, 3000) == 0, "boot succeeds", 0, 0);
    check(bms_soc_get(&b.soc) == 800, "impossible anchor rejected",
          bms_soc_get(&b.soc), 800);

    board_shutdown(&b, 4000);
}

static void test_write_throttle(void)
{
    board_t b;

    printf("\nWrite throttling\n");
    fresh_file();

    board_boot(&b, 0, 1000);

    check(bms_persist_flush(&b.persist, 1500) == 0, "no change, no write", 0, 0);

    /* 攒够 1‰ 的电荷：100 Ah 的 1‰ = 3600 × 100000 mA·ms */
    b.soc.charge_ma_ms += 3600LL * 100000LL;

    check(bms_persist_flush(&b.persist, 1500) == 0,
          "changed but interval not reached", 0, 0);

    check(bms_persist_flush(&b.persist, 3500) == 1,
          "written after interval", 1, 1);

    check(bms_persist_flush(&b.persist, 3600) == 0,
          "same state again, no write", 0, 0);

    /* 不到 1‰ 的变化不触发落盘 */
    b.soc.charge_ma_ms += 1000;
    check(bms_persist_flush(&b.persist, 8000) == 0,
          "sub-permille change ignored", 0, 0);

    board_shutdown(&b, 9000);
}

static void test_reset(void)
{
    board_t b;

    printf("\nReset to factory\n");
    fresh_file();

    board_boot(&b, 0, 1000);
    for (int i = 0; i < 1800; i++)
        bms_soc_step(&b.soc, -10000, 5 * 3300, 250, 1000);
    board_shutdown(&b, 2000);

    check(board_boot(&b, 1, 3000) == 0, "reset boot succeeds", 0, 0);
    check(bms_soc_get(&b.soc) == 800, "soc back to default",
          bms_soc_get(&b.soc), 800);
    check(b.dtcs.cycle == 1, "cycle back to 1", b.dtcs.cycle, 1);

    board_shutdown(&b, 4000);
}

int main(void)
{
    printf("=== bms_persist_test ===\n");

    test_first_boot();
    test_soc_survives();
    test_dtc_survives();
    test_bad_version();
    test_truncated();
    test_bad_anchor();
    test_write_throttle();
    test_reset();

    fresh_file();

    printf("\nResult: %d checks, %d failed\n", g_total, g_fail);
    return g_fail == 0 ? 0 : 1;
}
