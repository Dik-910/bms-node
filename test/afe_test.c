/*
 * afe_test.c —— AFE 抽象层与 BQ769x0 驱动
 *
 * 测的是 afe_bq769.c 里的真实驱动：它对着 afe_sim 的寄存器模型跑完整流程，
 * 包括 CRC 帧构造与校验、14 位 ADC 换算、NTC 查表、FET 位操作、错误路径。
 * 板子到了只需换 xfer，这份测试里的断言全部继续有效。
 *
 * 五个层次：
 *   1. CRC8 对标准校验向量
 *   2. 初始化读到出厂校准值、写入的保护配置真的落到寄存器
 *   3. 物理量换算（电压 / 整包 / 电流 / 温度）
 *   4. 位操作不能误伤相邻位（FET 与 CC_EN 在同一个字节里）
 *   5. 错误路径：CRC 错帧必须被拒、器件不应答必须报错
 */
#include <stdio.h>
#include <string.h>

#include "afe_bq769.h"
#include "afe_sim.h"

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

static long diff(long a, long b)
{
    long d = a - b;

    return (d < 0) ? -d : d;
}

/* 建一套「驱动 + 模型」的完整环境 */
typedef struct
{
    afe_sim_t   sim;
    afe_bq769_t drv;
    bms_afe_t   afe;
} rig_t;

static int rig_setup(rig_t *r, uint8_t cells)
{
    afe_sim_init(&r->sim, cells);

    if (afe_bq769_bind(&r->drv, afe_sim_i2c(), &r->sim, cells) != BMS_AFE_OK)
        return -1;

    return bms_afe_init(&r->afe, afe_bq769_ops(), &r->drv);
}

static void test_crc(void)
{
    static const uint8_t v[] = "123456789";
    uint8_t c;

    printf("\nCRC8\n");

    c = afe_bq769_crc8(v, 9);
    check(c == 0xF4, "standard check vector -> 0xF4", c, 0xF4);

    check(afe_bq769_crc8(v, 0) == 0x00, "empty input -> 0", 0, 0);
    check(afe_bq769_crc8(0, 5) == 0x00, "null pointer -> 0", 0, 0);
}

static void test_bind(void)
{
    afe_sim_t sim;
    afe_bq769_t d;

    printf("\nBind argument checks\n");

    afe_sim_init(&sim, 5);

    check(afe_bq769_bind(0, afe_sim_i2c(), &sim, 5) == BMS_AFE_E_ARG,
          "null driver rejected", 0, 0);
    check(afe_bq769_bind(&d, 0, &sim, 5) == BMS_AFE_E_ARG,
          "null transport rejected", 0, 0);
    check(afe_bq769_bind(&d, afe_sim_i2c(), &sim, 0) == BMS_AFE_E_ARG,
          "zero cells rejected", 0, 0);
    check(afe_bq769_bind(&d, afe_sim_i2c(), &sim, BMS_AFE_MAX_CELLS + 1) == BMS_AFE_E_ARG,
          "too many cells rejected", 0, 0);
    check(afe_bq769_bind(&d, afe_sim_i2c(), &sim, 5) == BMS_AFE_OK,
          "valid bind accepted", 0, 0);

    /* 未 init 就读，必须拒绝而不是读到垃圾 */
    {
        bms_afe_sample_t s;

        check(bms_afe_read(&(bms_afe_t){ afe_bq769_ops(), &d }, &s) == BMS_AFE_E_ARG,
              "read before init rejected", 0, 0);
    }
}

static void test_init(void)
{
    rig_t r;
    int rc;

    printf("\nInitialisation\n");

    rc = rig_setup(&r, 5);
    check(rc == BMS_AFE_OK, "init succeeds", rc, 0);
    check(r.drv.ready == 1, "driver marked ready", r.drv.ready, 1);

    /*
     * 增益与偏移来自芯片的只读寄存器（0x04/0xA0 → 365+8+5 = 378）。
     * 驱动写死 378 也能过这一条，所以下面还要换一组校准值再测一次。
     */
    check(r.drv.gain_uv == 378, "gain read from factory cal", r.drv.gain_uv, 378);
    check(r.drv.offset_mv == 44, "offset read from factory cal", r.drv.offset_mv, 44);

    check(r.sim.ctrl1 == (BQ_CTRL1_ADC_EN | BQ_CTRL1_TEMP_SEL),
          "ADC and external temp enabled", r.sim.ctrl1, 0x18);

    /* 初始化不该替业务合闸：上电瞬间电池状态还不知道 */
    check(r.sim.ctrl2 == BQ_CTRL2_CC_EN,
          "FETs stay off after init", r.sim.ctrl2, 0x40);

    check(r.sim.cc_cfg == BQ_CC_CFG_VALUE, "coulomb counter configured",
          r.sim.cc_cfg, BQ_CC_CFG_VALUE);

    check(r.sim.regs[BQ_REG_OV_TRIP] == afe_bq769_ov_trip(&r.drv, 4250),
          "OV trip written", r.sim.regs[BQ_REG_OV_TRIP], 0);
    check(r.sim.regs[BQ_REG_UV_TRIP] == afe_bq769_uv_trip(&r.drv, 2800),
          "UV trip written", r.sim.regs[BQ_REG_UV_TRIP], 0);
}

static void test_factory_cal(void)
{
    rig_t r;

    printf("\nFactory calibration is not hard-coded\n");

    afe_sim_init(&r.sim, 5);

    /* 另一片芯片：GAIN1 的 bit[3:2] = 10、GAIN2 的 bit[7:5] = 001 → 382 µV */
    r.sim.regs[BQ_REG_ADCGAIN1] = 0x08u;
    r.sim.regs[BQ_REG_ADCGAIN2] = 0x20u;

    afe_bq769_bind(&r.drv, afe_sim_i2c(), &r.sim, 5);
    bms_afe_init(&r.afe, afe_bq769_ops(), &r.drv);

    check(r.drv.gain_uv == 382, "gain follows ADCGAIN bits", r.drv.gain_uv, 382);

    {
        bms_afe_sample_t s;

        afe_sim_set_cell(&r.sim, 0, 3300);
        check(bms_afe_read(&r.afe, &s) == BMS_AFE_OK, "read ok", 0, 0);
        check(diff(s.cell_mv[0], 3300) <= 2, "cell 1 with new gain",
              s.cell_mv[0], 3300);
    }
}

static void test_cells(void)
{
    rig_t r;
    bms_afe_sample_t s;

    printf("\nCell voltages\n");

    rig_setup(&r, 5);

    afe_sim_set_cell(&r.sim, 0, 3310);
    afe_sim_set_cell(&r.sim, 1, 3290);
    afe_sim_set_cell(&r.sim, 2, 3300);
    afe_sim_set_cell(&r.sim, 3, 3280);
    afe_sim_set_cell(&r.sim, 4, 3320);

    check(bms_afe_read(&r.afe, &s) == BMS_AFE_OK, "read ok", 0, 0);
    check(s.cells == 5, "five cells reported", s.cells, 5);

    for (int i = 0; i < 5; i++)
    {
        uint16_t want = r.sim.cell_mv[i];

        check(diff(s.cell_mv[i], want) <= 2, "cell voltage within 2 mV",
              s.cell_mv[i], want);
    }

    /* 最低与最高必须能被区分出来，否则均衡判据无从谈起 */
    check(s.cell_mv[3] < s.cell_mv[4], "min and max distinguishable",
          s.cell_mv[3], s.cell_mv[4]);
}

static void test_pack(void)
{
    rig_t r;
    bms_afe_sample_t s;
    uint32_t sum = 0;

    printf("\nPack voltage\n");

    rig_setup(&r, 5);

    for (int i = 0; i < 5; i++)
    {
        afe_sim_set_cell(&r.sim, i, (uint16_t)(3300 + i * 10));
        sum += r.sim.cell_mv[i];
    }

    bms_afe_read(&r.afe, &s);

    /*
     * 整包寄存器存的是 1/4 值，且偏移按串数累加。
     * 误差上限：1 LSB = 4 × gain ≈ 1.5 mV，加偏移取整。
     */
    check(diff(s.pack_mv, sum) <= 8, "pack equals sum of cells", s.pack_mv, sum);
}

static void test_pack_13s(void)
{
    rig_t r;
    bms_afe_sample_t s;
    uint32_t sum = 0;

    printf("\nPack voltage on a 13-cell stack\n");

    rig_setup(&r, 13);

    for (int i = 0; i < 13; i++)
    {
        afe_sim_set_cell(&r.sim, (uint8_t)i, 3300);
        sum += 3300;
    }

    check(bms_afe_read(&r.afe, &s) == BMS_AFE_OK, "read ok", 0, 0);
    check(s.cells == 13, "thirteen cells reported", s.cells, 13);

    /*
     * 整包寄存器是 16 位。若按 14 位处理，42.9 V 会截到 16383，
     * 读回来只有 25.3 V，上电就欠压保护。5 串的用例看不出这个错，
     * 因为 16.5 V 对应的码刚好在 14 位范围内。
     */
    check(diff(s.pack_mv, sum) <= 10, "pack covers the whole stack",
          s.pack_mv, sum);

    /* 单节仍应是 14 位，13 串不会让单节路径溢出 */
    check(diff(s.cell_mv[0], 3300) <= 2, "cell still 14-bit", s.cell_mv[0], 3300);
}

static void test_current(void)
{
    rig_t r;
    bms_afe_sample_t s;

    printf("\nCurrent\n");

    rig_setup(&r, 5);

    afe_sim_set_current(&r.sim, 12000);
    bms_afe_read(&r.afe, &s);
    check(diff(s.current_ma, 12000) <= 5, "charging current positive",
          s.current_ma, 12000);

    afe_sim_set_current(&r.sim, -8000);
    bms_afe_read(&r.afe, &s);
    check(diff(s.current_ma, -8000) <= 5, "discharging current negative",
          s.current_ma, -8000);

    afe_sim_set_current(&r.sim, 0);
    bms_afe_read(&r.afe, &s);
    check(s.current_ma == 0, "zero current", s.current_ma, 0);

    /*
     * 换分流电阻：同样 12000 mA，5 mΩ 的计数值是 20 mΩ 的 4 倍。
     * 驱动若把电阻写死，这一条会失败。
     */
    r.drv.shunt_mohm = 20;
    afe_sim_set_current(&r.sim, 12000);
    r.sim.shunt_mohm = 20;
    bms_afe_read(&r.afe, &s);
    check(diff(s.current_ma, 12000) <= 5, "current follows shunt value",
          s.current_ma, 12000);
}

static void test_temp(void)
{
    rig_t r;
    bms_afe_sample_t s;

    printf("\nTemperature\n");

    rig_setup(&r, 5);

    afe_sim_set_ts1_mv(&r.sim, 1650);     /* 10 k : 10 k → 25 ℃ */
    bms_afe_read(&r.afe, &s);
    check(diff(s.temp_dc, 250) <= 3, "25.0 C at mid divider", s.temp_dc, 250);

    afe_sim_set_ts1_mv(&r.sim, 3014);     /* 冷端，阻值最大 */
    bms_afe_read(&r.afe, &s);
    check(diff(s.temp_dc, -200) <= 5, "-20.0 C at cold end", s.temp_dc, -200);

    afe_sim_set_ts1_mv(&r.sim, 657);      /* 热端 */
    bms_afe_read(&r.afe, &s);
    check(diff(s.temp_dc, 600) <= 5, "60.0 C at hot end", s.temp_dc, 600);

    /* 热敏电阻开路：分压接近 3.3 V，必须饱和到冷端而不是回绕成正温度 */
    afe_sim_set_ts1_mv(&r.sim, 3300);
    bms_afe_read(&r.afe, &s);
    check(s.temp_dc <= -195, "open thermistor saturates cold", s.temp_dc, -200);
}

static void test_fet(void)
{
    rig_t r;

    printf("\nFET control\n");

    rig_setup(&r, 5);

    check(bms_afe_set_fet(&r.afe, 1, 1) == BMS_AFE_OK, "both on", 0, 0);
    check(r.sim.ctrl2 == 0x43u, "CHG|DSG|CC_EN", r.sim.ctrl2, 0x43);

    /* 关管子时不能把 CC_EN 一起清掉，否则电流会突然读成 0 */
    check(bms_afe_set_fet(&r.afe, 0, 0) == BMS_AFE_OK, "both off", 0, 0);
    check(r.sim.ctrl2 == BQ_CTRL2_CC_EN, "CC_EN survives FET off",
          r.sim.ctrl2, 0x40);

    check(bms_afe_set_fet(&r.afe, 1, 0) == BMS_AFE_OK, "charge only", 0, 0);
    check(r.sim.ctrl2 == (BQ_CTRL2_CC_EN | BQ_CTRL2_CHG_ON),
          "charge only bit pattern", r.sim.ctrl2, 0x41);
}

static void test_faults(void)
{
    rig_t r;
    bms_afe_sample_t s;
    uint16_t bits = 0;

    printf("\nHardware fault flags\n");

    rig_setup(&r, 5);

    afe_sim_set_faults(&r.sim, BMS_AFE_F_OV | BMS_AFE_F_OCD);

    bms_afe_read(&r.afe, &s);
    check(s.faults == (BMS_AFE_F_OV | BMS_AFE_F_OCD), "faults come with sample",
          s.faults, 0x05);

    check(bms_afe_read_faults(&r.afe, &bits) == BMS_AFE_OK, "read faults", 0, 0);
    check(bits == 0x05u, "OV|OCD reported", bits, 0x05);

    check(bms_afe_clear_faults(&r.afe) == BMS_AFE_OK, "clear faults", 0, 0);
    bms_afe_read_faults(&r.afe, &bits);
    check(bits == 0, "faults cleared", bits, 0);
}

static void test_crc_error(void)
{
    rig_t r;
    uint8_t v = 0;
    int rc;

    printf("\nCorrupted frame\n");

    rig_setup(&r, 5);

    r.sim.crc_fault = 1;
    rc = afe_bq769_read_reg(&r.drv, BQ_REG_SYS_STAT, &v);

    check(rc == BMS_AFE_E_CRC, "bad CRC rejected", rc, BMS_AFE_E_CRC);
    check(r.drv.crc_errors == 1, "error counter incremented", r.drv.crc_errors, 1);

    /* 篡改只发生一次，下一帧应当恢复正常 */
    check(afe_bq769_read_reg(&r.drv, BQ_REG_SYS_STAT, &v) == BMS_AFE_OK,
          "next frame accepted", 0, 0);
}

static void test_power_off(void)
{
    rig_t r;
    int rc;

    printf("\nDevice not responding\n");

    afe_sim_init(&r.sim, 5);
    r.sim.powered = 0;

    afe_bq769_bind(&r.drv, afe_sim_i2c(), &r.sim, 5);
    rc = bms_afe_init(&r.afe, afe_bq769_ops(), &r.drv);

    check(rc == BMS_AFE_E_IO, "init reports IO error", rc, BMS_AFE_E_IO);
    check(r.drv.ready == 0, "driver not marked ready", r.drv.ready, 0);
}

static void test_trip(void)
{
    rig_t r;
    uint8_t t;
    uint16_t back;

    printf("\nProtection threshold conversion\n");

    rig_setup(&r, 5);

    /*
     * 编码是「14 位 ADC 码的中间 8 位」：高 2 位固定 10（OV）/ 01（UV），
     * 低 4 位固定 1000（OV）/ 0000（UV），寄存器只装 [11:4]。
     *
     * 4.25 V、gain 378 µV、offset 44 mV：
     *   adc14 = (4250 − 44) × 1000 / 378 = 11127 = 0x2B77
     *   OV_T  = (0x2B77 >> 4) & 0xFF = 0xB7 = 183
     *   回算  = 0x2008 | (0xB7 << 4) = 0x2B78 → 4250 mV
     */
    t = afe_bq769_ov_trip(&r.drv, 4250);
    check(t == 0xB7, "4.25 V maps to 0xB7", t, 0xB7);

    back = afe_bq769_ov_mv(&r.drv, t);
    check(diff(back, 4250) <= 4, "OV round trip within half a step", back, 4250);

    /*
     * 默认值自洽性：0xAC 是芯片出厂默认，对应约 4.18 V。
     * 这一条能同时验证基址与步进两件事 —— 只对一个的话数值会差很远。
     */
    back = afe_bq769_ov_mv(&r.drv, 0xAC);
    check(diff(back, 4184) <= 4, "factory default 0xAC is ~4.18 V", back, 4184);

    /* UV 的基址不同：高 2 位是 01，同一组 gain/offset 下编码不能照抄 OV */
    t = afe_bq769_uv_trip(&r.drv, 2800);
    back = afe_bq769_uv_mv(&r.drv, t);
    check(diff(back, 2800) <= 8, "UV round trip within a step", back, 2800);

    /*
     * 超出可编码区间的电压必须钳住而不是回绕：
     * OV 上限 0x2FFF 约 4690 mV，5.0 V 压根表示不了。
     */
    check(afe_bq769_ov_trip(&r.drv, 5000) == 0xFF, "above range saturates",
          afe_bq769_ov_trip(&r.drv, 5000), 0xFF);
    check(afe_bq769_ov_trip(&r.drv, 2000) == 0x00, "below range saturates",
          afe_bq769_ov_trip(&r.drv, 2000), 0x00);
}

static void test_balance(void)
{
    rig_t r;

    printf("\nCell balancing registers\n");

    rig_setup(&r, 13);

    /* 第 1、3 节：bit0 与 bit2，不相邻 */
    check(bms_afe_set_balance(&r.afe, 0x0005) == BMS_AFE_OK, "cells 1 and 3", 0, 0);
    check(r.sim.regs[BQ_REG_CELLBAL1] == 0x05, "CELLBAL1 written",
          r.sim.regs[BQ_REG_CELLBAL1], 0x05);
    check(r.drv.balance == 0x0005, "shadow updated", r.drv.balance, 0x0005);

    check(bms_afe_set_balance(&r.afe, 0) == BMS_AFE_OK, "all off", 0, 0);
    check(r.sim.regs[BQ_REG_CELLBAL1] == 0x00, "CELLBAL1 cleared",
          r.sim.regs[BQ_REG_CELLBAL1], 0x00);

    /*
     * 超过 5 节时分散到 CELLBAL1/2/3，每 5 节一个字节。
     * 0x0842 = bit1 + bit6 + bit11，三个寄存器各得 0x02。
     */
    check(bms_afe_set_balance(&r.afe, 0x0842) == BMS_AFE_OK, "cells 2/7/12", 0, 0);
    check(r.sim.regs[BQ_REG_CELLBAL1] == 0x02, "CELLBAL1 slice",
          r.sim.regs[BQ_REG_CELLBAL1], 0x02);
    check(r.sim.regs[BQ_REG_CELLBAL2] == 0x02, "CELLBAL2 slice",
          r.sim.regs[BQ_REG_CELLBAL2], 0x02);
    check(r.sim.regs[BQ_REG_CELLBAL3] == 0x02, "CELLBAL3 slice",
          r.sim.regs[BQ_REG_CELLBAL3], 0x02);

    /*
     * 相邻两节必须被拒：BQ769x0 的相邻单体共用采样引脚，
     * 同时导通等于把两节短接。这条不能靠调用方自觉。
     */
    check(bms_afe_set_balance(&r.afe, 0x0003) == BMS_AFE_E_ARG,
          "adjacent cells rejected", BMS_AFE_E_ARG, BMS_AFE_E_ARG);

    /* 掩码不能越过实际串数：13 节只允许 bit0..12 */
    check(bms_afe_set_balance(&r.afe, 0x2000) == BMS_AFE_E_ARG,
          "bit beyond the pack rejected", BMS_AFE_E_ARG, BMS_AFE_E_ARG);

    /* 被拒的写入不能留下副作用 */
    check(r.drv.balance == 0x0842, "shadow unchanged after reject",
          r.drv.balance, 0x0842);
}

static void test_ship_and_wake(void)
{
    rig_t r;
    bms_afe_board_t board;
    uint8_t v = 0;

    printf("\nShip mode and wake-up\n");

    /* 没有 WKUP 引脚时，唤醒必须明确失败而不是假装成功 */
    rig_setup(&r, 5);
    check(bms_afe_wake(&r.afe) == BMS_AFE_E_ARG, "wake needs a pin",
          bms_afe_wake(&r.afe), BMS_AFE_E_ARG);

    afe_sim_init(&r.sim, 5);
    board = afe_sim_board(&r.sim);
    afe_bq769_bind(&r.drv, afe_sim_i2c(), &r.sim, 5);
    afe_bq769_set_board(&r.drv, &board);

    check(bms_afe_init(&r.afe, afe_bq769_ops(), &r.drv) == BMS_AFE_OK,
          "init with board hook", 0, 0);
    check(r.sim.wake_pulses == 0, "no pulse needed while awake",
          r.sim.wake_pulses, 0);

    check(bms_afe_ship(&r.afe) == BMS_AFE_OK, "ship accepted", 0, 0);
    check(r.sim.powered == 0, "chip is off", r.sim.powered, 0);
    check(r.drv.ready == 0, "driver no longer ready", r.drv.ready, 0);
    check(afe_bq769_read_reg(&r.drv, BQ_REG_SYS_STAT, &v) == BMS_AFE_E_IO,
          "no response while off", BMS_AFE_E_IO, BMS_AFE_E_IO);

    check(bms_afe_wake(&r.afe) == BMS_AFE_OK, "wake accepted", 0, 0);
    check(r.sim.powered == 1, "chip is back", r.sim.powered, 1);
    check(r.sim.wake_pulses == 1, "exactly one pulse", r.sim.wake_pulses, 1);
    check(r.drv.ready == 0, "wake alone does not configure", r.drv.ready, 0);

    check(bms_afe_init(&r.afe, afe_bq769_ops(), &r.drv) == BMS_AFE_OK,
          "re-init after wake", 0, 0);
    check(r.drv.ready == 1, "ready again", r.drv.ready, 1);
}

static void test_auto_wake_and_sequence(void)
{
    rig_t r;
    bms_afe_board_t board;

    printf("\nWake on demand and the unlock sequence\n");

    /* 从上电起芯片就在船模式里 */
    afe_sim_init(&r.sim, 5);
    r.sim.powered = 0;

    board = afe_sim_board(&r.sim);
    afe_bq769_bind(&r.drv, afe_sim_i2c(), &r.sim, 5);
    afe_bq769_set_board(&r.drv, &board);

    /*
     * 第一次读必然是 NACK。驱动应当自己补一次唤醒脉冲再重试，
     * 而不是把这个判断推给每个调用方。
     */
    check(bms_afe_init(&r.afe, afe_bq769_ops(), &r.drv) == BMS_AFE_OK,
          "init wakes a sleeping chip", 0, 0);
    check(r.sim.powered == 1, "chip woken by init", r.sim.powered, 1);
    check(r.sim.wake_pulses == 1, "one automatic pulse", r.sim.wake_pulses, 1);

    /*
     * 解锁序列必须完整。直接写第三步不该让芯片掉电 ——
     * 这正是「分三步」的全部意义：一次误写不能关断整包。
     */
    check(afe_bq769_write_reg(&r.drv, BQ_REG_SYS_CTRL1, 0x02) == BMS_AFE_OK,
          "partial sequence written", 0, 0);
    check(r.sim.powered == 1, "chip stays on after a partial sequence",
          r.sim.powered, 1);

    check(bms_afe_ship(&r.afe) == BMS_AFE_OK, "full sequence accepted", 0, 0);
    check(r.sim.powered == 0, "full sequence powers down", r.sim.powered, 0);
}


static void test_temp_multi(void)
{
    rig_t r;
    bms_afe_sample_t s;

    printf("\nMultiple thermistors\n");

    rig_setup(&r, 13);

    /* 默认只读 TS1：最低值与最高值相同 */
    bms_afe_read(&r.afe, &s);
    check(s.temps == 1, "one channel by default", s.temps, 1);
    check(s.temp_min_dc == s.temp_dc, "min equals max with one channel",
          s.temp_min_dc, s.temp_dc);

    /* 三路：25℃ / 45℃ / -5℃，最高与最低要分别取到 */
    check(afe_bq769_set_temps(&r.drv, 3) == BMS_AFE_OK, "three channels", 0, 0);
    afe_sim_set_ts_mv(&r.sim, 0, afe_bq769_temp_to_mv(250));
    afe_sim_set_ts_mv(&r.sim, 1, afe_bq769_temp_to_mv(450));
    afe_sim_set_ts_mv(&r.sim, 2, afe_bq769_temp_to_mv(-50));

    check(bms_afe_read(&r.afe, &s) == BMS_AFE_OK, "read ok", 0, 0);
    check(s.temps == 3, "three channels reported", s.temps, 3);
    check(diff(s.temp_dc, 450) <= 3, "max is the hot channel", s.temp_dc, 450);
    check(diff(s.temp_min_dc, -50) <= 3, "min is the cold channel", s.temp_min_dc, -50);

    /* 路数越界必须拒绝，不能越界读寄存器 */
    check(afe_bq769_set_temps(&r.drv, 0) == BMS_AFE_E_ARG, "zero rejected", 0, 0);
    check(afe_bq769_set_temps(&r.drv, 4) == BMS_AFE_E_ARG, "too many rejected", 0, 0);
}

int main(void)
{
    printf("=== afe_test ===\n");

    test_crc();
    test_bind();
    test_init();
    test_factory_cal();
    test_cells();
    test_pack();
    test_pack_13s();
    test_current();
    test_temp();
    test_temp_multi();
    test_fet();
    test_faults();
    test_balance();
    test_ship_and_wake();
    test_auto_wake_and_sequence();
    test_crc_error();
    test_power_off();
    test_trip();

    printf("\nResult: %d checks, %d failed\n", g_total, g_fail);
    return g_fail == 0 ? 0 : 1;
}
