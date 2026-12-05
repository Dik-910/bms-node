/*
 * afe_sim.c —— BQ769x0 寄存器模型（I2C 从机侧）
 */
#include "afe_sim.h"

#include <string.h>

/*
 * 模型的 CRC 用查表实现，驱动用逐位实现 —— 两套代码互相印证。
 * 只靠「两边都写错成一样」是测不出 CRC 错误的，
 * 所以两边都另外对标准校验向量 "123456789" → 0xF4 做断言。
 */
static uint8_t g_crc_table[256];
static int     g_crc_table_ready = 0;

static void crc_build_table(void)
{
    for (int i = 0; i < 256; i++)
    {
        uint8_t c = (uint8_t)i;

        for (int b = 0; b < 8; b++)
            c = (c & 0x80u) ? (uint8_t)((c << 1) ^ 0x07u) : (uint8_t)(c << 1);

        g_crc_table[i] = c;
    }

    g_crc_table_ready = 1;
}

static uint8_t sim_crc(uint8_t crc, uint8_t byte)
{
    if (!g_crc_table_ready)
        crc_build_table();

    return g_crc_table[crc ^ byte];
}

/* ---------------- 真值 -> 寄存器映像 ---------------- */

static uint16_t clamp14(int32_t v)
{
    if (v < 0)
        return 0;
    if (v > 0x3FFF)
        return 0x3FFF;

    return (uint16_t)v;
}

/*
 * 整包寄存器是 16 位，不是 14 位。
 *
 * 这一条容易搞错：单节与温度都是 14 位（高字节只有低 6 位有效），
 * 但整包要覆盖 15 串 60 V —— 14 位配 4×gain≈1.5 mV/LSB 只能到 24.8 V，
 * 5 串够用、10 串以上就不够了。按 16 位算，60 V 对应 39682，装得下。
 *
 * 按 14 位钳位时，13 串 42.9 V 会被截到 16383，读回来变成 25.3 V，
 * 后果是上电立刻欠压保护 —— 而且只在接了多串包时才出现。
 */
static uint16_t clamp16(int32_t v)
{
    if (v < 0)
        return 0;
    if (v > 0xFFFF)
        return 0xFFFF;

    return (uint16_t)v;
}

/* 校准值一律从寄存器取 —— 与真芯片一致，不给第二个真相来源 */
static int32_t sim_gain_uv(const afe_sim_t *s)
{
    uint32_t g1 = s->regs[BQ_REG_ADCGAIN1];
    uint32_t g2 = s->regs[BQ_REG_ADCGAIN2];

    return (int32_t)(365u + (((g1 & 0x0Cu) << 1) | ((g2 & 0xE0u) >> 5)));
}

static int32_t sim_offset_mv(const afe_sim_t *s)
{
    return (int32_t)(int8_t)s->regs[BQ_REG_ADCOFFSET];
}

static void sim_refresh(afe_sim_t *s)
{
    int32_t pack_mv = 0;
    int32_t adc;
    /* 增益由 ADCGAIN1/2 的 5 个位编码，范围 365..396，不可能为 0 */
    int32_t gain = sim_gain_uv(s);
    int32_t offset = sim_offset_mv(s);

    for (int i = 0; i < (int)s->cells; i++)
    {
        uint16_t code = clamp14(((int32_t)s->cell_mv[i] - offset) * 1000 / gain);

        s->regs[BQ_REG_VC1_HI + i * 2]     = (uint8_t)((code >> 8) & 0x3Fu);
        s->regs[BQ_REG_VC1_HI + i * 2 + 1] = (uint8_t)(code & 0xFFu);

        pack_mv += s->cell_mv[i];
    }

    /* 整包寄存器存的是 1/4 值，偏移按串数累加；寄存器本身是 16 位 */
    adc = (pack_mv - (int32_t)s->cells * offset) * 1000 / (4 * gain);
    {
        uint16_t code = clamp16(adc);

        s->regs[BQ_REG_BAT_HI]     = (uint8_t)(code >> 8);
        s->regs[BQ_REG_BAT_HI + 1] = (uint8_t)(code & 0xFFu);
    }

    /* 热敏电阻两端电压。三路连续排列，驱动可以一次读完 */
    for (uint8_t i = 0; i < BMS_AFE_MAX_TEMPS; i++)
    {
        uint16_t code = clamp14(s->ts_mv[i] * 1000 / gain);
        uint8_t reg = (uint8_t)(BQ_REG_TS1_HI + i * 2);

        s->regs[reg]     = (uint8_t)((code >> 8) & 0x3Fu);
        s->regs[reg + 1] = (uint8_t)(code & 0xFFu);
    }

    /* 库伦计数：驱动按瞬时电流解释，这里做反算 */
    {
        int64_t den = (int64_t)1000 * s->shunt_mohm;
        int64_t cc;

        if (den == 0)
            den = 1;

        cc = ((int64_t)s->current_ma * den + 4220) / 8440;
        if (cc > 32767)
            cc = 32767;
        if (cc < -32768)
            cc = -32768;

        s->regs[BQ_REG_CC_HI]     = (uint8_t)(((uint16_t)(int16_t)cc >> 8) & 0xFFu);
        s->regs[BQ_REG_CC_HI + 1] = (uint8_t)((uint16_t)(int16_t)cc & 0xFFu);
    }

    s->regs[BQ_REG_SYS_STAT] = s->faults;
}

/*
 * 船模式的解锁序列。分三步写 SYS_CTRL1，写错任何一步都从头开始。
 *
 * 模型必须在这个位置模拟掉电：否则「发序列」和「芯片真的关断」在测试里
 * 是两件事，驱动写错了也照样过。
 */
static void sim_shut_track(afe_sim_t *s, uint8_t val)
{
    if (val == (uint8_t)BQ_SHUT_SEQ_1)
    {
        s->shut_step = 1;
    }
    else if (val == (uint8_t)BQ_SHUT_SEQ_2 && s->shut_step == 1)
    {
        s->shut_step = 2;
    }
    else if (val == (uint8_t)BQ_SHUT_SEQ_3 && s->shut_step == 2)
    {
        s->powered = 0;          /* 掉电：之后所有 I2C 事务都不会被应答 */
        s->shut_step = 0;
    }
    else
    {
        s->shut_step = 0;        /* 序列被打断 */
    }
}

/* ---------------- 传输层 ---------------- */

static int sim_xfer(void *ctx, uint8_t addr7,
                    const uint8_t *tx, uint8_t tx_len,
                    uint8_t *rx, uint8_t rx_len)
{
    afe_sim_t *s = (afe_sim_t *)ctx;

    if (s == 0 || tx == 0 || tx_len == 0)
        return -1;

    /* 没上电就没人应答 —— 用来测驱动的错误路径 */
    if (!s->powered)
        return -1;

    if (addr7 != s->addr7)
        return -1;

    s->xfers++;

    /* 读：tx 只有一个寄存器地址，rx 是数据与 CRC 交替 */
    if (tx_len == 1 && rx != 0 && (rx_len % 2u) == 0u)
    {
        uint8_t reg = tx[0];
        uint8_t n = (uint8_t)(rx_len / 2u);
        uint8_t c = sim_crc(0, (uint8_t)((s->addr7 << 1) | 1u));

        sim_refresh(s);

        for (uint8_t i = 0; i < n; i++)
        {
            uint8_t d = s->regs[(uint8_t)(reg + i)];

            c = sim_crc(c, d);
            rx[i * 2]     = d;
            rx[i * 2 + 1] = c;
        }

        if (s->crc_fault > 0)
        {
            s->crc_fault--;
            rx[1] = (uint8_t)(rx[1] ^ 0xFFu);
        }

        return 0;
    }

    /* 写：tx = [reg, data, crc]，CRC 覆盖 8 位写地址 + 寄存器 + 数据 */
    if (tx_len == 3 && rx_len == 0)
    {
        uint8_t buf[3];

        buf[0] = (uint8_t)(s->addr7 << 1);
        buf[1] = tx[0];
        buf[2] = tx[1];

        {
            uint8_t crc = 0;

            for (int i = 0; i < 3; i++)
                crc = sim_crc(crc, buf[i]);

            if (crc != tx[2])
            {
                s->crc_rejects++;
                return -1;          /* 真芯片对 CRC 错的帧回 NACK */
            }
        }

        if (tx[0] == BQ_REG_SYS_STAT)
            s->faults &= (uint8_t)~tx[1];     /* 写 1 清零 */
        else
            s->regs[tx[0]] = tx[1];

        if (tx[0] == BQ_REG_SYS_CTRL1)
        {
            s->ctrl1 = tx[1];
            sim_shut_track(s, tx[1]);
        }
        if (tx[0] == BQ_REG_SYS_CTRL2)
            s->ctrl2 = tx[1];
        if (tx[0] == BQ_REG_CC_CFG)
            s->cc_cfg = tx[1];

        s->writes++;
        return 0;
    }

    return -1;
}

static const bms_i2c_t g_sim_i2c = { sim_xfer };

const bms_i2c_t *afe_sim_i2c(void)
{
    return &g_sim_i2c;
}

/* ---------------- 对外构造与注入 ---------------- */

void afe_sim_init(afe_sim_t *s, uint8_t cells)
{
    if (s == 0)
        return;

    memset(s, 0, sizeof(*s));

    s->addr7 = 0x08;
    s->cells = (cells != 0 && cells <= BMS_AFE_MAX_CELLS) ? cells : 5;
    s->shunt_mohm = 5;
    s->current_ma = 0;
    for (uint8_t i = 0; i < BMS_AFE_MAX_TEMPS; i++)
        s->ts_mv[i] = 1650;        /* 25 ℃，10 kΩ 与 10 kΩ 分压 */
    s->powered = 1;

    for (int i = 0; i < (int)s->cells; i++)
        s->cell_mv[i] = 3300;

    /* 出厂校准寄存器：驱动要从这里读，所以上电就有值 */
    s->regs[BQ_REG_ADCGAIN1]  = 0x04u;   /* bit[3:2] = 01 → 高 2 位 = 1 */
    s->regs[BQ_REG_ADCGAIN2]  = 0xA0u;   /* bit[7:5] = 101 → 低 3 位 = 5 */
    s->regs[BQ_REG_ADCOFFSET] = 44u;

    sim_refresh(s);
}

void afe_sim_set_cell(afe_sim_t *s, uint8_t idx, uint16_t mv)
{
    if (s == 0 || idx >= s->cells)
        return;

    s->cell_mv[idx] = mv;
}

void afe_sim_set_current(afe_sim_t *s, int32_t ma)
{
    if (s == 0)
        return;

    s->current_ma = ma;
}

void afe_sim_set_ts1_mv(afe_sim_t *s, int32_t mv)
{
    afe_sim_set_ts_mv(s, 0, mv);
}

void afe_sim_set_ts_mv(afe_sim_t *s, uint8_t idx, int32_t mv)
{
    if (s == 0 || idx >= BMS_AFE_MAX_TEMPS)
        return;

    s->ts_mv[idx] = mv;
}

void afe_sim_set_faults(afe_sim_t *s, uint8_t bits)
{
    if (s == 0)
        return;

    s->faults = bits;
    s->regs[BQ_REG_SYS_STAT] = bits;
}

/* ---------------- 板级钩子：WKUP 与虚拟时间 ---------------- */

int afe_sim_wake_pin(void *ctx, int level)
{
    afe_sim_t *s = (afe_sim_t *)ctx;

    if (s == 0)
        return -1;

    s->wake_level = (level != 0) ? 1u : 0u;

    if (s->wake_level != 0)
    {
        s->wake_pulses++;

        if (!s->powered)
        {
            s->waking = 1;
            s->wake_ms = 0;
        }
    }

    return 0;
}

/*
 * 虚拟时间。芯片在上升沿之后需要一段时间才能应答，
 * 这段时间内阻塞是应该的 —— 模型用累计等待时间来体现它。
 */
void afe_sim_delay_ms(void *ctx, uint32_t ms)
{
    afe_sim_t *s = (afe_sim_t *)ctx;

    if (s == 0 || !s->waking)
        return;

    s->wake_ms += ms;

    if (s->wake_ms >= BQ_WAKE_BOOT_MS)
    {
        s->powered = 1;
        s->waking = 0;
        s->wake_ms = 0;
    }
}

bms_afe_board_t afe_sim_board(afe_sim_t *s)
{
    bms_afe_board_t b;

    memset(&b, 0, sizeof(b));
    b.wake_pin = afe_sim_wake_pin;
    b.delay_ms = afe_sim_delay_ms;
    b.ctx = s;

    return b;
}
