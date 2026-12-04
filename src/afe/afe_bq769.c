/*
 * afe_bq769.c —— BQ769x0 AFE 驱动实现
 */
#include "afe_bq769.h"

/* ---------------- CRC8（SMBus PEC） ---------------- */

static uint8_t crc8_update(uint8_t crc, uint8_t byte)
{
    crc ^= byte;
    for (uint8_t i = 0; i < 8; i++)
        crc = (crc & 0x80u) ? (uint8_t)((crc << 1) ^ 0x07u) : (uint8_t)(crc << 1);
    return crc;
}

uint8_t afe_bq769_crc8(const uint8_t *data, uint8_t len)
{
    uint8_t crc = 0;

    if (data == 0)
        return 0;

    for (uint8_t i = 0; i < len; i++)
        crc = crc8_update(crc, data[i]);

    return crc;
}

/* ---------------- 寄存器读写 ---------------- */

#define BQ_MAX_BLOCK 8

int afe_bq769_write_reg(afe_bq769_t *d, uint8_t reg, uint8_t val)
{
    uint8_t tx[3];
    uint8_t buf[3];

    if (d == 0 || d->i2c.xfer == 0)
        return BMS_AFE_E_ARG;

    /*
     * 写帧是 [reg, data, crc]，CRC 覆盖「8 位写地址 + 寄存器 + 数据」。
     * 参与运算的是 8 位地址（0x10），不是 7 位形式。
     */
    buf[0] = (uint8_t)(d->addr7 << 1);
    buf[1] = reg;
    buf[2] = val;

    tx[0] = reg;
    tx[1] = val;
    tx[2] = afe_bq769_crc8(buf, 3);

    if (d->i2c.xfer(d->i2c_ctx, d->addr7, tx, 3, 0, 0) != 0)
        return BMS_AFE_E_IO;

    return BMS_AFE_OK;
}

/*
 * 连续读 n 个寄存器。返回的数据与校验码交替出现，所以申请的是 2n 字节。
 *
 * 第 i 个字节的 CRC 覆盖「8 位读地址 + data[0..i]」，是累积的：
 * 只验第一个字节会在多字节读时漏掉后面几位的翻转。
 */
static int bq_read_block(afe_bq769_t *d, uint8_t reg, uint8_t *out, uint8_t n)
{
    uint8_t rx[BQ_MAX_BLOCK * 2];
    uint8_t tx = reg;
    uint8_t crc;

    if (d == 0 || out == 0 || n == 0 || n > BQ_MAX_BLOCK)
        return BMS_AFE_E_ARG;

    if (d->i2c.xfer(d->i2c_ctx, d->addr7, &tx, 1, rx, (uint8_t)(n * 2)) != 0)
        return BMS_AFE_E_IO;

    crc = crc8_update(0, (uint8_t)((d->addr7 << 1) | 1u));
    for (uint8_t i = 0; i < n; i++)
    {
        crc = crc8_update(crc, rx[i * 2]);
        if (crc != rx[i * 2 + 1])
        {
            d->crc_errors++;
            return BMS_AFE_E_CRC;
        }
        out[i] = rx[i * 2];
    }

    return BMS_AFE_OK;
}

int afe_bq769_read_reg(afe_bq769_t *d, uint8_t reg, uint8_t *val)
{
    return bq_read_block(d, reg, val, 1);
}

/* ---------------- 物理量换算 ---------------- */

/* 14 位 ADC 码，高字节的低 6 位有效 */
static uint16_t adc14(uint8_t hi, uint8_t lo)
{
    return (uint16_t)((((uint16_t)hi & 0x3Fu) << 8) | (uint16_t)lo);
}

static int32_t cell_adc_to_mv(const afe_bq769_t *d, uint16_t adc)
{
    return (int32_t)d->gain_uv * (int32_t)adc / 1000 + d->offset_mv;
}

/*
 * NTC 10K（B = 3950）配 10 kΩ 上拉到 3.3 V 的分压表，
 * 由 Beta 方程逐点算出，不是实测标定值 —— 换热敏电阻要重新生成。
 * 温度越低阻值越大、分压越高，所以 mV 递减而温度递增。
 */
typedef struct
{
    int16_t mv;
    int16_t dc;   /* 0.1 ℃ */
} ntc_point_t;

static const ntc_point_t g_ntc[] =
{
    {3014, -200}, {2944, -160}, {2862, -120},
    {2768,  -80}, {2661,  -40}, {2543,    0},
    {2415,   40}, {2278,   80}, {2134,  120},
    {1985,  160}, {1836,  200}, {1687,  240},
    {1541,  280}, {1401,  320}, {1268,  360},
    {1143,  400}, {1028,  440}, { 921,  480},
    { 824,  520}, { 736,  560}, { 657,  600},
};

#define NTC_POINTS ((int)(sizeof(g_ntc) / sizeof(g_ntc[0])))

static int16_t ntc_mv_to_dc(int32_t mv)
{
    for (int i = 0; i < NTC_POINTS - 1; i++)
    {
        if (mv <= g_ntc[i].mv && mv > g_ntc[i + 1].mv)
        {
            int32_t span_mv = (int32_t)g_ntc[i].mv - g_ntc[i + 1].mv;
            int32_t span_dc = (int32_t)g_ntc[i + 1].dc - g_ntc[i].dc;

            return (int16_t)(g_ntc[i].dc + ((int32_t)g_ntc[i].mv - mv) * span_dc / span_mv);
        }
    }

    /* 超出表范围按端点饱和：开路（接近 3.3 V）判最冷，短路判最热 */
    if (mv > g_ntc[0].mv)
        return g_ntc[0].dc;

    return g_ntc[NTC_POINTS - 1].dc;
}

/*
 * 温度反推热敏电阻分压。给寄存器模型用 —— 没有它就没法把「设定 25℃」
 * 变成看起来像真芯片采到的 TS1 电压。
 * 超出表范围按端点饱和，与查询方向的处理保持一致。
 */
int32_t afe_bq769_temp_to_mv(int16_t dc)
{
    for (int i = 0; i < NTC_POINTS - 1; i++)
    {
        if (dc >= g_ntc[i].dc && dc <= g_ntc[i + 1].dc)
        {
            int32_t span_dc = (int32_t)g_ntc[i + 1].dc - g_ntc[i].dc;
            int32_t span_mv = (int32_t)g_ntc[i].mv - g_ntc[i + 1].mv;

            return (int32_t)g_ntc[i].mv - ((int32_t)dc - g_ntc[i].dc) * span_mv / span_dc;
        }
    }

    if (dc < g_ntc[0].dc)
        return g_ntc[0].mv;

    return g_ntc[NTC_POINTS - 1].mv;
}

/*
 * 把电压换成寄存器值。
 *
 * 先算完整 14 位码，再取中间 8 位（>> 4）。高 2 位是芯片固定的，
 * 所以编码前要把结果钳进 [base, base | 0xFF0] —— 超出的电压压根表示不了，
 * 静默截断会让保护点落在完全不相干的位置上。
 */
static uint8_t mv_to_trip(const afe_bq769_t *d, uint16_t mv, uint32_t base)
{
    int32_t adc;
    int32_t lo = (int32_t)(base & 0x3000u);          /* 高 2 位决定的下界 */
    int32_t hi = (int32_t)((base & 0x3000u) | 0x0FF0u);

    if (d == 0 || d->gain_uv == 0)
        return 0;

    adc = ((int32_t)mv - d->offset_mv) * 1000 / (int32_t)d->gain_uv;

    if (adc < lo)
        adc = lo;
    if (adc > hi)
        adc = hi;

    return (uint8_t)((adc >> 4) & 0xFF);
}

static uint16_t trip_to_mv(const afe_bq769_t *d, uint8_t trip, uint32_t base)
{
    int32_t adc;

    if (d == 0)
        return 0;

    /* 高 2 位与低 4 位由芯片固定，只有中间 8 位来自寄存器 */
    adc = (int32_t)(base | ((uint32_t)trip << 4));

    return (uint16_t)(adc * (int32_t)d->gain_uv / 1000 + d->offset_mv);
}

uint8_t afe_bq769_ov_trip(const afe_bq769_t *d, uint16_t mv)
{
    return mv_to_trip(d, mv, BQ_OV_TRIP_BASE);
}

uint8_t afe_bq769_uv_trip(const afe_bq769_t *d, uint16_t mv)
{
    return mv_to_trip(d, mv, BQ_UV_TRIP_BASE);
}

uint16_t afe_bq769_ov_mv(const afe_bq769_t *d, uint8_t trip)
{
    return trip_to_mv(d, trip, BQ_OV_TRIP_BASE);
}

uint16_t afe_bq769_uv_mv(const afe_bq769_t *d, uint8_t trip)
{
    return trip_to_mv(d, trip, BQ_UV_TRIP_BASE);
}

/* ---------------- 操作表实现 ---------------- */

/*
 * 唤醒脉冲：WKUP 拉高 ≥100 ms 再拉低，然后等芯片启动。
 *
 * 三个时长都不能省：
 *   10 ms 低电平  —— 确保是上升沿，芯片靠边沿触发
 *   100 ms 高电平 —— 短了芯片认不到
 *   1000 ms 等待  —— 这段时间里 I2C 不应答，读它只会拿到 NACK
 */
static int bq_wake(void *ctx)
{
    afe_bq769_t *d = (afe_bq769_t *)ctx;

    if (d == 0)
        return BMS_AFE_E_ARG;

    if (d->board == 0 || d->board->wake_pin == 0 || d->board->delay_ms == 0)
        return BMS_AFE_E_ARG;

    d->ready = 0;

    d->board->wake_pin(d->board->ctx, 0);
    d->board->delay_ms(d->board->ctx, 10);

    d->board->wake_pin(d->board->ctx, 1);
    d->board->delay_ms(d->board->ctx, BQ_WAKE_PULSE_MS);

    d->board->wake_pin(d->board->ctx, 0);
    d->board->delay_ms(d->board->ctx, BQ_WAKE_BOOT_MS);

    return BMS_AFE_OK;
}

/*
 * 进船模式。芯片会切断充放电输出并进入低功耗关断。
 *
 * 两步顺序不能反：先主动关管，再发关断序列。
 * 依赖芯片关断来断电，等于把「输出已断开」这件事交给一次可能失败的 I2C 写。
 */
static int bq_ship(void *ctx)
{
    afe_bq769_t *d = (afe_bq769_t *)ctx;
    int rc;

    if (d == 0 || !d->ready)
        return BMS_AFE_E_ARG;

    rc = afe_bq769_write_reg(d, BQ_REG_SYS_CTRL2, BQ_CTRL2_CC_EN);
    if (rc != BMS_AFE_OK)
        return rc;

    d->ctrl2 = BQ_CTRL2_CC_EN;

    rc = afe_bq769_write_reg(d, BQ_REG_SYS_CTRL1, BQ_SHUT_SEQ_1);
    if (rc != BMS_AFE_OK)
        return rc;

    rc = afe_bq769_write_reg(d, BQ_REG_SYS_CTRL1, BQ_SHUT_SEQ_2);
    if (rc != BMS_AFE_OK)
        return rc;

    /*
     * 第三步写下去芯片立刻掉电，这一帧可能收不到 ACK。
     * 不能据此判失败 —— 否则「关断成功」会被报成错误，调用方重试时芯片已经没了。
     */
    (void)afe_bq769_write_reg(d, BQ_REG_SYS_CTRL1, BQ_SHUT_SEQ_3);

    d->ready = 0;
    d->balance = 0;

    return BMS_AFE_OK;
}

static int bq_init(void *ctx)
{
    afe_bq769_t *d = (afe_bq769_t *)ctx;
    uint8_t g1 = 0;
    uint8_t g2 = 0;
    uint8_t off = 0;
    uint8_t back = 0;
    uint32_t gain;
    int rc;

    if (d == 0)
        return BMS_AFE_E_ARG;

    /*
     * 1. 读出厂校准值。
     *
     * ADCGAIN 是 5 位：ADCGAIN1 的 bit[3:2] 是高 2 位，ADCGAIN2 的 bit[7:5]
     * 是低 3 位，拼起来再加 365 得到 µV/LSB。典型值 378，逐片不同，
     * 所以不能写死 —— 写死会让每节电压差几 mV，SOC 平台期直接吃掉几个百分点。
     */
    rc = afe_bq769_read_reg(d, BQ_REG_ADCGAIN1, &g1);

    /*
     * 读不到不等于芯片坏了：上电时它可能还在船模式，默认是关断的，
     * 只有 WKUP 脉冲能叫醒。这里自动补一次唤醒再重试，
     * 免得每个调用方各自判断「要不要先唤醒」。
     */
    if (rc != BMS_AFE_OK && d->board != 0 && d->board->wake_pin != 0)
    {
        if (bq_wake(d) == BMS_AFE_OK)
            rc = afe_bq769_read_reg(d, BQ_REG_ADCGAIN1, &g1);
    }

    if (rc != BMS_AFE_OK)
        return rc;

    rc = afe_bq769_read_reg(d, BQ_REG_ADCGAIN2, &g2);
    if (rc != BMS_AFE_OK)
        return rc;
    rc = afe_bq769_read_reg(d, BQ_REG_ADCOFFSET, &off);
    if (rc != BMS_AFE_OK)
        return rc;

    gain = 365u + ((((uint32_t)g1 & 0x0Cu) << 1) | (((uint32_t)g2 & 0xE0u) >> 5));

    d->gain_uv = (uint16_t)gain;
    d->offset_mv = (int16_t)(int8_t)off;

    /*
     * 2. 打开 ADC 与外部温感（TEMP_SEL = 1 表示用 TS 引脚上的热敏电阻）。
     *    库伦计数也使能，但充放电管保持关闭 —— 什么时候合闸是策略问题，
     *    由 set_fet 决定，不该由初始化替业务做决定。
     */
    rc = afe_bq769_write_reg(d, BQ_REG_SYS_CTRL1,
                             BQ_CTRL1_ADC_EN | BQ_CTRL1_TEMP_SEL);
    if (rc != BMS_AFE_OK)
        return rc;

    d->ctrl2 = BQ_CTRL2_CC_EN;
    rc = afe_bq769_write_reg(d, BQ_REG_SYS_CTRL2, d->ctrl2);
    if (rc != BMS_AFE_OK)
        return rc;

    /*
     * 3. 硬件保护。这一组阈值是芯片自己比较的，不经过 MCU：
     *    短路 400 µs、过流 1280 ms、过压 2 s、欠压 4 s。
     *    延时不是随便填的 —— 短路要快到继电器来不及烧，欠压可以慢，
     *    否则一个负载突加就会误断主回路。
     */
    rc = afe_bq769_write_reg(d, BQ_REG_PROTECT1, 0x07u | (3u << 3));  /* SCD 7 档 / 400µs */
    if (rc != BMS_AFE_OK)
        return rc;
    rc = afe_bq769_write_reg(d, BQ_REG_PROTECT2, 0x0Fu | (7u << 4));  /* OCD 15 档 / 1280ms */
    if (rc != BMS_AFE_OK)
        return rc;
    rc = afe_bq769_write_reg(d, BQ_REG_PROTECT3, (1u << 4) | (1u << 6));
    if (rc != BMS_AFE_OK)
        return rc;

    rc = afe_bq769_write_reg(d, BQ_REG_OV_TRIP, afe_bq769_ov_trip(d, d->ov_mv));
    if (rc != BMS_AFE_OK)
        return rc;
    rc = afe_bq769_write_reg(d, BQ_REG_UV_TRIP, afe_bq769_uv_trip(d, d->uv_mv));
    if (rc != BMS_AFE_OK)
        return rc;

    rc = afe_bq769_write_reg(d, BQ_REG_CC_CFG, BQ_CC_CFG_VALUE);
    if (rc != BMS_AFE_OK)
        return rc;

    /*
     * 4. 回读确认配置真的写进去了。
     *    I2C 写成功只代表从机应答了地址，不代表它接受了内容；
     *    不复读的话，配置寄存器被芯片忽略时整机看起来一切正常。
     */
    rc = afe_bq769_read_reg(d, BQ_REG_SYS_CTRL1, &back);
    if (rc != BMS_AFE_OK)
        return rc;
    if ((back & BQ_CTRL1_ADC_EN) == 0)
        return BMS_AFE_E_IO;

    d->ready = 1;
    return BMS_AFE_OK;
}

static int bq_read(void *ctx, bms_afe_sample_t *out)
{
    afe_bq769_t *d = (afe_bq769_t *)ctx;
    uint8_t  buf[BMS_AFE_MAX_TEMPS * 2];   /* 三路温感连续读，6 字节 */
    int      rc;
    int32_t  pack_mv = 0;
    int32_t  cc;
    uint16_t adc;
    int      i;

    if (d == 0 || out == 0)
        return BMS_AFE_E_ARG;
    if (!d->ready)
        return BMS_AFE_E_ARG;

    out->cells = d->cells;

    /* 1. 每节电压：VCn_HI/LO 连续两个字节 */
    for (i = 0; i < (int)d->cells; i++)
    {
        rc = bq_read_block(d, (uint8_t)(BQ_REG_VC1_HI + i * 2), buf, 2);
        if (rc != BMS_AFE_OK)
            return rc;

        out->cell_mv[i] = (uint16_t)cell_adc_to_mv(d, adc14(buf[0], buf[1]));
    }

    /*
     * 2. 整包电压。寄存器里存的是 1/4 值 —— 15 串最高 60 V，
     *    14 位放不下，所以硬件先分压再采，偏移量按串数累加。
     */
    rc = bq_read_block(d, BQ_REG_BAT_HI, buf, 2);
    if (rc != BMS_AFE_OK)
        return rc;

    adc = (uint16_t)(((uint16_t)buf[0] << 8) | buf[1]);
    pack_mv = (int32_t)4 * d->gain_uv * (int32_t)adc / 1000
              + (int32_t)d->cells * d->offset_mv;
    out->pack_mv = (pack_mv > 0) ? (uint32_t)pack_mv : 0u;

    /*
     * 3. 电流。CC 寄存器按瞬时值解释：1 LSB = 8.44 µV，
     *    除以分流电阻即得电流。充电为正、放电为负，
     *    因为 CC 是有符号 16 位，符号就是电流方向。
     *
     *    严格的用法是两次读差分再按时间积分，本驱动不做 ——
     *    软件侧已经有 bms_soc 的安时积分，两套积分器会互相打架。
     */
    rc = bq_read_block(d, BQ_REG_CC_HI, buf, 2);
    if (rc != BMS_AFE_OK)
        return rc;

    cc = (int32_t)(int16_t)(((uint16_t)buf[0] << 8) | buf[1]);
    {
        int64_t den = (int64_t)1000 * d->shunt_mohm;

        if (den == 0)
            return BMS_AFE_E_ARG;
        out->current_ma = (int32_t)((cc * 8440 + den / 2) / den);
    }

    /*
     * 4. 温度：TS1 起连续读取。每个通道两字节，同样是 14 位码，
     *    先换成热敏电阻两端 mV，再查表。
     *
     *    取最高值用于过温与 SOC，取最低值用于低温禁充。
     *    只读 TS1 时两者相同，业务层不必区分有没有多路。
     */
    {
        uint8_t n = (d->temps == 0) ? 1u : d->temps;
        int16_t tmax = 0;
        int16_t tmin = 0;

        if (n > BMS_AFE_MAX_TEMPS)
            n = BMS_AFE_MAX_TEMPS;

        rc = bq_read_block(d, BQ_REG_TS1_HI, buf, (uint8_t)(n * 2u));
        if (rc != BMS_AFE_OK)
            return rc;

        for (uint8_t i = 0; i < n; i++)
        {
            int16_t t;

            adc = adc14(buf[i * 2], buf[i * 2 + 1]);
            t = ntc_mv_to_dc((int32_t)d->gain_uv * (int32_t)adc / 1000);

            if (i == 0 || t > tmax)
                tmax = t;
            if (i == 0 || t < tmin)
                tmin = t;
        }

        out->temp_dc = tmax;
        out->temp_min_dc = tmin;
        out->temps = n;
    }

    /* 5. 故障位，同时留一份影子给 read_faults */
    rc = afe_bq769_read_reg(d, BQ_REG_SYS_STAT, &d->status);
    if (rc != BMS_AFE_OK)
        return rc;

    out->faults = d->status;
    d->reads++;

    return BMS_AFE_OK;
}

static int bq_set_fet(void *ctx, int chg_on, int dsg_on)
{
    afe_bq769_t *d = (afe_bq769_t *)ctx;
    uint8_t want;
    uint8_t back = 0;
    int rc;

    if (d == 0 || !d->ready)
        return BMS_AFE_E_ARG;

    /*
     * 不能直接写 0x01 / 0x02 —— SYS_CTRL2 里还有 CC_EN。
     * 整字节覆盖会把库伦计数关掉，表现为电流一直读到 0。
     */
    want = d->ctrl2 & (uint8_t)~(BQ_CTRL2_CHG_ON | BQ_CTRL2_DSG_ON);
    if (chg_on)
        want |= BQ_CTRL2_CHG_ON;
    if (dsg_on)
        want |= BQ_CTRL2_DSG_ON;

    rc = afe_bq769_write_reg(d, BQ_REG_SYS_CTRL2, want);
    if (rc != BMS_AFE_OK)
        return rc;

    rc = afe_bq769_read_reg(d, BQ_REG_SYS_CTRL2, &back);
    if (rc != BMS_AFE_OK)
        return rc;
    if ((back & (BQ_CTRL2_CHG_ON | BQ_CTRL2_DSG_ON)) !=
        (want & (BQ_CTRL2_CHG_ON | BQ_CTRL2_DSG_ON)))
        return BMS_AFE_E_IO;

    d->ctrl2 = back;
    return BMS_AFE_OK;
}

static int bq_read_faults(void *ctx, uint16_t *bits)
{
    afe_bq769_t *d = (afe_bq769_t *)ctx;
    int rc;

    if (d == 0 || bits == 0)
        return BMS_AFE_E_ARG;

    rc = afe_bq769_read_reg(d, BQ_REG_SYS_STAT, &d->status);
    if (rc != BMS_AFE_OK)
        return rc;

    *bits = d->status;
    return BMS_AFE_OK;
}

static int bq_clear_faults(void *ctx)
{
    afe_bq769_t *d = (afe_bq769_t *)ctx;

    if (d == 0)
        return BMS_AFE_E_ARG;

    /* SYS_STAT 是写 1 清零。XREADY / WAKE 是状态不是故障，不去动它 */
    return afe_bq769_write_reg(d, BQ_REG_SYS_STAT,
                               (uint8_t)(BMS_AFE_F_OCD | BMS_AFE_F_SCD |
                                         BMS_AFE_F_OV | BMS_AFE_F_UV |
                                         BMS_AFE_F_ALERT));
}

/*
 * 被动均衡。
 *
 * BQ769x0 的均衡是靠每节内部一个旁路电阻把多余电量放掉，开关在芯片里。
 * 两个约束必须在这里拦住，不能指望调用方：
 *
 *   1. 相邻两节不能同时均衡 —— 它们共用采样引脚，同时导通等于把两节短接。
 *   2. 掩码不能超出实际串数 —— 写高了在 5 串的片子上会落到保留位上。
 *
 * 掩码超过 5 节时分散在 CELLBAL1/2/3 三个寄存器，每 5 节一个字节。
 */
static int bq_set_balance(void *ctx, uint16_t mask)
{
    afe_bq769_t *d = (afe_bq769_t *)ctx;
    uint16_t limit;

    if (d == 0 || !d->ready)
        return BMS_AFE_E_ARG;

    limit = (d->cells >= 16) ? 0xFFFFu : (uint16_t)((1u << d->cells) - 1u);

    if ((mask & (uint16_t)~limit) != 0)
        return BMS_AFE_E_ARG;

    if ((mask & (uint16_t)(mask << 1)) != 0)
        return BMS_AFE_E_ARG;

    for (int i = 0; i < 3; i++)
    {
        uint8_t byte = (uint8_t)((mask >> (i * 5)) & 0x1Fu);
        int rc;

        if (i * 5 >= (int)d->cells)
            break;

        rc = afe_bq769_write_reg(d, (uint8_t)(BQ_REG_CELLBAL1 + i), byte);
        if (rc != BMS_AFE_OK)
            return rc;
    }

    d->balance = mask;
    return BMS_AFE_OK;
}

static const bms_afe_ops_t g_bq769_ops =
{
    bq_init,
    bq_read,
    bq_set_fet,
    bq_read_faults,
    bq_clear_faults,
    bq_set_balance,
    bq_ship,
    bq_wake,
};

const bms_afe_ops_t *afe_bq769_ops(void)
{
    return &g_bq769_ops;
}

void afe_bq769_set_board(afe_bq769_t *d, const bms_afe_board_t *board)
{
    if (d != 0)
        d->board = board;
}

int afe_bq769_set_temps(afe_bq769_t *d, uint8_t n)
{
    if (d == 0 || n == 0 || n > BMS_AFE_MAX_TEMPS)
        return BMS_AFE_E_ARG;

    d->temps = n;
    return BMS_AFE_OK;
}

int afe_bq769_bind(afe_bq769_t *d, const bms_i2c_t *i2c, void *i2c_ctx,
                   uint8_t cells)
{
    if (d == 0 || i2c == 0 || i2c->xfer == 0)
        return BMS_AFE_E_ARG;
    if (cells == 0 || cells > BMS_AFE_MAX_CELLS)
        return BMS_AFE_E_ARG;

    /* 不用 memset：结构体里有函数指针，清零后再逐个赋值更容易出错 */
    d->i2c = *i2c;
    d->i2c_ctx = i2c_ctx;
    d->board = 0;
    d->addr7 = 0x08;
    d->cells = cells;
    d->temps = 1;             /* 默认只读 TS1，按实际接线再用 set_temps 调整 */

    d->shunt_mohm = 5;        /* 常见值，实机按板子改 */
    d->ov_mv = 4250;
    d->uv_mv = 2800;

    d->gain_uv = 378;         /* 读到校准值前的占位，init 会覆盖 */
    d->offset_mv = 0;
    d->status = 0;
    d->ctrl2 = 0;
    d->reads = 0;
    d->crc_errors = 0;
    d->ready = 0;

    return BMS_AFE_OK;
}

/* ---------------- 业务侧封装 ---------------- */

int bms_afe_init(bms_afe_t *afe, const bms_afe_ops_t *ops, void *ctx)
{
    if (afe == 0 || ops == 0)
        return BMS_AFE_E_ARG;

    afe->ops = ops;
    afe->ctx = ctx;

    if (ops->init == 0)
        return BMS_AFE_OK;

    return ops->init(ctx);
}

int bms_afe_read(bms_afe_t *afe, bms_afe_sample_t *out)
{
    if (afe == 0 || afe->ops == 0 || afe->ops->read == 0)
        return BMS_AFE_E_ARG;

    return afe->ops->read(afe->ctx, out);
}

int bms_afe_set_fet(bms_afe_t *afe, int chg_on, int dsg_on)
{
    if (afe == 0 || afe->ops == 0 || afe->ops->set_fet == 0)
        return BMS_AFE_E_ARG;

    return afe->ops->set_fet(afe->ctx, chg_on, dsg_on);
}

int bms_afe_read_faults(bms_afe_t *afe, uint16_t *bits)
{
    if (afe == 0 || afe->ops == 0 || afe->ops->read_faults == 0)
        return BMS_AFE_E_ARG;

    return afe->ops->read_faults(afe->ctx, bits);
}

int bms_afe_clear_faults(bms_afe_t *afe)
{
    if (afe == 0 || afe->ops == 0 || afe->ops->clear_faults == 0)
        return BMS_AFE_E_ARG;

    return afe->ops->clear_faults(afe->ctx);
}

int bms_afe_set_balance(bms_afe_t *afe, uint16_t mask)
{
    if (afe == 0 || afe->ops == 0 || afe->ops->set_balance == 0)
        return BMS_AFE_E_ARG;

    return afe->ops->set_balance(afe->ctx, mask);
}

int bms_afe_ship(bms_afe_t *afe)
{
    if (afe == 0 || afe->ops == 0 || afe->ops->ship == 0)
        return BMS_AFE_E_ARG;

    return afe->ops->ship(afe->ctx);
}

int bms_afe_wake(bms_afe_t *afe)
{
    if (afe == 0 || afe->ops == 0 || afe->ops->wake == 0)
        return BMS_AFE_E_ARG;

    return afe->ops->wake(afe->ctx);
}
