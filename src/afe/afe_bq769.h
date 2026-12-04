/*
 * afe_bq769.h —— TI BQ769x0 系列 AFE 驱动
 *
 * 与芯片之间只有一条 I2C 总线，但这条总线上的每一个字节都带 CRC8
 * （SMBus PEC，多项式 0x07、初值 0x00、不反转、不异或）。
 * 地址 0x08 是 7 位形式，参与 CRC 计算的是它的 8 位形式：
 * 写 0x10、读 0x11。
 *
 * 帧格式由芯片规定，不能自己改：
 *
 *   写寄存器： tx = [reg, data, crc]           crc = CRC8(0x10, reg, data)
 *   读寄存器： tx = [reg]
 *              rx = [data0, crc0, data1, crc1, ...]
 *              crc_i = CRC8(0x11, data0 … data_i)
 *
 * 读的时候数据与校验码交替出现，这是 BQ 系列最容易写错的地方：
 * 按 len 个字节去取，拿到的一半是校验码。
 *
 * 换算关系（全部来自芯片手册，与量纲自洽性做过交叉验证）：
 *
 *   单节电压 mV = gain_uv × adc14 / 1000 + offset_mv
 *   整包电压 mV = 4 × gain_uv × adc14 / 1000 + cells × offset_mv
 *   电流    mA = cc × 8.44 µV / shunt_mΩ
 *   温度    ℃  = NTC 分压查表
 *
 * adc14 是 14 位、按高字节对齐的原始码，取 VC_HI 的低 6 位与 VC_LO 拼起来。
 */
#ifndef AFE_BQ769_H
#define AFE_BQ769_H

#include "bms_afe.h"

/*
 * 传输层：一次完整事务 = 先写 tx，再读 rx（重复起始位，不发停止位）。
 * 只读时 tx 只有一个字节（寄存器地址）；只写时 rx_len 为 0。
 * 返回 0 成功，负值表示 NACK / 超时 / 器件未应答。
 *
 * 抽到这一层是为了能在 PC 上换掉物理总线：真板子上是 HAL_I2C_Mem_Read
 * 或 Linux 的 I2C_RDWR，测试里是 afe_sim 的寄存器模型。
 */
typedef struct
{
    int (*xfer)(void *ctx, uint8_t addr7,
                const uint8_t *tx, uint8_t tx_len,
                uint8_t *rx, uint8_t rx_len);
} bms_i2c_t;

/*
 * 板级钩子。
 *
 * 唤醒脉冲不是 I2C 操作：它要驱动一个 GPIO 并等待固定时长。
 * 把这两件事塞进驱动里，单元测试就没法跑；塞进业务层，又会让
 * 「怎么唤醒芯片」这种器件细节散落到应用代码里。所以抽成两个函数指针。
 */
typedef struct
{
    int  (*wake_pin)(void *ctx, int level);   /* 1 = 高，0 = 低 */
    void (*delay_ms)(void *ctx, uint32_t ms);

    void *ctx;
} bms_afe_board_t;

/* 寄存器地址（BQ76920/30/40 通用，只列本驱动用到的） */
#define BQ_REG_SYS_STAT   0x00
#define BQ_REG_CELLBAL1   0x01   /* 第 1–5 节 */
#define BQ_REG_CELLBAL2   0x02   /* 第 6–10 节，10 串以上才有 */
#define BQ_REG_CELLBAL3   0x03   /* 第 11–15 节，15 串才有 */
#define BQ_REG_SYS_CTRL1  0x04
#define BQ_REG_SYS_CTRL2  0x05
#define BQ_REG_PROTECT1   0x06
#define BQ_REG_PROTECT2   0x07
#define BQ_REG_PROTECT3   0x08
#define BQ_REG_OV_TRIP    0x09
#define BQ_REG_UV_TRIP    0x0A
#define BQ_REG_CC_CFG     0x0B
#define BQ_REG_VC1_HI     0x0C
#define BQ_REG_BAT_HI     0x2A
#define BQ_REG_TS1_HI     0x2C
#define BQ_REG_TS2_HI     0x2E
#define BQ_REG_TS3_HI     0x30
#define BQ_REG_CC_HI      0x32
#define BQ_REG_ADCGAIN1   0x50
#define BQ_REG_ADCOFFSET  0x51
#define BQ_REG_ADCGAIN2   0x59

/* SYS_CTRL1 位 */
#define BQ_CTRL1_SHUT_B    0x02
#define BQ_CTRL1_SHUT_A    0x01
#define BQ_CTRL1_ADC_EN    0x10
#define BQ_CTRL1_TEMP_SEL  0x08

/*
 * 进船模式的解锁序列：把 SYS_CTRL1 依次写成这三个值。
 *
 * 分三步而不是一次写，是为了防误入 —— 单次写错一个字节不该让整包断电。
 * 第三步写下去芯片立即掉电，之后 I2C 不再应答。
 */
#define BQ_SHUT_SEQ_1 0x00u
#define BQ_SHUT_SEQ_2 0x01u
#define BQ_SHUT_SEQ_3 0x02u

/* 唤醒脉冲宽度与芯片启动时间，来自手册与实测经验值 */
#define BQ_WAKE_PULSE_MS 100u
#define BQ_WAKE_BOOT_MS  1000u

/* SYS_CTRL2 位 */
#define BQ_CTRL2_CHG_ON    0x01
#define BQ_CTRL2_DSG_ON    0x02
#define BQ_CTRL2_CC_EN     0x40

/* CC_CFG：连续转换 + 每 250 ms 更新，手册给的固定值 */
#define BQ_CC_CFG_VALUE    0x19

typedef struct
{
    bms_i2c_t i2c;
    void      *i2c_ctx;

    /* 可选：有 WKUP 引脚时填，没有就留空（纯寄存器模型、纯软件测试） */
    const bms_afe_board_t *board;
    uint8_t    addr7;
    uint8_t    cells;
    uint8_t    temps;         /* 外部温感路数，1..3；上电默认 1 */

    uint16_t   shunt_mohm;    /* 分流电阻，mΩ */
    uint16_t   ov_mv;         /* 单体过压保护阈值 */
    uint16_t   uv_mv;         /* 单体欠压保护阈值 */

    /* 出厂校准值，每次 init 从芯片读，不写死 */
    uint16_t   gain_uv;       /* 典型 378 µV/LSB */
    int16_t    offset_mv;     /* 典型 44 mV */

    uint8_t    status;        /* 最近一次读到的 SYS_STAT */
    uint8_t    ctrl2;         /* 影子寄存器，改位时不用先读 */
    uint16_t   balance;       /* 当前均衡掩码，bit i = 第 i+1 节 */

    uint32_t   reads;
    uint32_t   crc_errors;
    uint8_t    ready;
} afe_bq769_t;

/*
 * 绑定传输层与参数。只填结构体，不碰硬件。
 * 参数检查通过返回 BMS_AFE_OK，否则 BMS_AFE_E_ARG。
 */
int afe_bq769_bind(afe_bq769_t *d, const bms_i2c_t *i2c, void *i2c_ctx,
                   uint8_t cells);

/*
 * 绑定板级钩子。没有 WKUP 引脚的平台不调这个，
 * 之后 wake 会返回 E_ARG，而 init 也不会尝试自动唤醒。
 */
void afe_bq769_set_board(afe_bq769_t *d, const bms_afe_board_t *board);

/*
 * 外部温感路数。按板的实际接线设置，不由串数推断 ——
 * 15 串的板子也可能只焊了一路 NTC。
 */
int afe_bq769_set_temps(afe_bq769_t *d, uint8_t n);

/* 操作表，可直接交给 bms_afe_init */
const bms_afe_ops_t *afe_bq769_ops(void);

/* 寄存器级读写，对外暴露供诊断与测试使用 */
int afe_bq769_read_reg(afe_bq769_t *d, uint8_t reg, uint8_t *val);
int afe_bq769_write_reg(afe_bq769_t *d, uint8_t reg, uint8_t val);

/* CRC8（多项式 0x07，初值 0x00），标准校验向量 "123456789" 得 0xF4 */
uint8_t afe_bq769_crc8(const uint8_t *data, uint8_t len);

/*
 * 保护阈值的寄存器编码（TI SLUSBK2 第 7.5 节，Table 7-12 / 7-13）。
 *
 * OV_TRIP / UV_TRIP 存的不是完整的 14 位码，而是它的**中间 8 位**，
 * 高 2 位与低 4 位由芯片固定：
 *
 *   OV_TRIP:  10 | OV_T[7:0] | 1000      → 基址 0x2008，步进 16
 *   UV_TRIP:  01 | UV_T[7:0] | 0000      → 基址 0x1000，步进 16
 *
 * 所以换算要写成 `(adc14 >> 4) & 0xFF`，而不是取最高 8 位。
 * 可编码区间是基址 + 0x0FFF：
 *
 *   OV: 0x2000–0x2FFF → 约 3141–4689 mV
 *   UV: 0x1000–0x1FFF → 约 0–3140 mV
 *
 * 步进 16 个 ADC 单位 ≈ 6 mV，往返误差不超过半个步进（3 mV）。
 */
#define BQ_OV_TRIP_BASE 0x2008u
#define BQ_UV_TRIP_BASE 0x1000u

uint8_t afe_bq769_ov_trip(const afe_bq769_t *d, uint16_t mv);
uint8_t afe_bq769_uv_trip(const afe_bq769_t *d, uint16_t mv);
uint16_t afe_bq769_ov_mv(const afe_bq769_t *d, uint8_t trip);
uint16_t afe_bq769_uv_mv(const afe_bq769_t *d, uint8_t trip);

/*
 * 由温度反推热敏电阻分压（mV），是查表的逆运算。
 * 供寄存器模型构造 TS1 用，也可用于自检：把读回的温度再转成 mV，
 * 与实际分压比对，能判断换算表有没有被改坏。
 */
int32_t afe_bq769_temp_to_mv(int16_t dc);

#endif /* AFE_BQ769_H */
