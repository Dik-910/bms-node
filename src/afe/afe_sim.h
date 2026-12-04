/*
 * afe_sim.h —— BQ769x0 的寄存器级模型
 *
 * 目的不是「假装有电池」，而是让 afe_bq769.c 里那一份真实驱动代码
 * 在 PC 上被完整执行：CRC 帧、寄存器读写、14 位换算、NTC 查表、FET 位操作，
 * 一行都不跳过。板子到了只需要换掉 xfer 的实现（HAL_I2C 或 i2c-dev），
 * 驱动层不去重写。
 *
 * 模拟的边界说清楚：
 *   - 只实现驱动用到的寄存器，其余读回 0
 *   - 不做 ADC 噪声与时序延迟，读数永远是理想值
 *   - 不模拟 SHIP / WKUP 时序，上电即视为已唤醒
 *   - 故障位由测试注入，不根据电压自动判定（硬件保护是另一套逻辑）
 */
#ifndef AFE_SIM_H
#define AFE_SIM_H

#include "afe_bq769.h"

typedef struct
{
    uint8_t  addr7;
    uint8_t  regs[256];                      /* 寄存器映像 */

    uint8_t  cells;
    uint16_t cell_mv[BMS_AFE_MAX_CELLS];     /* 每节真值 */
    int32_t  current_ma;                     /* 真值，充电为正 */
    int32_t  ts_mv[BMS_AFE_MAX_TEMPS];       /* 各路热敏电阻两端电压真值 */
    uint16_t shunt_mohm;

    /*
     * 增益与偏移没有独立字段：真芯片上它们只有「校准寄存器」这一个来源，
     * 模型里再存一份就会出现「改了寄存器、换算还是老值」的分叉。
     * 需要不同的校准值就写 BQ_REG_ADCGAIN1/2 与 BQ_REG_ADCOFFSET。
     */

    uint8_t  faults;                         /* 写进 SYS_STAT 的故障位 */
    uint8_t  ctrl1;
    uint8_t  ctrl2;
    uint8_t  cc_cfg;

    uint8_t  powered;                        /* 0 = 器件未应答，所有事务失败 */
    uint8_t  crc_fault;                      /* 非 0 = 接下来这么多次读的 CRC 被篡改 */

    /* 船模式与唤醒 */
    uint8_t  shut_step;                      /* 解锁序列走到第几步：0/1/2 */
    uint8_t  waking;                         /* 已收到上升沿，正在等启动完成 */
    uint8_t  wake_level;                     /* WKUP 引脚当前电平 */
    uint32_t wake_ms;                        /* 自上升沿起的累计等待时间 */
    uint32_t wake_pulses;                    /* 收到的脉冲次数，供观测 */

    uint32_t xfers;
    uint32_t writes;
    uint32_t crc_rejects;
} afe_sim_t;

/* cells 为串数，默认 5 串 3300 mV、电流 0、25 ℃、378 µV/LSB、44 mV 偏移 */
void afe_sim_init(afe_sim_t *s, uint8_t cells);

void afe_sim_set_cell(afe_sim_t *s, uint8_t idx, uint16_t mv);
void afe_sim_set_current(afe_sim_t *s, int32_t ma);
void afe_sim_set_ts1_mv(afe_sim_t *s, int32_t mv);
void afe_sim_set_ts_mv(afe_sim_t *s, uint8_t idx, int32_t mv);
void afe_sim_set_faults(afe_sim_t *s, uint8_t bits);

/* 取一份传输层实现，交给 afe_bq769_bind 的第二个参数 */
const bms_i2c_t *afe_sim_i2c(void);

/*
 * 板级钩子：模型里的 WKUP 引脚与虚拟时间。
 *
 * 模型会按手册的行为响应：写对 0x00/0x01/0x02 序列就掉电，
 * 收到上升沿后累计等待满 BQ_WAKE_BOOT_MS 才恢复应答。
 * 返回的结构体里 ctx 指向 s，调用方负责让 s 比驱动活得久。
 */
bms_afe_board_t afe_sim_board(afe_sim_t *s);

#endif /* AFE_SIM_H */
