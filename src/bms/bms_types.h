/*
 * bms_types.h —— BMS 层共用的数据类型与默认参数
 *
 * 全部用整数定点，不用浮点：
 * 目标芯片可能是没有 FPU 的 Cortex-M0/M3，浮点运算靠软件模拟，
 * 一次除法几百个周期 —— 在 10ms 的采样周期里这是浪费。
 * 电压用 mV、电流用 mA、温度用 0.1℃、SOC 用 0.1%。
 */
#ifndef BMS_TYPES_H
#define BMS_TYPES_H

#include <stdint.h>

/* 默认电池配置：13 串、100Ah（48V 级储能包） */
#define BMS_DEFAULT_CELLS        13
#define BMS_DEFAULT_Q_MAH        100000u   /* 100 Ah */

/*
 * 支持的最大串数。
 *
 * 定义在这一层而不是 afе 层：单节电压要随采样一起传给业务层，
 * 如果这里引用 AFE 的常量，业务层就被绑上了具体的采样芯片。
 */
#define BMS_CELLS_MAX            16

/* 采样周期：10 ms（100 Hz）。与 CAN 上报解耦，上报是 50~100ms 一次 */
#define BMS_SAMPLE_PERIOD_MS     10u

/*
 * 一次采样。
 *
 * 报文的电流约定沿用 can-node 的 DBC：充电为正、放电为负。
 * 这个约定要写死在结构体注释里 —— 保护逻辑和 SOC 积分都依赖它，
 * 一旦某处反了，表现为「充电时 SOC 下降」，排查起来非常费时。
 */
typedef struct
{
    uint32_t pack_mv;      /* 包端电压，mV */
    int32_t  current_ma;   /* 充电为正、放电为负，mA */
    int16_t  temp_dc;      /* 最高单体温度，0.1℃ */
    int16_t  temp_min_dc;  /* 最低单体温度，0.1℃；只有一路时与 temp_dc 相同 */
    uint8_t  temps;        /* 温度路数，0 表示未知（按单点处理） */

    /*
     * 单节电压。cells_n 为 0 表示这一路没有单节数据（比如场景源、
     * 或者 AFE 读失败），此时保护只按包电压判断。
     *
     * 放在结构体里而不是用指针：随 raw / filt 一起传递，生命周期清楚，
     * 也不会出现「指针指向的数组已被下一帧覆盖」这种问题。
     */
    uint8_t  cells_n;
    uint16_t cell_mv[BMS_CELLS_MAX];
} bms_sample_t;

/* 保护动作：上层据此控制主回路 */
typedef enum
{
    BMS_RELAY_CLOSED = 0,  /* 闭合，允许充放电 */
    BMS_RELAY_OPEN   = 1,  /* 断开 */
} bms_relay_t;

#endif
