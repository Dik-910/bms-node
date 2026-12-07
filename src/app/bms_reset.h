#ifndef BMS_RESET_H
#define BMS_RESET_H

#include <stdint.h>

/*
 * 复位原因。
 *
 * 电池簇无人值守，「上次为什么重启」必须能查：升级失败、看门狗、掉电
 * 三种情况的处理方式完全不同，笼统记一条「复位」等于没记。
 *
 * MCU 上读 RCC_CSR；PC 上没有寄存器，用环境变量 BMS_RESET_CAUSE 模拟，
 * 让测试能覆盖每一条分支。取值与 bms_reset_cause_name 输出的文本一一对应。
 */
typedef enum
{
    BMS_RESET_POWER_ON = 0, /* 上电或掉电恢复 */
    BMS_RESET_PIN,          /* 外部复位引脚 */
    BMS_RESET_WATCHDOG,     /* 看门狗超时 */
    BMS_RESET_SOFTWARE,     /* 软件请求，例如升级完成后主动复位 */
    BMS_RESET_BROWNOUT,     /* 供电欠压 */
    BMS_RESET_LOCKUP,       /* 内核锁定 */
    BMS_RESET_UNKNOWN
} bms_reset_cause_t;

/* 名称用于日志与 DID 文本，返回静态字符串，调用方不要释放 */
const char *bms_reset_cause_name(bms_reset_cause_t cause);

/* 文本转原因，未知文本返回 BMS_RESET_UNKNOWN */
bms_reset_cause_t bms_reset_cause_parse(const char *text);

/*
 * 读取本次复位原因。启动时调用一次。
 * PC 端从环境变量 BMS_RESET_CAUSE 取，未设置时按上电处理。
 */
bms_reset_cause_t bms_reset_cause_read(void);

#endif
