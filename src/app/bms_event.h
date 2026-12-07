#ifndef BMS_EVENT_H
#define BMS_EVENT_H

#include <stdint.h>

/*
 * 运行期事件日志。
 *
 * 和 DTC 的分工：DTC 记「哪个部件坏了」，走 ISO 14229 的老化、快照、状态位那一套；
 * 事件记「刚才发生了什么」，只保留最近若干条，用于事后复盘。
 * 两者不能合并 —— 往 DTC 里塞「复位」这类系统事件会污染老化计数：
 * 一条从没被测过的故障，会因为这些事件被算成「本循环已测试」。
 *
 * 存在 RAM 里，掉电即失。跨复位必须留的信息（复位原因）单独持久化，不走这里。
 */

#define BMS_EVENT_CAP 16

typedef enum
{
    BMS_EVT_NONE = 0,
    BMS_EVT_RESET,         /* arg = 复位原因 */
    BMS_EVT_WDT_TRIP,      /* arg = 超时任务掩码 */
    BMS_EVT_NVM_ROLLBACK,  /* arg = 回退到的版本号 */
    BMS_EVT_CAN_BUSOFF,    /* arg = 累计进入次数 */
    BMS_EVT_PROTECT_ENTER, /* arg = 故障位低 8 位 */
    BMS_EVT_PROTECT_EXIT,
    BMS_EVT_FLASH_ERROR, /* arg = 出错阶段 */
    BMS_EVT_SHIP_MODE    /* 进入船模式 */
} bms_event_type_t;

typedef struct
{
    uint16_t type;
    uint8_t arg;
    uint8_t reserved; /* 显式占位，避免结构体内出现未初始化填充 */
    uint32_t at_ms;   /* 发生时的运行时间 */
    uint32_t seq;     /* 递增序号，用来判断中间是否丢过 */
} bms_event_t;

typedef struct
{
    bms_event_t slot[BMS_EVENT_CAP];
    uint32_t head;  /* 下一条写入位置 */
    uint32_t count; /* 累计写入条数，可以超过容量 */
    uint32_t seq;
} bms_event_log_t;

void bms_event_init(bms_event_log_t *log);

void bms_event_push(bms_event_log_t *log, bms_event_type_t type, uint8_t arg, uint32_t now_ms);

/*
 * 按时间顺序取第 i 条，i = 0 是最旧的一条。
 * 返回 0 表示越界或日志为空。容量满后最旧的会被覆盖，count 仍持续增长。
 */
int bms_event_at(const bms_event_log_t *log, uint32_t i, bms_event_t *out);

/* 当前仍保留在缓冲里的条数，最多 BMS_EVENT_CAP */
uint32_t bms_event_retained(const bms_event_log_t *log);

const char *bms_event_type_name(bms_event_type_t type);

#endif
