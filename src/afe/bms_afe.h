/*
 * bms_afe.h —— AFE（模拟前端）抽象层
 *
 * AFE 是电芯组与 MCU 之间的那一层。电芯串联后端电压可达几十伏，
 * MCU 的 ADC 量程只有 0–3.3 V，中间必须有人把每节电压搬到可测范围，
 * 同时把电流（分流电阻压差）与温度（NTC 分压）也采下来，
 * 并用比较器直接驱动充放电 FET —— 软件死机时保护仍然有效。
 *
 * 抽象的意义：业务层（SOC / 保护状态机 / CAN 上报）只认物理量。
 * 换 AFE 型号只换 ops 表，bms_soc.c / bms_protect.c 一行不动；
 * 没有硬件时用 afe_sim 的寄存器模型顶上，测的还是同一份驱动代码。
 */
#ifndef BMS_AFE_H
#define BMS_AFE_H

#include <stdint.h>

/* 单个 AFE 能接的最大串数，BQ76940 是 15 串，留一点余量 */
#define BMS_AFE_MAX_CELLS 16

/*
 * 最多几路外部温感。
 * BQ76940 有 TS1/TS2/TS3 三个引脚，BQ76930 两个，BQ76920 一个。
 */
#define BMS_AFE_MAX_TEMPS 3

/* 返回码 */
#define BMS_AFE_OK        0
#define BMS_AFE_E_ARG    (-1)   /* 参数或状态不合法 */
#define BMS_AFE_E_IO     (-2)   /* 传输层失败：NACK、超时、器件未上电 */
#define BMS_AFE_E_CRC    (-3)   /* 帧 CRC 校验失败 */
#define BMS_AFE_E_RANGE  (-4)   /* 读数超出可解释范围 */

/*
 * SYS_STAT 故障位，与 BQ769x0 的寄存器位一一对应。
 * 这是 AFE 硬件自己判出来的，和 bms_protect 的软件状态机是两条独立的判据：
 * 软件判得慢但能看趋势，硬件判得快但只有阈值。
 */
#define BMS_AFE_F_OCD     0x0001u   /* 放电过流 */
#define BMS_AFE_F_SCD     0x0002u   /* 放电短路 */
#define BMS_AFE_F_OV      0x0004u   /* 单体过压 */
#define BMS_AFE_F_UV      0x0008u   /* 单体欠压 */
#define BMS_AFE_F_ALERT   0x0010u   /* ALERT 引脚置位 */
#define BMS_AFE_F_XREADY  0x0020u   /* 器件未就绪 */
#define BMS_AFE_F_WAKE    0x0040u   /* 被唤醒 */
#define BMS_AFE_F_CC_RDY  0x0080u   /* 库伦计数待读 */

/* 一次完整采样的结果 */
typedef struct
{
    uint8_t  cells;                       /* 本帧有效的串数 */
    uint16_t cell_mv[BMS_AFE_MAX_CELLS];  /* 每节电压，mV */
    uint32_t pack_mv;                     /* 整包电压，mV */
    int32_t  current_ma;                  /* 充电为正、放电为负，mA */

    /*
     * 温度。temp_dc 是各路中的最高值，保留这个字段名是因为
     * 过温保护与 SOC 都按最热的一节判断。
     *
     * temp_min_dc 供低温禁充使用：只要有一节低于阈值就不许充电，
     * 用最高值判断会漏掉局部过冷。
     */
    int16_t  temp_dc;                     /* 最高单体温度，0.1 ℃ */
    int16_t  temp_min_dc;                 /* 最低单体温度，0.1 ℃ */
    uint8_t  temps;                       /* 有效路数，0 表示没有温度数据 */
    uint16_t faults;                      /* BMS_AFE_F_* 位或 */
} bms_afe_sample_t;

/*
 * AFE 操作表。ctx 由实现自己解释，业务层不关心。
 *
 * read 一次把电压、电流、温度、故障位全取回来：分多次取会让
 * 同一次保护判断用上不同时刻的采样，电流突变时结论会自相矛盾。
 */
typedef struct
{
    int (*init)(void *ctx);
    int (*read)(void *ctx, bms_afe_sample_t *out);
    int (*set_fet)(void *ctx, int chg_on, int dsg_on);
    int (*read_faults)(void *ctx, uint16_t *bits);
    int (*clear_faults)(void *ctx);

    /*
     * 被动均衡开关。bit i 对应第 i+1 节（从 0 数）。
     *
     * BQ769x0 的相邻两节不能同时均衡 —— 它们共用采样引脚，
     * 同时导通会把两节短接。实现必须拒绝相邻位，而不是信任调用方。
     */
    int (*set_balance)(void *ctx, uint16_t mask);

    /*
     * 进船模式：切断输出并让芯片进入低功耗关断，直到 WKUP 脉冲把它叫醒。
     *
     * 调用之后芯片不再应答 I2C，必须重新 init 才能继续用。
     * 副作用是主回路断电，所以只能在「准备长期存放」或「断电关机」时调。
     */
    int (*ship)(void *ctx);

    /* 唤醒脉冲。没有 WKUP 引脚的平台（比如单元测试的纯寄存器模型）返回 E_ARG */
    int (*wake)(void *ctx);
} bms_afe_ops_t;

typedef struct
{
    const bms_afe_ops_t *ops;
    void *ctx;
} bms_afe_t;

int bms_afe_init(bms_afe_t *afe, const bms_afe_ops_t *ops, void *ctx);
int bms_afe_read(bms_afe_t *afe, bms_afe_sample_t *out);
int bms_afe_set_fet(bms_afe_t *afe, int chg_on, int dsg_on);
int bms_afe_read_faults(bms_afe_t *afe, uint16_t *bits);
int bms_afe_clear_faults(bms_afe_t *afe);
int bms_afe_set_balance(bms_afe_t *afe, uint16_t mask);
int bms_afe_ship(bms_afe_t *afe);
int bms_afe_wake(bms_afe_t *afe);

#endif /* BMS_AFE_H */
