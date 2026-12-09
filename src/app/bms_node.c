/*
 * bms_node.c —— BMS 节点主程序
 *
 * 采样源说明（这一版是演示用的，不是最终形态）：
 *   用一段场景脚本按时间给出「包压 / 电流 / 温度」，走完整生命周期：
 *   静置 -> 充电 -> 过压告警 -> 过压保护 -> 回落恢复 -> 正常。
 *   真实硬件上这里换成 ADC + 定时器触发采样，其余代码一行不改 ——
 *   滤波、SOC、保护、UDS、CAN 上报都不依赖采样从哪来。
 *
 * 主循环分工：
 *   10ms   采样 -> 滤波 -> SOC 积分 -> 保护判断
 *   100ms  CAN 上报（0x200 PackData）
 *   随时   UDS 请求处理（ISO-TP 收上来，响应发回去）
 */
/* c99 下 clock_gettime / usleep 需要显式打开扩展声明（与 can-node 一致） */
#define _DEFAULT_SOURCE

#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "afe_bq769.h"
#include "afe_i2cdev.h"
#include "afe_sim.h"
#include "bms_afe.h"
#include "bms_app.h"
#include "bms_balance.h"
#include "bms_contactor.h"
#include "bms_dtc.h"
#include "bms_event.h"
#include "bms_filter.h"
#include "bms_persist.h"
#include "bms_protect.h"
#include "bms_reset.h"
#include "bms_soc.h"
#include "bms_soh.h"
#include "bms_types.h"
#include "bms_watchdog.h"

#include "FreeRTOS.h"
#include "semphr.h"

#include "bms_sched.h"

#include "can_driver.h"
#include "can_driver_socketcan.h"
#include "can_matrix.h"
#include "dtc.h"
#include "isotp.h"
#include "nvm_file.h"
#include "nvm_store.h"
#include "uds.h"

#define ID_PACK_DATA   0x200
#define ID_REQUEST     0x7E0
#define ID_RESPONSE    0x7E8

#define TX_PERIOD_MS   100

/* ---------- 全局运行状态（UDS 回调需要读取） ---------- */

/*
 * 可靠性三件套放在这里，不是放在 main 附近：DID 回调 read_reset_cause 与
 * read_event_log 在文件前部，必须先见到声明。
 */
static bms_reset_cause_t g_reset_cause = BMS_RESET_POWER_ON;
static bms_watchdog_t    g_wd;
static bms_event_log_t   g_events;
static uint32_t          g_wd_reported; /* 已上报过的超时任务集合 */

static volatile int g_stop;

static bms_prot_t   g_prot;
static bms_soc_t    g_soc;
static bms_soh_t    g_soh;
static bms_sample_t g_raw;      /* 未滤波 */
static bms_sample_t g_filt;     /* 滤波后，用于上报与展示 */

static bms_chan_t g_ch_mv, g_ch_ma, g_ch_tc;

/* AFE 模式下的单体极值。0 表示没有单节数据（场景源只有包级量） */
static uint16_t g_cell_min;
static uint16_t g_cell_max;

/* 最近一次采到的各节电压，均衡策略的输入 */
static uint16_t g_cell_mv[BMS_AFE_MAX_CELLS];
static uint8_t  g_cells;

/*
 * 采样任务产出的快照。协议侧只读它，不直接读算法状态 ——
 * 「谁写谁读」因此是明确的，加锁的地方也只有一处。
 */
typedef struct
{
    uint32_t pack_mv;
    int32_t  current_ma;
    int16_t  temp_dc;
    int32_t  soc;
    int32_t  soh;
    uint32_t efc;
    uint32_t throughput_mah;
    uint16_t prot_state;
    uint16_t prot_faults;
    uint16_t cell_min;
    uint16_t cell_max;
    uint16_t bal_mask;
    uint32_t corrections;
    int16_t  temp_min_dc;
    int16_t  dt_dc;
    int32_t  chg_limit_ma;
    int32_t  dsg_limit_ma;
    uint8_t  chg_allowed;
    uint8_t  chg_inhibit;
    uint8_t  ctl_state;
    uint16_t ctl_faults;
    uint32_t bus_mv;
    uint8_t  n_cells;
    uint16_t cells[BMS_AFE_MAX_CELLS];
} app_state_t;

static void snap_get(app_state_t *out);

/* 写在前面：0x0201 的写处理也要用它，那个函数在快照实现之前 */
static app_state_t       g_snap;
static SemaphoreHandle_t g_snap_lock;

/*
 * 采样源。三种：
 *   SRC_SCENE  纯场景值，不碰 AFE（默认）
 *   SRC_SIM    afe_sim 寄存器模型，驱动跑真代码
 *   SRC_I2CDEV 真实 i2c-dev，驱动对着物理器件 —— 板子到了用这个
 */
#define SRC_SCENE   0
#define SRC_SIM     1
#define SRC_I2CDEV  2

typedef struct
{
    int             afe_mode;
    afe_sim_t       sim;
    afe_i2cdev_t    i2cdev;
    bms_afe_board_t board;
    afe_bq769_t     drv;
    bms_afe_t       afe;
} source_t;

/* 提到文件作用域：UDS 的船模式命令也要用到它 */
static source_t g_src;

static bms_balance_t g_bal;

/*
 * 主接触器。保护层只说「该不该闭合」，这一层负责「怎么安全地闭合」：
 * 先预充把母线抬到接近包压，再合主继，并监视粘连。
 */
static bms_contactor_t g_contact;
static int             g_last_ctl = -1;

/*
 * 母线电压与辅助触点。板子到之前用模型：
 *   主继闭合 → 母线等于包压；预充 → 一阶上升；断开 → 按泄放速度回落。
 * 故障注入用 --contactor-fault，见下面的 bus_model_step。
 */
#define BUS_FAULT_NONE    0
#define BUS_FAULT_WELD    1
#define BUS_FAULT_NOCLOSE 2

static uint32_t g_bus_mv;
static int      g_bus_fault = BUS_FAULT_NONE;

/* FET 输出。只在目标状态变化时写 I2C；失败后按 1 秒重试，避免刷总线 */
static uint8_t  g_fet_valid;
static uint8_t  g_fet_chg;
static uint8_t  g_fet_dsg;
static uint64_t g_fet_retry_ms;

static const uint8_t g_vin[17] = "LSVBM1234567890A";

/* ---------- 故障码 ---------- */

/* 码表与映射在 bms_dtc.c，见那里的注释（为什么只记保护级、为什么单独一层） */

/* 故障存储器。放在文件作用域而不是 uds_server_t 里：它要跨复位保持 */
static dtc_store_t g_dtcs;

/*
 * 参数区。用文件模拟 Flash，与 can-node 的 nvm_file 同源：
 * 掉电回退、双页交替这些行为才有地方验证。板子上换成扇区读写即可。
 */
#define NVM_SIZE 4096u

static nvm_file_ctx_t g_nvm_file;
static nvm_store_t    g_nvm;
static bms_persist_t  g_persist;
static int            g_persist_ok;   /* 参数区可用时才定期落盘 */

/*
 * 快照内容：包压 4 + 电流 4 + 温度 2 + SOC 2 + 保护状态 1 = 13 字节。
 * 用**原始采样**而不是滤波值 —— 滤波会把故障瞬间的峰值抹平，
 * 事后看快照会以为「当时只到 46000」，实际冲到过 48000。
 */
#define SNAPSHOT_LEN 13

static int snapshot_provider(uint32_t code, uint8_t *out, uint8_t max_len)
{
    int32_t soc;
    uint32_t mv = g_raw.pack_mv;
    int32_t ma = g_raw.current_ma;
    int16_t dc = g_raw.temp_dc;

    (void)code;

    if (max_len < SNAPSHOT_LEN)
        return 0;

    soc = bms_soc_get(&g_soc);

    out[0] = (uint8_t)(mv >> 24);
    out[1] = (uint8_t)((mv >> 16) & 0xFF);
    out[2] = (uint8_t)((mv >> 8) & 0xFF);
    out[3] = (uint8_t)(mv & 0xFF);

    out[4] = (uint8_t)((ma >> 24) & 0xFF);
    out[5] = (uint8_t)((ma >> 16) & 0xFF);
    out[6] = (uint8_t)((ma >> 8) & 0xFF);
    out[7] = (uint8_t)(ma & 0xFF);

    out[8] = (uint8_t)((dc >> 8) & 0xFF);
    out[9] = (uint8_t)(dc & 0xFF);

    out[10] = (uint8_t)((soc >> 8) & 0xFF);
    out[11] = (uint8_t)(soc & 0xFF);

    out[12] = (uint8_t)bms_prot_state(&g_prot);

    return SNAPSHOT_LEN;
}

/* ---------- 采样场景 ---------- */

typedef struct
{
    uint32_t hold_ms;
    uint32_t mv;
    int32_t  ma;
    int16_t  dc;
} scene_step_t;

/*
 * 13 串 LFP。阈值见 bms_prot_default_cfg：
 *   OV_WARN 46150 / OV_PROT 47450
 *   UV_WARN 39000 / UV_PROT 36400
 * 温度 45/55℃ 告警/保护
 */
static const scene_step_t g_scene[] =
{
    { 4000, 42900,      0, 250},   /* 静置：OCV 修正把 SOC 拉回真值 */
    { 4000, 43200,  15000, 260},   /* 充电 15A */
    { 3000, 46600,  20000, 310},   /* 过压告警 */
    { 2000, 48000,  20000, 330},   /* 过压保护 */
    /*
     * 回落阶段的电压要选在表的有效范围中部。
     * 之前用 44500mV（单节 3.42V）—— 那对 LFP 是「刚充满」的电压，
     * 静置后 OCV 修正会把 SOC 正确但突兀地拉到接近满值。
     * 不是算法错，是场景不符合物理：过压保护后电压不会停在满电附近。
     */
    { 5000, 43200,      0, 280},   /* 回落，恢复确认中 */
    { 9000, 42900,      0, 260},   /* 回正常 */
};

#define SCENE_STEPS (sizeof(g_scene) / sizeof(g_scene[0]))

static uint64_t now_ms(void)
{
    struct timespec ts;

    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000ull + (uint64_t)(ts.tv_nsec / 1000000);
}

static bms_sample_t scene_sample(uint64_t elapsed_ms)
{
    uint64_t acc = 0;

    for (size_t i = 0; i < SCENE_STEPS; i++)
    {
        acc += g_scene[i].hold_ms;
        if (elapsed_ms < acc)
        {
            bms_sample_t s;

            memset(&s, 0, sizeof(s));   /* 新增字段后必须清，否则 cells_n 是栈上的垃圾值 */

            s.pack_mv = g_scene[i].mv;
            s.current_ma = g_scene[i].ma;
            s.temp_dc = g_scene[i].dc;
            return s;
        }
    }

    /* 脚本跑完后保持最后一帧 */
    {
        bms_sample_t s;
        const scene_step_t *last = &g_scene[SCENE_STEPS - 1];

        memset(&s, 0, sizeof(s));

        s.pack_mv = last->mv;
        s.current_ma = last->ma;
        s.temp_dc = last->dc;
        return s;
    }
}

/* ---------- UDS DID 回调 ---------- */

static int read_reset_cause(uint8_t *out, uint8_t *len)
{
    out[0] = (uint8_t)g_reset_cause;
    *len = 1;
    return 0;
}

/*
 * 事件日志。DID 单条上限 32 字节，一条事件占 6 字节（type + arg + uptime32），
 * 所以一次最多给最近 5 条：1 + 5×6 = 31。
 * 第 0 字节是本次实际返回的条数，从旧到新排列。
 */
static int read_event_log(uint8_t *out, uint8_t *len)
{
    uint32_t n = bms_event_retained(&g_events);
    uint32_t first = (n > 5) ? (n - 5) : 0;
    uint32_t i;
    uint16_t off = 0;
    uint8_t shown = 0;

    for (i = first; i < n; i++)
    {
        bms_event_t e;

        if (!bms_event_at(&g_events, i, &e))
            break;

        out[off++] = (uint8_t)e.type;
        out[off++] = e.arg;
        out[off++] = (uint8_t)(e.at_ms >> 24);
        out[off++] = (uint8_t)(e.at_ms >> 16);
        out[off++] = (uint8_t)(e.at_ms >> 8);
        out[off++] = (uint8_t)(e.at_ms & 0xFF);
        shown++;
    }

    out[0] = shown;
    *len = (uint8_t)off;
    return 0;
}

static int read_cell_mv(uint8_t *out, uint8_t *len)
{
    app_state_t s;

    snap_get(&s);

    out[0] = (uint8_t)(s.pack_mv >> 8);
    out[1] = (uint8_t)(s.pack_mv & 0xFF);
    *len = 2;
    return 0;
}

static int read_current(uint8_t *out, uint8_t *len)
{
    /* int32，大端：ISO 14229 规定 UDS 报文用大端 */
    app_state_t s;
    int32_t v;

    snap_get(&s);
    v = s.current_ma;

    out[0] = (uint8_t)((v >> 24) & 0xFF);
    out[1] = (uint8_t)((v >> 16) & 0xFF);
    out[2] = (uint8_t)((v >> 8) & 0xFF);
    out[3] = (uint8_t)(v & 0xFF);
    *len = 4;
    return 0;
}

static int read_temp(uint8_t *out, uint8_t *len)
{
    app_state_t s;
    int16_t v;

    snap_get(&s);
    v = s.temp_dc;

    out[0] = (uint8_t)((v >> 8) & 0xFF);
    out[1] = (uint8_t)(v & 0xFF);
    *len = 2;
    return 0;
}

static int read_soc(uint8_t *out, uint8_t *len)
{
    app_state_t s;
    int32_t v;

    snap_get(&s);
    v = s.soc;

    out[0] = (uint8_t)((v >> 8) & 0xFF);
    out[1] = (uint8_t)(v & 0xFF);
    *len = 2;
    return 0;
}

/* 0x0108：SOH 千分比。没学到之前报 1000（未知按满值，不报 0） */
static int read_soh(uint8_t *out, uint8_t *len)
{
    app_state_t s;
    int32_t v;

    snap_get(&s);
    v = s.soh;

    out[0] = (uint8_t)((v >> 8) & 0xFF);
    out[1] = (uint8_t)(v & 0xFF);
    *len = 2;
    return 0;
}

/* 0x010A / 0x010B：单体最低 / 最高电压。场景源只有包级量时返回 0 */
static int read_cell_min(uint8_t *out, uint8_t *len)
{
    app_state_t s;

    snap_get(&s);

    out[0] = (uint8_t)(s.cell_min >> 8);
    out[1] = (uint8_t)(s.cell_min & 0xFF);
    *len = 2;
    return 0;
}

static int read_cell_max(uint8_t *out, uint8_t *len)
{
    app_state_t s;

    snap_get(&s);

    out[0] = (uint8_t)(s.cell_max >> 8);
    out[1] = (uint8_t)(s.cell_max & 0xFF);
    *len = 2;
    return 0;
}

/*
 * 0x0202 写 1：进船模式。
 *
 * 顺序要紧：先把状态落盘，再关断芯片。进去之后主回路断电、I2C 也不应答，
 * 那时再想保存就来不及了。
 */
static int write_ship_command(const uint8_t *in, uint8_t len)
{
    if (len != 1 || in[0] != 1)
        return -1;

    if (!g_src.afe_mode)
    {
        printf("[bms] ship: no AFE attached\n");
        fflush(stdout);
        return -1;
    }

    if (g_persist_ok)
        (void)bms_persist_save_now(&g_persist, (uint32_t)now_ms());

    if (bms_afe_ship(&g_src.afe) != BMS_AFE_OK)
    {
        printf("[bms] ship: chip did not accept the sequence\n");
        fflush(stdout);
        return -1;
    }

    printf("[bms] entered ship mode, outputs off until WKUP pulse\n");
    fflush(stdout);
    return 0;
}

/* 0x010D：充电是否允许。低温禁充生效时为 0 */
static int read_chg_allowed(uint8_t *out, uint8_t *len)
{
    app_state_t s;

    snap_get(&s);

    out[0] = s.chg_allowed ? 1 : 0;
    *len = 1;
    return 0;
}

/* 0x010E：最低单体温度，int16 大端，0.1℃ */
static int read_temp_min(uint8_t *out, uint8_t *len)
{
    app_state_t s;
    int16_t v;

    snap_get(&s);
    v = s.temp_min_dc;

    out[0] = (uint8_t)((v >> 8) & 0xFF);
    out[1] = (uint8_t)(v & 0xFF);
    *len = 2;
    return 0;
}

/* 0x010F：单体间温差，0.1℃。单路温感时为 0 */
static int read_temp_delta(uint8_t *out, uint8_t *len)
{
    app_state_t s;
    int16_t v;

    snap_get(&s);
    v = s.dt_dc;

    out[0] = (uint8_t)((v >> 8) & 0xFF);
    out[1] = (uint8_t)(v & 0xFF);
    *len = 2;
    return 0;
}

/* 0x0113：接触器状态（0 断开 / 1 预充 / 2 闭合 / 3 故障） */
static int read_contactor_state(uint8_t *out, uint8_t *len)
{
    app_state_t s;

    snap_get(&s);

    out[0] = s.ctl_state;
    *len = 1;
    return 0;
}

/* 0x0114：接触器故障位（bit14 粘连 / bit15 合闸失败） */
static int read_contactor_faults(uint8_t *out, uint8_t *len)
{
    app_state_t s;
    uint16_t v;

    snap_get(&s);
    v = s.ctl_faults;

    out[0] = (uint8_t)(v >> 8);
    out[1] = (uint8_t)(v & 0xFF);
    *len = 2;
    return 0;
}

/* 0x0115：母线电压，mV */
static int read_bus_mv(uint8_t *out, uint8_t *len)
{
    app_state_t s;
    uint32_t v;

    snap_get(&s);
    v = s.bus_mv;

    out[0] = (uint8_t)((v >> 24) & 0xFF);
    out[1] = (uint8_t)((v >> 16) & 0xFF);
    out[2] = (uint8_t)((v >> 8) & 0xFF);
    out[3] = (uint8_t)(v & 0xFF);
    *len = 4;
    return 0;
}

/* 0x0112：当前使用的容量，mAh */
static int read_q_used(uint8_t *out, uint8_t *len)
{
    uint32_t v = g_soc.q_mah;

    out[0] = (uint8_t)((v >> 24) & 0xFF);
    out[1] = (uint8_t)((v >> 16) & 0xFF);
    out[2] = (uint8_t)((v >> 8) & 0xFF);
    out[3] = (uint8_t)(v & 0xFF);
    *len = 4;
    return 0;
}

/* 0x0110 / 0x0111：允许充电 / 放电电流，int32 大端，mA */
static int read_chg_limit(uint8_t *out, uint8_t *len)
{
    app_state_t s;
    int32_t v;

    snap_get(&s);
    v = s.chg_limit_ma;

    for (int i = 0; i < 4; i++)
        out[i] = (uint8_t)((v >> (24 - 8 * i)) & 0xFF);

    *len = 4;
    return 0;
}

static int read_dsg_limit(uint8_t *out, uint8_t *len)
{
    app_state_t s;
    int32_t v;

    snap_get(&s);
    v = s.dsg_limit_ma;

    for (int i = 0; i < 4; i++)
        out[i] = (uint8_t)((v >> (24 - 8 * i)) & 0xFF);

    *len = 4;
    return 0;
}

/* 0x010C：均衡掩码，bit i = 第 i+1 节 */
static int read_balance_mask(uint8_t *out, uint8_t *len)
{
    app_state_t s;

    snap_get(&s);

    out[0] = (uint8_t)(s.bal_mask >> 8);
    out[1] = (uint8_t)(s.bal_mask & 0xFF);
    *len = 2;
    return 0;
}

/* 0x0109：等效全循环 ×1000，4 字节大端。1000 表示 1.0 个循环 */
static int read_efc(uint8_t *out, uint8_t *len)
{
    app_state_t s;
    uint32_t v;

    snap_get(&s);
    v = s.efc;

    out[0] = (uint8_t)((v >> 24) & 0xFF);
    out[1] = (uint8_t)((v >> 16) & 0xFF);
    out[2] = (uint8_t)((v >> 8) & 0xFF);
    out[3] = (uint8_t)(v & 0xFF);
    *len = 4;
    return 0;
}

static int read_prot_state(uint8_t *out, uint8_t *len)
{
    app_state_t s;

    snap_get(&s);

    out[0] = (uint8_t)s.prot_state;
    *len = 1;
    return 0;
}

static int read_faults(uint8_t *out, uint8_t *len)
{
    app_state_t s;
    uint16_t f;

    snap_get(&s);
    f = s.prot_faults;

    out[0] = (uint8_t)(f >> 8);
    out[1] = (uint8_t)(f & 0xFF);
    *len = 2;
    return 0;
}

/*
 * 已确认故障条数。
 *
 * g_prot.faults 是「此刻有没有越限」，掉下来就没了；这个数是「历史上一共
 * 确认过几笔」，只有清码或老化才会减少。上位机做健康度统计读这个，
 * 读 0x19 要组一整个多帧请求，不值得放在周期采集里。
 */
static int read_dtc_count(uint8_t *out, uint8_t *len)
{
    out[0] = (uint8_t)dtc_count_by_mask(&g_dtcs, DTC_STATUS_CONFIRMED);
    *len = 1;
    return 0;
}

/*
 * 保护阈值可写。演示「0x2E 写参数需要先解锁」这条链路，
 * 真实项目里这个值要落 Flash，本版本只改内存（掉电丢失）。
 */
static uint32_t g_ov_prot_mv = 47450;

static int read_ov_threshold(uint8_t *out, uint8_t *len)
{
    out[0] = (uint8_t)(g_ov_prot_mv >> 24);
    out[1] = (uint8_t)((g_ov_prot_mv >> 16) & 0xFF);
    out[2] = (uint8_t)((g_ov_prot_mv >> 8) & 0xFF);
    out[3] = (uint8_t)(g_ov_prot_mv & 0xFF);
    *len = 4;
    return 0;
}

static int write_ov_threshold(const uint8_t *in, uint8_t len)
{
    uint32_t v;

    if (len != 4)
        return -1;

    v = ((uint32_t)in[0] << 24) | ((uint32_t)in[1] << 16) |
        ((uint32_t)in[2] << 8) | (uint32_t)in[3];

    /* 拒绝明显不合理的值：写坏了阈值比不写更危险 */
    if (v < 40000 || v > 50000)
        return -1;

    /*
     * 先落盘再改运行态。写成功了而存储没跟上，重启后阈值会悄悄回退 ——
     * 这种「改过但没生效」比直接拒绝更难排查，所以存不下就整笔拒绝。
     */
    if (g_persist_ok)
    {
        uint32_t old = g_persist.params.ov_mv;

        g_persist.params.ov_mv = v;

        if (bms_persist_save_now(&g_persist, (uint32_t)now_ms()) <= 0)
        {
            g_persist.params.ov_mv = old;
            printf("[bms] OV threshold rejected: cannot persist\n");
            fflush(stdout);
            return -1;
        }
    }

    /* 改的是采样任务正在读的配置，用同一把锁，避免读到写了一半的状态 */
    if (g_snap_lock != 0)
        xSemaphoreTake(g_snap_lock, portMAX_DELAY);

    g_ov_prot_mv = v;
    g_prot.cfg.ov_prot_mv = v;

    if (g_snap_lock != 0)
        xSemaphoreGive(g_snap_lock);

    printf("[bms] OV protection threshold updated to %u mV\n", (unsigned)v);
    fflush(stdout);
    return 0;
}

static const uds_did_entry_t g_dids[] =
{
    {0xF190, 17, g_vin, 0, 0, UDS_SESSION_DEFAULT, 0},
    {0x0101, 0, 0, read_cell_mv,     0, UDS_SESSION_DEFAULT, 0},
    {0x0102, 0, 0, read_current,     0, UDS_SESSION_DEFAULT, 0},
    {0x0103, 0, 0, read_temp,        0, UDS_SESSION_DEFAULT, 0},
    {0x0104, 0, 0, read_soc,         0, UDS_SESSION_DEFAULT, 0},
    {0x0105, 0, 0, read_prot_state,  0, UDS_SESSION_DEFAULT, 0},
    {0x0106, 0, 0, read_faults,      0, UDS_SESSION_DEFAULT, 0},
    {0x0107, 0, 0, read_dtc_count,   0, UDS_SESSION_DEFAULT, 0},
    {0x0108, 0, 0, read_soh,         0, UDS_SESSION_DEFAULT, 0},
    {0x0109, 0, 0, read_efc,         0, UDS_SESSION_DEFAULT, 0},
    {0x010A, 0, 0, read_cell_min,    0, UDS_SESSION_DEFAULT, 0},
    {0x010B, 0, 0, read_cell_max,    0, UDS_SESSION_DEFAULT, 0},
    {0x010C, 0, 0, read_balance_mask, 0, UDS_SESSION_DEFAULT, 0},
    {0x010D, 0, 0, read_chg_allowed,  0, UDS_SESSION_DEFAULT, 0},
    {0x010E, 0, 0, read_temp_min,     0, UDS_SESSION_DEFAULT, 0},
    {0x010F, 0, 0, read_temp_delta,   0, UDS_SESSION_DEFAULT, 0},
    {0x0110, 0, 0, read_chg_limit,    0, UDS_SESSION_DEFAULT, 0},
    {0x0111, 0, 0, read_dsg_limit,    0, UDS_SESSION_DEFAULT, 0},
    {0x0112, 0, 0, read_q_used,       0, UDS_SESSION_DEFAULT, 0},
    {0x0113, 0, 0, read_contactor_state, 0, UDS_SESSION_DEFAULT, 0},
    {0x0114, 0, 0, read_contactor_faults, 0, UDS_SESSION_DEFAULT, 0},
    {0x0115, 0, 0, read_bus_mv,       0, UDS_SESSION_DEFAULT, 0},
    /*
     * 0x04xx 是 bms-node 专属段。
     * 0x0301 / 0x0302 在 can-studio 的 DID 表里已属于 can-node
     * （刷写摘要、故障存储概览），复用会让上位机按错误的格式解码。
     */
    {0x0401, 0, 0, read_reset_cause,  0, UDS_SESSION_DEFAULT, 0},
    {0x0402, 0, 0, read_event_log,    0, UDS_SESSION_DEFAULT, 0},
    {0x0201, 0, 0, read_ov_threshold, write_ov_threshold,
     UDS_SESSION_EXTENDED, 1},
    {0x0202, 0, 0, 0, write_ship_command, UDS_SESSION_EXTENDED, 1},
};

/* ---------- 上报 ---------- */

static void send_frame(can_driver_t *can, const uint8_t *data, uint8_t dlc)
{
    can_frame_t f;

    memset(&f, 0, sizeof(f));
    f.id = ID_PACK_DATA;
    f.dlc = dlc;
    memcpy(f.data, data, dlc);

    can_driver_send(can, &f);
}

/* ---------- 主循环 ---------- */

static void on_signal(int sig)
{
    (void)sig;
    g_stop = 1;
}



/* ---------- 调度相关的共享状态 ---------- */

/*
 * IO 对象。指向 main 里的局部变量，两种调度器都通过它访问总线与协议栈。
 * 存指针而不是复制结构体：can_driver_t 里有 fd，复制会变成两边各关一次。
 */
typedef struct
{
    can_driver_t *can;
    isotp_t      *tp;
    uds_server_t *srv;
    uint8_t      *req;
    uint8_t      *resp;
} app_io_t;

static app_io_t g_io;

static uint64_t g_t0;
static int      g_seconds;

static uint64_t g_last_sample;
static uint64_t g_last_tx;
static uint64_t g_last_log;
static uint64_t g_last_flush;
static uint64_t g_last_balance;
static int      g_last_state = -1;

/*
 * 发布快照。采样任务是唯一写者，其余任务只读 —— 争用只可能出现在读这一侧，
 * 临界区只有十几条赋值，不会拖慢 100 Hz 的时基。
 *
 * 为什么需要锁：SOC 的电荷累加是 int64，32 位 MCU 上读它不是原子的，
 * 不加锁会读到「高 32 位是新的、低 32 位是旧的」这种中间态。
 */
static void snap_publish(void)
{
    if (g_snap_lock != 0)
        xSemaphoreTake(g_snap_lock, portMAX_DELAY);

    g_snap.pack_mv        = g_filt.pack_mv;
    g_snap.current_ma     = g_filt.current_ma;
    g_snap.temp_dc        = g_filt.temp_dc;
    g_snap.soc            = bms_soc_get(&g_soc);
    g_snap.soh            = bms_soh_get(&g_soh);
    g_snap.efc            = bms_soh_efc_milli(&g_soh);
    g_snap.throughput_mah = bms_soh_throughput_mah(&g_soh);
    g_snap.prot_state     = (uint16_t)bms_prot_state(&g_prot);
    g_snap.prot_faults    = bms_prot_faults(&g_prot);
    g_snap.cell_min       = g_cell_min;
    g_snap.cell_max       = g_cell_max;
    g_snap.bal_mask       = g_bal.mask;
    g_snap.corrections    = g_soc.corrections;
    g_snap.temp_min_dc    = g_raw.temp_min_dc;
    g_snap.dt_dc          = bms_prot_dt_dc(&g_prot);
    g_snap.chg_allowed    = (uint8_t)bms_prot_charge_allowed(&g_prot);
    bms_prot_current_limits(&g_prot, &g_snap.chg_limit_ma, &g_snap.dsg_limit_ma);
    g_snap.chg_inhibit    = (uint8_t)bms_prot_chg_inhibited(&g_prot);
    g_snap.ctl_state      = (uint8_t)g_contact.state;
    g_snap.ctl_faults     = bms_contactor_faults(&g_contact);
    g_snap.bus_mv         = g_bus_mv;
    g_snap.n_cells        = g_cells;

    for (int i = 0; i < (int)g_cells && i < BMS_AFE_MAX_CELLS; i++)
        g_snap.cells[i] = g_cell_mv[i];

    if (g_snap_lock != 0)
        xSemaphoreGive(g_snap_lock);
}

static void snap_get(app_state_t *out)
{
    if (out == 0)
        return;

    if (g_snap_lock != 0)
        xSemaphoreTake(g_snap_lock, portMAX_DELAY);

    *out = g_snap;

    if (g_snap_lock != 0)
        xSemaphoreGive(g_snap_lock);
}

int bms_app_time_up(void)
{
    if (g_seconds <= 0)
        return 0;

    return (now_ms() - g_t0) / 1000u >= (uint64_t)g_seconds;
}

void bms_app_request_stop(void)
{
    g_stop = 1;
}

int bms_app_stopping(void)
{
    return g_stop != 0;
}

/* ---------- 采样源 ---------- */

/*
 * 两种来源：
 *
 *   scene —— 场景脚本直接给出包级量，不经过 AFE。演示与 CI 的默认路径。
 *   afe   —— 把场景拆成单节真值写进 BQ769x0 寄存器模型，再走完整驱动读回来，
 *            业务层拿到的是量化过的值（14 位 ADC、6 mV 步进的温度表）。
 *
 * 后者的意义是证明抽象层真的能插进主循环，而不只是在单测里跑通。
 * 它仍然不是真实硬件：芯片行为来自 afe_sim，不是 I2C 上的实物。
 */

static int source_init(source_t *src, int afe_mode, const char *i2c_path,
                       uint8_t i2c_addr)
{
    memset(src, 0, sizeof(*src));
    src->afe_mode = afe_mode;
    src->i2cdev.fd = -1;

    if (!afe_mode)
        return 0;

    /*
     * 真实器件：只换传输层与板级钩子，驱动与业务层代码一行不改。
     * 没接 WKUP 引脚时不能调 set_board —— 否则 init 会去拉一个不存在的引脚。
     */
    if (afe_mode == SRC_I2CDEV)
    {
        if (afe_i2cdev_open(&src->i2cdev, i2c_path, i2c_addr) != 0)
            return -1;

        if (afe_bq769_bind(&src->drv, afe_i2cdev_i2c(), &src->i2cdev,
                           BMS_DEFAULT_CELLS) != BMS_AFE_OK)
            return -1;

        if (afe_bq769_set_temps(&src->drv, 3) != BMS_AFE_OK)
            return -1;

        return bms_afe_init(&src->afe, afe_bq769_ops(), &src->drv);
    }

    afe_sim_init(&src->sim, BMS_DEFAULT_CELLS);

    if (afe_bq769_bind(&src->drv, afe_sim_i2c(), &src->sim,
                       BMS_DEFAULT_CELLS) != BMS_AFE_OK)
        return -1;

    /*
     * 绑上 WKUP 钩子。没有它，芯片从上电就在船模式里时 init 会直接失败；
     * 有了它，init 第一次读失败会自己补一次唤醒脉冲。
     */
    src->board = afe_sim_board(&src->sim);
    afe_bq769_set_board(&src->drv, &src->board);

    /* 三路温感：BQ76940 的 TS1/TS2/TS3 */
    if (afe_bq769_set_temps(&src->drv, 3) != BMS_AFE_OK)
        return -1;

    return bms_afe_init(&src->afe, afe_bq769_ops(), &src->drv);
}

static bms_sample_t source_sample(source_t *src, uint64_t elapsed_ms)
{
    bms_sample_t s = scene_sample(elapsed_ms);

    g_cell_min = 0;
    g_cell_max = 0;

    if (!src->afe_mode)
        return s;

    {
        bms_afe_sample_t a;
        int per = (int)(s.pack_mv / BMS_DEFAULT_CELLS);
        int i;

        for (i = 0; i < BMS_DEFAULT_CELLS && src->afe_mode == SRC_SIM; i++)
        {
            /*
             * ±2 mV 的固有偏差，外加第 4 节一个 42 mV 的偏差。
             * 后者是刻意的：没有它，均衡逻辑在演示里永远不会动作，
             * 也就没人能看出它到底通不通。
             */
            int off = (i % 5) - 2;

            if (i == 3)
                off += 42;
            int mv = per + off;

            if (mv < 0)
                mv = 0;

            afe_sim_set_cell(&src->sim, (uint8_t)i, (uint16_t)mv);
        }

        if (src->afe_mode == SRC_SIM)
            afe_sim_set_current(&src->sim, s.current_ma);

        /*
         * 三路温感。TS1 跟随场景温度，另外两路给 ±0.3℃ 的微小偏差，
         * 这样日志里能看到 tmin 与 dt 不是 0，同时不触发 10℃ 的温差告警。
         * 真实板子上这三路来自不同位置的 NTC。
         */
        if (src->afe_mode == SRC_SIM)
        {
            afe_sim_set_ts_mv(&src->sim, 0, afe_bq769_temp_to_mv(s.temp_dc));
            afe_sim_set_ts_mv(&src->sim, 1,
                              afe_bq769_temp_to_mv((int16_t)(s.temp_dc + 3)));
            afe_sim_set_ts_mv(&src->sim, 2,
                              afe_bq769_temp_to_mv((int16_t)(s.temp_dc - 3)));
        }

        if (bms_afe_read(&src->afe, &a) != BMS_AFE_OK)
            return s;      /* 读失败退回场景值，不让主循环卡住 */

        s.pack_mv = a.pack_mv;
        s.current_ma = a.current_ma;
        s.temp_dc = a.temp_dc;
        s.temp_min_dc = a.temp_min_dc;
        s.temps = a.temps;

        /*
         * 单节电压随采样一起交给业务层。
         * 保护要用它做单体判据 —— 只看包压会放过「一节过压、其余偏低」这种情况。
         */
        s.cells_n = (a.cells <= BMS_CELLS_MAX) ? a.cells : (uint8_t)BMS_CELLS_MAX;

        for (i = 0; i < (int)s.cells_n; i++)
            s.cell_mv[i] = a.cell_mv[i];

        g_cells = a.cells;

        for (i = 0; i < (int)a.cells; i++)
        {
            g_cell_mv[i] = a.cell_mv[i];

            if (g_cell_min == 0 || a.cell_mv[i] < g_cell_min)
                g_cell_min = a.cell_mv[i];
            if (a.cell_mv[i] > g_cell_max)
                g_cell_max = a.cell_mv[i];
        }
    }

    return s;
}


/* ---------- 三个业务步骤（两种调度共用） ---------- */

/*
 * 采样：100 Hz。这是整个节点的时基 —— 保护判断、SOC 积分、故障上报
 * 都挂在它上面，谁也不能让它漏拍。
 */

/* ---------- 母线电压模型 ---------- */

/*
 * 板子到之前，母线电压与辅助触点由这里产生。真实板上换成两路 ADC/GPIO，
 * 其余逻辑不变。
 *
 * 一阶上升的时间常数取 300 ms：常见变流器母线电容在几十毫法级，配预充
 * 电阻后涌流衰减的时间尺度就是这个量级。泄放按 50 mV/ms，约 1 s 把 52 V
 * 放到预充门槛以下 —— 与板上泄放电阻的实际值无关，只影响演示的观感。
 */
static uint32_t bus_model_step(uint32_t dt_ms)
{
    uint32_t pack = g_raw.pack_mv;

    if (g_bus_fault == BUS_FAULT_WELD)
    {
        /* 触点粘死：主继命令断开，母线依然等于包压 */
        g_bus_mv = pack;
        return g_bus_mv;
    }

    if (g_contact.main_on)
    {
        g_bus_mv = pack;
        return g_bus_mv;
    }

    if (g_contact.pre_on && g_bus_fault != BUS_FAULT_NOCLOSE)
    {
        int32_t gap = (int32_t)pack - (int32_t)g_bus_mv;

        if (gap > 0)
            g_bus_mv += (uint32_t)(gap * (int32_t)dt_ms / 300);

        return g_bus_mv;
    }

    /* 断开：泄放。合不上的故障下预充也不起作用，母线停在原地 */
    {
        uint32_t drop = 50u * dt_ms;

        g_bus_mv = (g_bus_mv > drop) ? (g_bus_mv - drop) : 0u;
    }

    return g_bus_mv;
}

void bms_app_sample(void)
{
    uint64_t now = now_ms();
    uint32_t dt;

    /*
     * 心跳打在入口而不是末尾：看门狗要发现的是「没被调度到」和「卡在函数里」。
     * 放在末尾，提前 return 的分支会漏打；放在入口，只要任务被调用就算活着，
     * 真卡死时下一轮进不来，心跳自然过期。
     */
    bms_watchdog_beat(&g_wd, BMS_WD_TASK_SAMPLE, (uint32_t)now);

    if (now - g_last_sample < BMS_SAMPLE_PERIOD_MS)
        return;

    dt = (uint32_t)(now - g_last_sample);

    g_raw = source_sample(&g_src, now - g_t0);

    /* 三路独立滤波：电压慢变、电流快变、温度几乎不变 */
    g_filt.pack_mv    = (uint32_t)bms_chan_push(&g_ch_mv, (int32_t)g_raw.pack_mv);
    g_filt.current_ma = bms_chan_push(&g_ch_ma, g_raw.current_ma);
    g_filt.temp_dc    = (int16_t)bms_chan_push(&g_ch_tc, g_raw.temp_dc);

    /*
     * SOC 用原始电流积分：滤波会引入滞后，积分不需要平滑。
     * SOH 紧跟其后，并把「刚才是不是发生了 OCV 修正」告诉它 ——
     * 容量学习只认 OCV 定死的端点。
     */
    {
        uint32_t corr_before = g_soc.corrections;

        bms_soc_step(&g_soc, g_raw.current_ma, g_raw.pack_mv, g_raw.temp_dc, dt);

        bms_soh_step(&g_soh, g_raw.current_ma, bms_soc_get(&g_soc),
                     g_soc.corrections != corr_before, dt);
    }

    /*
     * SOH 学到的容量回流。
     *
     * 只在学习次数足够、且与当前使用值差 2% 以上时更新。
     * bms_soc_set_capacity 会把基准点挪到当前 SOC、电荷清零，
     * 所以 SOC 读数连续，只是之后的积分按新容量算。
     */
    {
        uint32_t q_new;
        uint32_t q_old = g_soc.q_mah;

        if (bms_soh_pending_capacity(&g_soh, q_old, &q_new) &&
            bms_soc_set_capacity(&g_soc, q_new) == 0)
        {
            printf("[bms] t=%5llums  soh: capacity applied, %u -> %u mAh\n",
                   (unsigned long long)(now - g_t0),
                   (unsigned)q_old, (unsigned)q_new);
            fflush(stdout);
        }
    }

    bms_prot_step(&g_prot, &g_raw, &g_filt, dt);

    /*
     * 主接触器时序。
     *
     * 请求来自保护层：保护断开期间不允许重新合闸，恢复后也要重新走预充 ——
     * 保护动作往往伴随主回路断开，母线是否还带电是未知的，直接合闸有涌流风险。
     */
    {
        int      aux;
        uint32_t bus = bus_model_step(dt);

        /*
         * 辅助触点。模型里它机械联动主触点：
         * 粘连故障时恒闭合，合不上的故障时恒断开。
         * 板子上没有这条信号时传 -1，时序层会自动改用母线判据。
         */
        if (g_bus_fault == BUS_FAULT_WELD)
            aux = 1;
        else if (g_bus_fault == BUS_FAULT_NOCLOSE)
            aux = 0;
        else
            aux = g_contact.main_on;

        bms_contactor_step(&g_contact,
                           bms_prot_relay(&g_prot) == BMS_RELAY_CLOSED,
                           g_raw.pack_mv, bus, aux, dt);
    }

    /* 保护位与接触器位拼在一起上报：两者都是「需要事后追溯」的故障 */
    bms_dtc_sync(&g_dtcs,
                 (uint16_t)(g_prot.faults | bms_contactor_faults(&g_contact)),
                 (uint32_t)now);

    /*
     * FET 输出。
     *
     * 保护状态决定总开关，低温禁充只关充电管 —— 两者必须分开：
     * 0℃ 以下可以放电，但充电会在负极析锂。
     *
     * 只在目标状态变化时写 I2C：每 10ms 写一次既没必要，
     * 也会把总线错误淹没在正常写里。失败按 1 秒重试。
     */
    if (g_src.afe_mode)
    {
        /*
         * 主回路通断以接触器为准，不再直接看保护状态：
         * 保护恢复后接触器还要走一遍预充，这段窗口里管子必须保持断开。
         */
        uint8_t chg = (uint8_t)(g_contact.main_on && bms_prot_charge_allowed(&g_prot));
        uint8_t dsg = (uint8_t)g_contact.main_on;

        if ((!g_fet_valid || chg != g_fet_chg || dsg != g_fet_dsg) &&
            (!g_fet_valid || now - g_fet_retry_ms >= 1000u))
        {
            g_fet_retry_ms = now;

            if (bms_afe_set_fet(&g_src.afe, chg, dsg) == BMS_AFE_OK)
            {
                printf("[bms] t=%5llums  fet chg=%u dsg=%u%s\n",
                       (unsigned long long)(now - g_t0), chg, dsg,
                       bms_prot_chg_inhibited(&g_prot) ? " (low temp charge inhibit)" : "");
                fflush(stdout);

                g_fet_valid = 1;
                g_fet_chg = chg;
                g_fet_dsg = dsg;
            }
        }
    }

    snap_publish();

    /*
     * 状态变化是最有信息量的日志，必须放在 100 Hz 的采样里。
     * 放到一秒一次的维护任务里，短于 1 秒的跳变就会被漏掉。
     */
    if (g_last_state != (int)g_prot.state)
    {
        printf("[bms] t=%5llums  state %d -> %d  faults=0x%04X relay=%s\n",
               (unsigned long long)(now - g_t0), g_last_state, g_prot.state,
               g_prot.faults,
               bms_prot_relay(&g_prot) == BMS_RELAY_OPEN ? "OPEN" : "CLOSED");
        fflush(stdout);

        /*
         * 保护跳变进事件日志。只记低 8 位故障位：
         * 高 8 位是保护类，低 8 位是告警类，跳变点看低 8 位就够定位。
         */
        if (g_prot.state == BMS_PROT_PROTECT)
            bms_event_push(&g_events, BMS_EVT_PROTECT_ENTER,
                           (uint8_t)(g_prot.faults & 0xFF), (uint32_t)(now - g_t0));
        else if (g_last_state == (int)BMS_PROT_PROTECT)
            bms_event_push(&g_events, BMS_EVT_PROTECT_EXIT,
                           (uint8_t)(g_prot.faults & 0xFF), (uint32_t)(now - g_t0));

        g_last_state = g_prot.state;
    }

    if (g_last_ctl != (int)g_contact.state)
    {
        printf("[bms] t=%5llums  contactor %s -> %s  bus=%umV\n",
               (unsigned long long)(now - g_t0),
               bms_contactor_state_name((bms_contactor_state_t)g_last_ctl),
               bms_contactor_state_name(g_contact.state), (unsigned)g_bus_mv);
        fflush(stdout);
        g_last_ctl = (int)g_contact.state;
    }

    g_last_sample = now;
}

/*
 * 通信：CAN 上报 100 ms，UDS 每次调用都轮询。
 *
 * 多帧响应这里会阻塞几十毫秒（等 FC、按 STmin 发帧）。这正是它必须
 * 独立成一个任务的原因 —— 塞进采样任务会让保护判断漏拍。
 */
void bms_app_comm(void)
{
    uint64_t now = now_ms();

    bms_watchdog_beat(&g_wd, BMS_WD_TASK_COMM, (uint32_t)now);

    if (now - g_last_tx >= TX_PERIOD_MS)
    {
        struct can_matrix_pack_data_t msg;
        uint8_t buf[8];
        app_state_t st;

        snap_get(&st);

        memset(&msg, 0, sizeof(msg));
        msg.pack_voltage = (uint16_t)(st.pack_mv / 10);
        msg.pack_current = (int16_t)(st.current_ma / 10);
        msg.soc = (uint8_t)(st.soc / 10);
        msg.temp_max = (int8_t)((st.temp_dc / 10) + 40);
        msg.prot_state = (uint8_t)st.prot_state;
        msg.fault_code = (uint8_t)(st.prot_faults & 0xFF);

        if (can_matrix_pack_data_pack(buf, &msg, sizeof(buf)) > 0)
            send_frame(g_io.can, buf, 8);

        g_last_tx = now;
    }

    isotp_poll(g_io.tp, g_io.can);

    {
        uint16_t len = 0;

        if (isotp_recv(g_io.tp, g_io.req, 64, &len) == ISOTP_OK)
        {
            int rlen = uds_handle_request(g_io.srv, g_io.req, len, g_io.resp, 64);

            if (rlen > 0)
            {
                isotp_send(g_io.tp, g_io.can, g_io.resp, (uint16_t)rlen);

                /* 把响应推完再继续，否则下一次请求可能打断传输 */
                for (int i = 0; i < 50 && isotp_tx_busy(g_io.tp); i++)
                {
                    isotp_poll(g_io.tp, g_io.can);
                    usleep(500);
                }
            }
        }
    }

    /* S3 会话计时需要推进 */
    {
        static uint64_t last_tick = 0;
        uint64_t t = now_ms();

        if (last_tick == 0)
            last_tick = t;

        uds_tick(g_io.srv, (uint32_t)(t - last_tick));
        last_tick = t;
    }
}

/* 维护：均衡、落盘、概要日志。都不着急，但一件也不能漏 */
void bms_app_maint(void)
{
    uint64_t now = now_ms();
    app_state_t st;

    bms_watchdog_beat(&g_wd, BMS_WD_TASK_MAINT, (uint32_t)now);

    snap_get(&st);

    if (now - g_last_log >= 1000)
    {
        printf("[bms] t=%5llums  %5umV %6dmA %3d.%dC  tmin=%3d.%dC dt=%d.%dC  soc=%3d  prot=%d faults=0x%04X corr=%u bal=0x%04X chg=%u lim=%d/%dA ctl=%s\n",
               (unsigned long long)(now - g_t0),
               st.pack_mv, st.current_ma,
               st.temp_dc / 10, (st.temp_dc < 0 ? -st.temp_dc : st.temp_dc) % 10,
               st.temp_min_dc / 10, (st.temp_min_dc < 0 ? -st.temp_min_dc : st.temp_min_dc) % 10,
               st.dt_dc / 10, (st.dt_dc < 0 ? -st.dt_dc : st.dt_dc) % 10,
               st.soc, st.prot_state, st.prot_faults,
               (unsigned)st.corrections, (unsigned)st.bal_mask, st.chg_allowed,
               (int)(st.chg_limit_ma / 1000), (int)(st.dsg_limit_ma / 1000),
               bms_contactor_state_name((bms_contactor_state_t)st.ctl_state));
        fflush(stdout);
        g_last_log = now;
    }

    if (now - g_last_balance >= 1000)
    {
        uint32_t dtb = (uint32_t)(now - g_last_balance);
        uint16_t m = 0;

        if (bms_prot_state(&g_prot) == 0 && st.n_cells > 0)
        {
            m = bms_balance_step(&g_bal, st.cells, st.n_cells,
                                 st.current_ma, st.temp_dc, dtb);
        }
        else
        {
            bms_balance_off(&g_bal);
        }

        if (g_src.afe_mode)
            (void)bms_afe_set_balance(&g_src.afe, m);

        g_last_balance = now;
    }

    if (g_persist_ok && now - g_last_flush >= 1000)
    {
        bms_persist_flush(&g_persist, (uint32_t)now);
        g_last_flush = now;
    }
}

/*
 * 单循环调度。保留它不是兼容旧代码，而是给 RTOS 版当对照：
 * 同一套业务，两种调度，输出应当一致。
 */
/*
 * 看门狗喂狗判定，两种调度共用。
 *
 * 主循环 / 监控任务在这里打卡，代表「调度器还在转」；其余三个任务
 * 各自在自己的入口打卡。只有四个心跳都新鲜才允许喂狗。
 */
int bms_app_watchdog_feed(void)
{
    uint32_t now = (uint32_t)now_ms();
    uint32_t mask;

    bms_watchdog_beat(&g_wd, BMS_WD_TASK_LOOP, now);

    if (bms_watchdog_check(&g_wd, now))
        return 1;

    /*
     * 有任务超时。真实硬件上这里停止喂狗、等看门狗复位；
     * PC 上没有 IWDG，记一条事件并打印，供测试与联调断言。
     * 只在超时任务集合变化时记一次，否则每轮都记会把日志冲掉。
     */
    mask = bms_watchdog_trip_mask(&g_wd);
    if (mask != g_wd_reported)
    {
        g_wd_reported = mask;
        bms_event_push(&g_events, BMS_EVT_WDT_TRIP, (uint8_t)(mask & 0xFF),
                       (uint32_t)(now_ms() - g_t0));
        fprintf(stderr, "[bms] watchdog trip: mask=0x%02X, feeding stopped\n",
                (unsigned)mask);
        fflush(stderr);
    }

    return 0;
}

static void app_run_loop(void)
{
    while (!g_stop)
    {
        if (bms_app_time_up())
        {
            g_stop = 1;
            break;
        }

        bms_app_sample();
        bms_app_comm();
        bms_app_maint();

        /*
         * 主循环这一圈的收尾：打卡并判定能不能喂狗。
         * 真实硬件上返回值决定是否写 IWDG->KR，PC 上只记录。
         */
        (void)bms_app_watchdog_feed();

        /*
         * 2 ms 节拍：有帧时立即醒，没帧时让出 CPU。
         *
         * 固定睡眠会把诊断响应压到轮询周期上——请求落在睡眠窗口内，
         * 必须等满整轮才被处理。改等待可读后，唤醒由内核在帧到达时触发，
         * 代价只是驱动层多一个 poll 调用。
         */
        if (g_io.can != 0)
            (void)can_driver_wait(g_io.can, 2);
        else
            usleep(2000);
    }
}

int main(int argc, char **argv)
{
    can_socketcan_t sk;
    can_driver_t can;
    isotp_t tp;
    /* 前三项必须显式写死：块大小 0（不分块）、STmin 0、不填充。
       后两个超时用 0 表示默认值（N_Bs = 1000ms / N_Cr = 1000ms） */
    isotp_config_t icfg = {ID_RESPONSE, ID_REQUEST, 8, 10, 0, 0, 0};
    uds_server_t srv;
    uds_config_t ucfg;
    bms_soc_cfg_t scfg;
    uint8_t req[64], resp[64];
    const char *ifname = "vcan0";
    const char *nvm_path = "bms_params.bin";
    int seconds = 30;
    int reset_nvm = 0;
    int afe_mode = SRC_SCENE;
    const char *i2c_path = "/dev/i2c-1";
    uint8_t i2c_addr = 0x08;
    int ship_on_exit = 0;
    const char *contactor_fault = 0;
    int use_rtos = 1;

    for (int i = 1; i < argc; i++)
    {
        if (strcmp(argv[i], "--seconds") == 0 && i + 1 < argc)
            seconds = atoi(argv[++i]);
        else if (strcmp(argv[i], "--if") == 0 && i + 1 < argc)
            ifname = argv[++i];
        else if (strcmp(argv[i], "--nvm") == 0 && i + 1 < argc)
            nvm_path = argv[++i];
        else if (strcmp(argv[i], "--reset-nvm") == 0)
            reset_nvm = 1;
        else if (strcmp(argv[i], "--source") == 0 && i + 1 < argc)
        {
            const char *mode = argv[++i];

            if (strcmp(mode, "i2cdev") == 0)
                afe_mode = SRC_I2CDEV;
            else if (strcmp(mode, "afe") == 0)
                afe_mode = SRC_SIM;
            else
                afe_mode = SRC_SCENE;
        }
        else if (strcmp(argv[i], "--i2c") == 0 && i + 1 < argc)
            i2c_path = argv[++i];
        else if (strcmp(argv[i], "--addr") == 0 && i + 1 < argc)
            i2c_addr = (uint8_t)strtoul(argv[++i], 0, 0);
        else if (strcmp(argv[i], "--ship-on-exit") == 0)
            ship_on_exit = 1;
        else if (strcmp(argv[i], "--contactor-fault") == 0 && i + 1 < argc)
            contactor_fault = argv[++i];
        else if (strcmp(argv[i], "--sched") == 0 && i + 1 < argc)
            use_rtos = (strcmp(argv[++i], "loop") != 0);
    }

    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);

    /* ---- 通道与协议栈 ---- */
    memset(&sk, 0, sizeof(sk));
    snprintf(sk.ifname, sizeof(sk.ifname), "%s", ifname);
    sk.rx_filter_id = ID_REQUEST;
    /*
     * ---- 可靠性初始化 ----
     *
     * 复位原因必须最早读：越晚越容易漏掉「上电到读之间又复位一次」的情况。
     * 事件日志也要早于第一次可能失败的操作，否则那次失败本身记不下来。
     */
    bms_event_init(&g_events);
    g_reset_cause = bms_reset_cause_read();
    bms_watchdog_init(&g_wd, 0, (uint32_t)now_ms());

    /* 本次复位作为第一条事件，时间戳记 0：它发生在本进程启动之前 */
    bms_event_push(&g_events, BMS_EVT_RESET, (uint8_t)g_reset_cause, 0);

    printf("[bms] reset cause: %s (%d)\n", bms_reset_cause_name(g_reset_cause),
           (int)g_reset_cause);
    fflush(stdout);

    sk.fd = -1;

    if (can_driver_init(&can, can_socketcan_ops(), &sk, 500000) != CAN_OK)
    {
        printf("cannot open %s (need: ip link set up %s)\n", ifname, ifname);
        return 1;
    }

    isotp_init(&tp, &icfg);

    /* ---- 故障存储器（必须在 uds_init 之前建好，uds 只拿指针） ---- */
    {
        dtc_config_t dcfg;

        bms_dtc_default_config(&dcfg);

        if (dtc_init(&g_dtcs, &dcfg) != 0)
        {
            printf("dtc_init failed\n");
            return 1;
        }

        dtc_set_snapshot_provider(&g_dtcs, snapshot_provider);

        /*
         * 这里不推进操作循环。推进必须发生在「从参数区恢复之后」——
         * 恢复会把 cycle 覆盖成存储里的值，先推进再恢复等于把刚加的一次抹掉。
         * 顺序收在 bms_persist_boot 里，没有参数区时由下面那条分支补上。
         */
    }

    memset(&ucfg, 0, sizeof(ucfg));
    ucfg.dids = g_dids;
    ucfg.did_count = (uint16_t)(sizeof(g_dids) / sizeof(g_dids[0]));
    ucfg.dtcs = &g_dtcs;
    uds_init(&srv, &ucfg);

    /* ---- BMS 模块 ---- */
    bms_chan_init(&g_ch_mv);
    bms_chan_init(&g_ch_ma);
    bms_chan_init(&g_ch_tc);

    bms_prot_init(&g_prot, 0);
    g_ov_prot_mv = g_prot.cfg.ov_prot_mv;

    bms_soc_default_cfg(&scfg);
    /*
     * 演示用缩短了静置判定：真实 5 分钟在 30 秒的演示里等不到。
     * 这三个值是**演示参数**，不是工程参数，真实配置见 bms_soc_default_cfg。
     */
    scfg.rest_time_ms = 2000;
    scfg.min_interval_ms = 8000;

    /*
     * 默认从 80% 起算。有参数区时下面的 bms_persist_boot 会用上次的锚点覆盖它，
     * 所以这个值只在首次上电（或参数区损坏）时生效。
     */
    bms_soc_init(&g_soc, &scfg, BMS_DEFAULT_Q_MAH, BMS_DEFAULT_CELLS, 800);
    bms_soh_init(&g_soh, BMS_DEFAULT_Q_MAH);
    bms_balance_init(&g_bal, 0);
    bms_contactor_init(&g_contact, 0);

    /* 先把「初始状态」记下来，否则第一条变化日志会打成「? -> OPEN」 */
    g_last_ctl = (int)g_contact.state;

    /*
     * 故障注入。weld 让母线恒等于包压、辅助触点恒闭合；
     * noclose 让预充抬不起母线、辅助触点始终断开。两者都用于验证检测路径，
     * 正常运行时不要带这个参数。
     */
    if (contactor_fault != 0 && strcmp(contactor_fault, "weld") == 0)
    {
        g_bus_fault = BUS_FAULT_WELD;
        printf("[bms] contactor fault injected: weld\n");
    }
    else if (contactor_fault != 0 && strcmp(contactor_fault, "noclose") == 0)
    {
        g_bus_fault = BUS_FAULT_NOCLOSE;
        printf("[bms] contactor fault injected: noclose\n");
    }

    /* ---- 采样源 ---- */
    if (source_init(&g_src, afe_mode, i2c_path, i2c_addr) != 0)
    {
        if (afe_mode == SRC_I2CDEV)
        {
            printf("[bms] i2c open/init failed on %s addr 0x%02X, "
                   "falling back to scene\n", i2c_path, (unsigned)i2c_addr);
        }
        else
        {
            printf("[bms] afe init failed, falling back to scene\n");
        }

        g_src.afe_mode = 0;
        afe_mode = 0;
    }
    else if (afe_mode == SRC_I2CDEV)
    {
        printf("[bms] source: %s addr 0x%02X, %u cells\n",
               i2c_path, (unsigned)i2c_addr, (unsigned)g_src.drv.cells);
    }
    else if (afe_mode)
    {
        printf("[bms] source: BQ769x0 register model, %u cells\n",
               (unsigned)g_src.drv.cells);
    }

    /* ---- 参数区：恢复 SOC 锚点、标定参数与故障历史 ---- */
    {
        bms_persist_params_t pdef;
        int restored = 0;

        pdef.ov_mv = g_ov_prot_mv;

        if (nvm_file_open(&g_nvm_file, nvm_path, NVM_SIZE) != 0)
        {
            printf("[bms] nvm: cannot open %s, state will not persist\n", nvm_path);
        }
        else if (bms_persist_boot(&g_persist, &g_nvm, nvm_file_dev(&g_nvm_file),
                                  reset_nvm, &g_dtcs, &g_soc, &g_soh, &pdef,
                                  (uint32_t)now_ms()) == 0)
        {
            restored = 1;
        }
        else
        {
            printf("[bms] nvm: boot failed, running with defaults\n");
            nvm_file_close(&g_nvm_file);
        }

        if (restored)
        {
            g_persist_ok = 1;

            /*
             * 恢复出来的阈值必须真正作用到保护状态机。
             * 只把它存在结构体里等于没恢复 —— 表现为「写进去、重启后读得对，
             * 但保护还在用旧的默认值」。
             */
            if (g_persist.params.ov_mv >= 40000u && g_persist.params.ov_mv <= 50000u)
            {
                g_ov_prot_mv = g_persist.params.ov_mv;
                g_prot.cfg.ov_prot_mv = g_ov_prot_mv;
            }

            printf("[bms] nvm: %s, soc0=%d permille, cycle=%u, ov=%u mV\n",
                   g_persist.loaded ? "restored" : "fresh area",
                   (int)g_soc.soc0_permille, (unsigned)g_dtcs.cycle,
                   (unsigned)g_ov_prot_mv);
        }
        else
        {
            /*
             * 没有参数区也要推进操作循环：老化按循环计，
             * 不推进的话 confirmed 故障永远清不掉。
             */
            dtc_operation_cycle(&g_dtcs);
        }
    }

    /* 调度器通过 g_io 访问总线与协议栈；这些对象活在 main 的栈上，生命周期覆盖全程 */
    g_io.can = &can;
    g_io.tp = &tp;
    g_io.srv = &srv;
    g_io.req = req;
    g_io.resp = resp;

    g_t0 = now_ms();
    g_seconds = seconds;

    g_last_sample = g_t0;
    g_last_tx = g_t0;
    g_last_log = g_t0;
    g_last_flush = g_t0;
    g_last_balance = g_t0;
    g_last_state = -1;

    /* 快照锁。单循环下没有并发，不建也行；RTOS 下必须有 */
    if (use_rtos)
    {
        g_snap_lock = xSemaphoreCreateMutex();

        if (g_snap_lock == 0)
        {
            printf("[bms] cannot create state mutex\n");
            return 1;
        }

        snap_publish();
    }

    printf("[bms] listening on %s, req=0x%03X rsp=0x%03X, %d s\n",
           ifname, ID_REQUEST, ID_RESPONSE, seconds);
    printf("[bms] initial soc=%d permille (will be corrected by OCV)\n",
           bms_soc_get(&g_soc));
    fflush(stdout);

    /*
     * 两种调度跑同一套业务：
     *   rtos —— 三个周期任务，采样优先于通信，通信优先于维护
     *   loop —— 单循环轮流调用，用来对照与定位
     * 输出应当一致，CI 会逐条比对状态迁移。
     */
    if (use_rtos)
    {
        if (bms_sched_run() != 0)
            printf("[bms] scheduler failed to start, nothing was run\n");
    }
    else
    {
        app_run_loop();
    }

    if (g_persist_ok)
    {
        int n = bms_persist_save_now(&g_persist, (uint32_t)now_ms());

        printf("[bms] nvm: %s, %u writes total\n",
               (n > 0) ? "state saved" : "save failed",
               (unsigned)g_persist.writes);
    }

    /*
     * 关机前进船模式：主回路断电，芯片进入关断，直到 WKUP 被拉高。
     * 必须在落盘之后 —— 这一步做完就再也存不进东西了。
     */
    if (ship_on_exit && g_src.afe_mode)
    {
        int rc = bms_afe_ship(&g_src.afe);

        printf("[bms] ship mode on exit: %s\n",
               (rc == BMS_AFE_OK) ? "entered" : "failed");
    }

    if (g_persist_ok)
        nvm_file_close(&g_nvm_file);

    printf("\n[bms] stopping\n");
    printf("[bms] final: soc=%d permille, state=%d, faults=0x%04X, trips=%u, corrections=%u\n",
           bms_soc_get(&g_soc), g_prot.state, g_prot.faults,
           (unsigned)g_prot.trips, (unsigned)g_soc.corrections);

    /* 上电这几十秒里确认下来的故障，用 0x19 能读到的就是这些 */
    {
        uint16_t n = dtc_count_by_mask(&g_dtcs, DTC_STATUS_CONFIRMED);

        printf("[bms] dtc stored: %u confirmed, %u total entries\n",
               (unsigned)n, (unsigned)g_dtcs.count);

        for (uint16_t i = 0; i < g_dtcs.count; i++)
        {
            const dtc_entry_t *e = dtc_get(&g_dtcs, i);

            if (e == 0)
                continue;

            printf("[bms]   0x%06X %-28s status=0x%02X count=%u\n",
                   (unsigned)e->code, dtc_name(&g_dtcs, e->code),
                   e->status, e->occurrence);
        }
    }
    fflush(stdout);

    can_driver_deinit(&can);
    return 0;
}
