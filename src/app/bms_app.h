/*
 * bms_app.h —— 调度器与业务之间的接口
 *
 * 业务被拆成三个自包含的步骤，每个都有自己的周期与门控：
 *
 *   bms_app_sample()  10 ms   采样 → 滤波 → SOC → SOH → 保护
 *   bms_app_comm()     2 ms   CAN 上报 + ISO-TP/UDS + 会话计时
 *   bms_app_maint()  200 ms   均衡 / 落盘 / 概要日志（内部再按 1 s 节流）
 *
 * 三个函数各自判断「这一轮该不该干活」，所以单循环和 RTOS 两种调度
 * 可以直接复用同一份实现 —— 调度方式变了，业务逻辑一行不用改。
 *
 * 这一步是把「调度」和「业务」解耦：谁什么时候跑，归 bms_sched.c；
 * 跑的时候做什么，归 bms_node.c。
 */
#ifndef BMS_APP_H
#define BMS_APP_H

/* 三步业务。内部自带周期门控，调用频率高于周期即可 */
void bms_app_sample(void);
void bms_app_comm(void);
void bms_app_maint(void);

/* 到达 --seconds 指定的运行时长。两种调度都用它判断收尾 */
int bms_app_time_up(void);

/* 请求停止：采样任务发现超时后置位，维护任务据此结束调度 */
void bms_app_request_stop(void);
int  bms_app_stopping(void);

/*
 * 看门狗喂狗判定。返回 1 表示三个任务都按时报到，可以喂硬件看门狗；
 * 返回 0 表示有任务超时，调用方应停止喂狗、等硬件复位。
 *
 * 单独抽出来是因为两种调度的检查点位置不同：单循环放在主循环末尾，
 * RTOS 放在一个独立的 5 ms 任务里 —— 不能放进通信任务，
 * 通信任务自己卡住时检查也跟着停，等于没查。
 *
 * 硬件喂狗动作不在这里：PC 上没有 IWDG，真实的 KR 写入属于平台层。
 */
int bms_app_watchdog_feed(void);

#endif /* BMS_APP_H */
