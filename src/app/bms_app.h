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

#endif /* BMS_APP_H */
