/*
 * bms_sched.h —— 调度入口
 */
#ifndef BMS_SCHED_H
#define BMS_SCHED_H

/*
 * 创建三个周期任务并启动调度器。
 *
 * 正常情况下**返回时调度已经结束**（维护任务调了 vTaskEndScheduler），
 * 控制权回到调用方，落盘与进船模式在那里做 —— 两种调度共用同一段收尾。
 *
 * 返回 -1 表示任务创建失败，调度器根本没起来。
 */
int bms_sched_run(void);

#endif /* BMS_SCHED_H */
