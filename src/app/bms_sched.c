/*
 * bms_sched.c —— FreeRTOS 任务划分
 *
 * 三个周期任务，优先级按「越靠近保护越优先」排：
 *
 *   采样  4  10 ms   唯一的时基。保护判断、SOC 积分都挂在它上面，
 *                    晚一拍就意味着保护晚一拍
 *   通信  3   2 ms   ISO-TP 的 N_Cr 超时是 1 s，但分块传输要按 STmin 发帧，
 *                    2 ms 轮询足够；CAN 上报每 100 ms 一次
 *   维护  2  200 ms  均衡、落盘、日志。哪个都不着急，但不能饿死
 *
 * 为什么不做成「采样任务里顺手把 UDS 也处理了」：
 * UDS 的一次多帧响应要阻塞几百毫秒（等 FC、按 STmin 发帧），
 * 塞进采样任务会让保护判断漏拍。这是拆任务最实际的理由，
 * 不是为了「看起来像用了 RTOS」。
 *
 * 退出：采样任务到时间就置停止标志；维护任务看到后等一个通信周期
 * 让最后一批报文发完，再 vTaskEndScheduler()，控制权回到 main —— 
 * 落盘与进船模式都在那里做，两种调度共用同一段收尾代码。
 */
#include "bms_app.h"

#include "FreeRTOS.h"
#include "task.h"

static void task_sample(void *arg)
{
    TickType_t last = xTaskGetTickCount();

    (void)arg;

    for (;;)
    {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(10));

        bms_app_sample();

        if (bms_app_time_up())
            bms_app_request_stop();
    }
}

static void task_comm(void *arg)
{
    TickType_t last = xTaskGetTickCount();

    (void)arg;

    for (;;)
    {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(2));
        bms_app_comm();
    }
}

static void task_maint(void *arg)
{
    TickType_t last = xTaskGetTickCount();

    (void)arg;

    for (;;)
    {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(200));
        bms_app_maint();

        if (bms_app_stopping())
        {
            /*
             * 给通信任务一个完整周期，把已排队的响应发完再关调度。
             * 直接结束会让最后一条 UDS 响应烂在 ISO-TP 的发送缓冲里。
             */
            vTaskDelay(pdMS_TO_TICKS(100));
            vTaskEndScheduler();
        }
    }
}

/*
 * 看门狗判定任务。
 *
 * 周期 5 ms 必须小于最小的任务超时（通信 6 ms），否则任务真的超时了也发现不了。
 * 独立成任务，不塞进通信任务：通信任务自己卡住时，检查点跟着停，
 * 这个循环依赖会让看门狗永远不响。
 *
 * 优先级取 4，与采样任务相同：喂狗不能被饿死，否则会把「饿死」误判成「卡死」。
 * 它只做几次整数比较，几十微秒就让出，与采样轮转不会影响 10 ms 节拍。
 *
 * 上限是 configMAX_PRIORITIES - 1 = 4。给 5 会在 xTaskCreate 里触发
 * configASSERT(uxPriority < configMAX_PRIORITIES) —— 本地没有 vcan 时
 * 节点在打开接口那一步就退出，根本走不到建任务，只有 CI 能发现。
 */
static void task_watchdog(void *arg)
{
    TickType_t last = xTaskGetTickCount();

    (void)arg;

    for (;;)
    {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(5));

        (void)bms_app_watchdog_feed();
    }
}

int bms_sched_run(void)
{
    if (xTaskCreate(task_sample, "sample", 1024, 0, 4, 0) != pdPASS)
        return -1;

    if (xTaskCreate(task_comm, "comm", 2048, 0, 3, 0) != pdPASS)
        return -1;

    if (xTaskCreate(task_maint, "maint", 1024, 0, 2, 0) != pdPASS)
        return -1;

    if (xTaskCreate(task_watchdog, "wdog", 512, 0, 4, 0) != pdPASS)
        return -1;

    /* 正常情况不会返回：任务里调 vTaskEndScheduler 之后才回到这里 */
    vTaskStartScheduler();

    return 0;
}
