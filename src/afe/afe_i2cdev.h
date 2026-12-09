/*
 * afe_i2cdev.h —— 真实 I2C 传输层（Linux 用户态 i2c-dev）
 *
 * bms_i2c_t 只要求「一次事务 = 先写后读，重复起始位」。在 Linux 用户态
 * 这件事就是一次 I2C_RDWR ioctl：内核把两个 i2c_msg 拼成一个复合事务，
 * 中间不发停止位。所以整层只需要十几行，不需要自己拼时序。
 *
 * ioctl 做成函数指针：测试与桌面验证用假的 ioctl 注入应答，
 * 板子上用系统 ioctl。两者走的是同一份字节构造代码 —— 这才叫
 * 「换了设备节点就能跑」，而不是「上板时重写一遍」。
 */
#ifndef AFE_I2CDEV_H
#define AFE_I2CDEV_H

#include <stdint.h>

#include "afe_bq769.h"

/* 与系统 ioctl 同签名。测试注入的函数也按这个签名实现。 */
typedef int (*afe_ioctl_fn)(int fd, unsigned long request, void *arg);

typedef struct
{
    int          fd;          /* i2c-dev 打开的 fd，未打开为 -1 */
    uint8_t      addr7;       /* 7 位从机地址 */
    afe_ioctl_fn ioctl_fn;    /* 默认是系统 ioctl，测试可替换 */

    uint32_t     xfers;       /* 事务计数，与 afe_sim 同口径，便于对照 */
    uint32_t     failures;    /* ioctl 返回失败的次数 */
} afe_i2cdev_t;

/* 绑定一个已打开的 fd。不会调用 ioctl。 */
void afe_i2cdev_init(afe_i2cdev_t *dev, int fd, uint8_t addr7);

/* 替换 ioctl 实现。传 0 恢复系统 ioctl。 */
void afe_i2cdev_set_ioctl(afe_i2cdev_t *dev, afe_ioctl_fn fn);

/* 打开 /dev/i2c-N。成功返回 0，失败返回 -1（errno 保留）。 */
int afe_i2cdev_open(afe_i2cdev_t *dev, const char *path, uint8_t addr7);

void afe_i2cdev_close(afe_i2cdev_t *dev);

/* 取一份 bms_i2c_t，交给 afe_bq769_bind 的第二个参数 */
const bms_i2c_t *afe_i2cdev_i2c(void);

#endif
