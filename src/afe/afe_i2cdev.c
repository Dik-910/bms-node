/*
 * afe_i2cdev.c —— Linux i2c-dev 传输层
 *
 * 一次 bms_i2c_t.xfer 对应一次 I2C_RDWR ioctl：
 *
 *   msgs[0] = 写（寄存器地址，可能带数据与 CRC），无停止位
 *   msgs[1] = 读（数据与 CRC 交替），传输结束时才发停止位
 *
 * 只有写时只提交一个 msg；tx_len 为 0 在这里被拒绝 ——
 * BQ769x0 的读必须先写寄存器地址，没有「裸读」这种事务。
 *
 * 与 afe_sim 的分工：afe_sim 是寄存器模型，验证驱动算得对不对；
 * 这里验证字节有没有被正确地交给内核。两者互补，谁也替代不了谁。
 */
#include "afe_i2cdev.h"

#include <stddef.h>
#include <string.h>

#if defined(__linux__)
#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <linux/i2c.h>
#include <sys/ioctl.h>
#include <unistd.h>
#endif

#if defined(__linux__)

static int os_ioctl(int fd, unsigned long request, void *arg)
{
    return ioctl(fd, request, arg);
}

#endif

static int i2cdev_xfer(void *ctx, uint8_t addr7,
                       const uint8_t *tx, uint8_t tx_len,
                       uint8_t *rx, uint8_t rx_len)
{
    afe_i2cdev_t *dev = (afe_i2cdev_t *)ctx;
    uint8_t addr;

    if (dev == 0 || dev->fd < 0 || dev->ioctl_fn == 0)
        return -1;

    if (tx == 0 || tx_len == 0)
        return -1;
    if (rx_len > 0 && rx == 0)
        return -1;

    /* 用调用方传进来的地址，没传才退回初始化时的那一个 */
    addr = (addr7 != 0) ? addr7 : dev->addr7;
    if (addr == 0)
        return -1;

#if defined(__linux__)
    {
        struct i2c_msg msgs[2];
        struct i2c_rdwr_ioctl_data data;
        uint32_t n = 0;

        memset(msgs, 0, sizeof(msgs));

        msgs[n].addr = addr;
        msgs[n].flags = 0;
        msgs[n].len = tx_len;
        msgs[n].buf = (uint8_t *)(void *)tx;
        n++;

        if (rx_len > 0)
        {
            msgs[n].addr = addr;
            msgs[n].flags = I2C_M_RD;
            msgs[n].len = rx_len;
            msgs[n].buf = rx;
            n++;
        }

        data.msgs = msgs;
        data.nmsgs = n;

        dev->xfers++;

        if (dev->ioctl_fn(dev->fd, I2C_RDWR, &data) < 0)
        {
            dev->failures++;
            return -1;
        }

        return 0;
    }
#else
    /* 非 Linux 平台没有 i2c-dev；这一层只存在于 Linux 用户态 */
    (void)addr;
    (void)tx_len;
    (void)rx_len;
    dev->failures++;
    return -1;
#endif
}

static const bms_i2c_t g_i2cdev =
{
    i2cdev_xfer
};

const bms_i2c_t *afe_i2cdev_i2c(void)
{
    return &g_i2cdev;
}

void afe_i2cdev_init(afe_i2cdev_t *dev, int fd, uint8_t addr7)
{
    if (dev == 0)
        return;

    dev->fd = fd;
    dev->addr7 = addr7;
    dev->xfers = 0;
    dev->failures = 0;

#if defined(__linux__)
    dev->ioctl_fn = os_ioctl;
#else
    dev->ioctl_fn = 0;
#endif
}

void afe_i2cdev_set_ioctl(afe_i2cdev_t *dev, afe_ioctl_fn fn)
{
    if (dev == 0)
        return;

#if defined(__linux__)
    dev->ioctl_fn = (fn != 0) ? fn : os_ioctl;
#else
    dev->ioctl_fn = fn;
#endif
}

int afe_i2cdev_open(afe_i2cdev_t *dev, const char *path, uint8_t addr7)
{
    if (dev == 0 || path == 0)
        return -1;

#if defined(__linux__)
    {
        int fd = open(path, O_RDWR);

        if (fd < 0)
            return -1;

        afe_i2cdev_init(dev, fd, addr7);
        return 0;
    }
#else
    (void)path;
    (void)addr7;
    return -1;
#endif
}

void afe_i2cdev_close(afe_i2cdev_t *dev)
{
    if (dev == 0 || dev->fd < 0)
        return;

#if defined(__linux__)
    close(dev->fd);
#endif

    dev->fd = -1;
}
