/*
 * afe_i2cdev_test.c —— i2c-dev 传输层
 *
 * 两层验证：
 *
 *   1. 字节构造。假 ioctl 只记录请求，不产生数据 —— 验的是
 *      「读事务是不是两个 msg、写事务是不是一个 msg、长度与地址对不对」。
 *      这一层不需要任何器件模型。
 *
 *   2. 全栈。假 ioctl 把请求转给 afe_sim 的寄存器模型，于是
 *      驱动 → i2cdev 字节构造 → 假 ioctl → 模型 这条完整路径被走一遍。
 *      它证明「换设备节点就能跑」不是一句口号：换掉 ioctl 实现，
 *      驱动的 CRC、14/16 位换算、寄存器读写全部照常工作。
 */
#include <stdio.h>
#include <string.h>

#include "afe_bq769.h"
#include "afe_i2cdev.h"
#include "afe_sim.h"

#if defined(__linux__)
#include <linux/i2c-dev.h>
#include <linux/i2c.h>
#endif

static int g_fail;
static int g_total;

static void check(int cond, const char *what, long got, long want)
{
    g_total++;
    if (!cond)
    {
        g_fail++;
        printf("  [FAIL] %s (got %ld, want %ld)\n", what, got, want);
    }
}

static long diff(long a, long b)
{
    long d = a - b;

    return (d < 0) ? -d : d;
}

/* ---------------- 假 ioctl ----------------
 *
 * 两种模式：
 *   RECORD 只记录请求形状，按 rx 长度填 0xFF（内容不参与断言）
 *   SIM    把请求转给 afe_sim 的传输层，让它产生真实应答
 */
static int   g_calls;
static int   g_nmsgs;
static int   g_tx_len;
static int   g_rx_len;
static int   g_addr;
static int   g_fail_next;
static int   g_mode_sim;
static afe_sim_t *g_sim;

static int fake_ioctl(int fd, unsigned long request, void *arg)
{
    (void)fd;

    if (request != I2C_RDWR || arg == 0)
        return -1;

    {
        struct i2c_rdwr_ioctl_data *data = (struct i2c_rdwr_ioctl_data *)arg;

        g_calls++;
        g_nmsgs = (int)data->nmsgs;
        g_tx_len = (int)data->msgs[0].len;
        g_addr = (int)data->msgs[0].addr;
        g_rx_len = (data->nmsgs > 1) ? (int)data->msgs[1].len : 0;

        if (data->nmsgs > 1 && (data->msgs[1].flags & I2C_M_RD) == 0)
            return -1;

        if (g_fail_next)
        {
            g_fail_next = 0;
            return -1;
        }

        if (g_mode_sim)
        {
            const bms_i2c_t *sim = afe_sim_i2c();

            return sim->xfer(g_sim, data->msgs[0].addr,
                             data->msgs[0].buf, data->msgs[0].len,
                             (data->nmsgs > 1) ? data->msgs[1].buf : 0,
                             (data->nmsgs > 1) ? data->msgs[1].len : 0);
        }

        if (data->nmsgs > 1)
            memset(data->msgs[1].buf, 0xFF, data->msgs[1].len);

        return 0;
    }
}

static void reset_probe(void)
{
    g_calls = 0;
    g_nmsgs = 0;
    g_tx_len = 0;
    g_rx_len = 0;
    g_addr = 0;
}

/* ---------------- 1. 字节构造 ---------------- */

static void test_transaction_shape(void)
{
    afe_i2cdev_t dev;
    afe_bq769_t drv;
    uint8_t val = 0;

    printf("\nTransaction shape\n");

    reset_probe();
    afe_i2cdev_init(&dev, 7, 0x08);
    afe_i2cdev_set_ioctl(&dev, fake_ioctl);
    g_mode_sim = 0;

    if (afe_bq769_bind(&drv, afe_i2cdev_i2c(), &dev, 5) != BMS_AFE_OK)
    {
        check(0, "bind accepted", 0, 0);
        return;
    }

    /*
     * 读：必须先写寄存器地址，再一次读，两个 msg。
     * 这里不要求读成功 —— RECORD 模式回的是 0xFF，CRC 必然不过，
     * 驱动拒收才是对的。读成功由全栈段验。
     */
    check(afe_bq769_read_reg(&drv, 0x09, &val) < 0, "bogus crc is rejected", 0, 0);
    check(g_nmsgs == 2, "read uses two messages", g_nmsgs, 2);
    check(g_tx_len == 1, "read writes one byte (register)", g_tx_len, 1);
    check(g_rx_len == 2, "read expects data + crc", g_rx_len, 2);
    check(g_addr == 0x08, "7-bit address reaches ioctl", g_addr, 0x08);

    /* 写：寄存器 + 数据 + CRC 一个 msg 走完，没有读阶段 */
    reset_probe();
    check(afe_bq769_write_reg(&drv, 0x05, 0x12) == 0, "write reg ok", 0, 0);
    check(g_nmsgs == 1, "write uses one message", g_nmsgs, 1);
    check(g_tx_len == 3, "write sends reg + data + crc", g_tx_len, 3);
    check(g_rx_len == 0, "write has no read phase", g_rx_len, 0);

    check(dev.xfers == 2, "transfer counter tracks both", dev.xfers, 2);
}

static void test_error_paths(void)
{
    afe_i2cdev_t dev;
    afe_bq769_t drv;
    uint8_t tx = 0x09;
    uint8_t rx[2];
    uint8_t val = 0;

    printf("\nError paths\n");

    /* fd 无效：不碰 ioctl */
    reset_probe();
    afe_i2cdev_init(&dev, -1, 0x10);
    afe_i2cdev_set_ioctl(&dev, fake_ioctl);
    check(afe_i2cdev_i2c()->xfer(&dev, 0x10, &tx, 1, rx, 2) < 0,
          "closed device rejected", 0, 0);
    check(g_calls == 0, "no ioctl attempted without fd", g_calls, 0);

    /* tx 为空：裸读不是合法事务 */
    reset_probe();
    afe_i2cdev_init(&dev, 7, 0x08);
    afe_i2cdev_set_ioctl(&dev, fake_ioctl);
    check(afe_i2cdev_i2c()->xfer(&dev, 0x10, 0, 0, rx, 2) < 0,
          "read without register rejected", 0, 0);
    check(g_calls == 0, "no ioctl for rejected transaction", g_calls, 0);

    /* ioctl 失败：向上返回错误，计数加一 */
    afe_bq769_bind(&drv, afe_i2cdev_i2c(), &dev, 5);
    g_mode_sim = 0;
    g_fail_next = 1;
    check(afe_bq769_read_reg(&drv, 0x09, &val) < 0, "ioctl failure propagates", 0, 0);
    check(dev.failures == 1, "failure counter increments", dev.failures, 1);

    /* 空指针 */
    check(afe_i2cdev_i2c()->xfer(0, 0x10, &tx, 1, rx, 2) < 0,
          "null context rejected", 0, 0);
}

/* ---------------- 2. 全栈：驱动 + i2cdev + 模型 ---------------- */

static void test_full_stack(void)
{
    static afe_sim_t sim;
    static afe_i2cdev_t dev;
    static afe_bq769_t drv;
    static bms_afe_t afe;
    bms_afe_sample_t sample;
    uint8_t back = 0;

    printf("\nFull stack through the model\n");

    afe_sim_init(&sim, 5);
    afe_sim_set_cell(&sim, 0, 3300);
    afe_sim_set_cell(&sim, 4, 3400);

    afe_i2cdev_init(&dev, 7, 0x08);
    afe_i2cdev_set_ioctl(&dev, fake_ioctl);
    g_mode_sim = 1;
    g_sim = &sim;

    if (afe_bq769_bind(&drv, afe_i2cdev_i2c(), &dev, 5) != BMS_AFE_OK)
    {
        check(0, "bind accepted", 0, 0);
        return;
    }

    check(bms_afe_init(&afe, afe_bq769_ops(), &drv) == BMS_AFE_OK,
          "init through i2c-dev path", 0, 0);
    check(bms_afe_read(&afe, &sample) == BMS_AFE_OK, "sample ok", 0, 0);
    check(diff(sample.cell_mv[0], 3300) <= 2, "cell 0 voltage",
          sample.cell_mv[0], 3300);
    check(diff(sample.cell_mv[4], 3400) <= 2, "cell 4 voltage",
          sample.cell_mv[4], 3400);

    /* 写进去再读回来：字节经 ioctl 往返，值不变 */
    check(afe_bq769_write_reg(&drv, 0x05, 0x12) == 0, "write ok", 0, 0);
    check(afe_bq769_read_reg(&drv, 0x05, &back) == 0, "read back ok", 0, 0);
    check(back == 0x12, "value survives the round trip", back, 0x12);

    check(dev.xfers > 0, "transactions went through ioctl", (long)dev.xfers, 1);
    check(dev.failures == 0, "no failures on the happy path", dev.failures, 0);

    g_mode_sim = 0;
    g_sim = 0;
}

int main(void)
{
    printf("=== afe_i2cdev_test ===\n");

    test_transaction_shape();
    test_error_paths();
    test_full_stack();

    printf("\nResult: %d checks, %d failed\n", g_total, g_fail);

    return (g_fail == 0) ? 0 : 1;
}
