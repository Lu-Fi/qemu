/*
 * QTest testcase for the VIC's stop command
 *
 * The T23's and T31's tx-isp drivers stop the VIC in their error handlers
 * by writing 4 to its control word, wait for the word to read 0 and start
 * it again with 1. Their Zeratul firmware hands the VIC over to Linux
 * stopped: 0, 4, and all ones to the interrupt clear. Linux then requests
 * the VIC's interrupt (INTC source 30) before its handler can serve one:
 * a VIC that ran on would raise it for good.
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "libqtest.h"

#define CPM_CLKGR0      0x10000020
#define INTC_ICSR0      0x10001000
#define VIC             0x133e0000
#define VIC_STA         0x1e0
#define VIC_CLR         0x1f0
#define VIC_IRQ         BIT(30)
#define FRAME_NS        40000000        /* fps=25 */

static bool frame_came(QTestState *qts)
{
    bool came;

    qtest_clock_step(qts, 2 * FRAME_NS);
    came = qtest_readl(qts, VIC + VIC_STA) & 1;
    g_assert_cmphex(qtest_readl(qts, INTC_ICSR0) & VIC_IRQ, ==,
                    came ? VIC_IRQ : 0);
    qtest_writel(qts, VIC + VIC_CLR, 0xffffffff);
    g_assert_cmphex(qtest_readl(qts, VIC + VIC_STA) & 1, ==, 0);
    g_assert_cmphex(qtest_readl(qts, INTC_ICSR0) & VIC_IRQ, ==, 0);
    return came;
}

static void test_stop(const void *data)
{
    QTestState *qts = qtest_initf("-machine %s -device image-sensor,"
                                  "model=jxq03,bus=i2c0,fps=25",
                                  (const char *)data);

    qtest_writel(qts, CPM_CLKGR0, 0);
    g_assert_false(frame_came(qts));

    /* as the drivers and the firmware start it */
    qtest_writel(qts, VIC, 2);
    qtest_writel(qts, VIC, 4);
    g_assert_cmphex(qtest_readl(qts, VIC), ==, 0);
    qtest_writel(qts, VIC, 1);
    g_assert_true(frame_came(qts));
    g_assert_true(frame_came(qts));

    /* a write of 0 is no command */
    qtest_writel(qts, VIC, 0);
    g_assert_true(frame_came(qts));

    /* the firmware's hand-over */
    qtest_writel(qts, VIC, 0);
    qtest_writel(qts, VIC, 4);
    g_assert_cmphex(qtest_readl(qts, VIC), ==, 0);
    qtest_writel(qts, VIC + VIC_CLR, 0xffffffff);
    g_assert_false(frame_came(qts));
    g_assert_false(frame_came(qts));

    /* the drivers' restart */
    qtest_writel(qts, VIC, 1);
    g_assert_true(frame_came(qts));
    qtest_quit(qts);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    qtest_add_data_func("ingenic-vic-stop/t23", "ingenic-t23", test_stop);
    qtest_add_data_func("ingenic-vic-stop/t31", "ingenic-t31", test_stop);
    return g_test_run();
}
