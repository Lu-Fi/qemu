/*
 * QTest testcase for the T23's ISP and its VPU clock
 *
 * As a T23N does with the Zeratul firmware starting the ISP: with the VPU
 * divider (CPM 0x30) at the bare MPLL (0x60000000) the SoC stalls where
 * the first frame was due, INTC source 30 pending, whether CLKGR1's IVDC
 * gate (bit 3) and VPU gate (bit 0) are open or shut; with both open and
 * the divider at MPLL / 3 it runs. The kernels that stream on the part run
 * it at MPLL / 3 or, the vendor's Zeratul kernel, MPLL / 2 (0x40000001).
 *
 * A gate shut with the divider set runs too: measured under a 7.4 kernel
 * with MPLL / 3 and the VPU gate shut, and with both gates shut.
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qobject/qdict.h"
#include "libqtest.h"

#define CPM_CPMPCR      0x10000014
#define CPM_CLKGR0      0x10000020
#define CPM_CLKGR1      0x10000028
#define CPM_VPUCDR      0x10000030
#define INTC_ICSR0      0x10001000
#define VIC             0x133e0000
#define VIC_STA         0x1e0
#define VIC_CLR         0x1f0
#define VIC_IRQ         BIT(30)
#define FRAME_NS        40000000        /* fps=25 */

#define MPLL_1200M      0x06405101
#define GATE_IVDC       BIT(3)
#define GATE_VPU        BIT(0)
#define CE              BIT(29)

typedef struct Case {
    uint32_t gates;         /* CLKGR1's, shut */
    uint32_t div;           /* VPUCDR, written with CE and then as given */
    bool stalls;
} Case;

static bool hung(QTestState *qts)
{
    QDict *r = qtest_qmp(qts, "{'execute': 'qom-get', 'arguments': "
                         "{'path': '/machine/soc/isp', "
                         "'property': 'bus-hung'}}");
    bool v = qdict_get_bool(r, "return");

    qobject_unref(r);
    return v;
}

static bool frame_came(QTestState *qts)
{
    bool came;

    qtest_clock_step(qts, 2 * FRAME_NS);
    came = qtest_readl(qts, VIC + VIC_STA) & 1;
    qtest_writel(qts, VIC + VIC_CLR, 0xffffffff);
    return came;
}

static void test_vpu(const void *data)
{
    const Case *c = data;
    QTestState *qts = qtest_init("-machine ingenic-t23 -device image-sensor,"
                                 "model=jxq03,bus=i2c0,fps=25");
    uint32_t gr = qtest_readl(qts, CPM_CLKGR1);

    qtest_writel(qts, CPM_CLKGR0, 0);
    qtest_writel(qts, CPM_CPMPCR, MPLL_1200M);
    qtest_writel(qts, CPM_CLKGR1,
                 (gr & ~(GATE_IVDC | GATE_VPU)) | c->gates);
    qtest_writel(qts, CPM_VPUCDR, c->div | CE);
    qtest_writel(qts, CPM_VPUCDR, c->div);
    g_assert_false(hung(qts));

    qtest_writel(qts, VIC, 1);
    qtest_clock_step(qts, 2 * FRAME_NS);
    g_assert_cmphex(qtest_readl(qts, INTC_ICSR0) & VIC_IRQ, ==, VIC_IRQ);
    g_assert_cmpint(hung(qts), ==, c->stalls);
    qtest_writel(qts, VIC + VIC_CLR, 0xffffffff);
    /* stalled, no more frames come */
    g_assert_cmpint(frame_came(qts), ==, !c->stalls);
    g_assert_cmpint(frame_came(qts), ==, !c->stalls);

    /* a reset recovers, and with the clock right it streams */
    qtest_system_reset(qts);
    g_assert_false(hung(qts));
    qtest_writel(qts, CPM_CLKGR0, 0);
    qtest_writel(qts, CPM_CPMPCR, MPLL_1200M);
    qtest_writel(qts, CPM_CLKGR1, gr & ~(GATE_IVDC | GATE_VPU));
    qtest_writel(qts, CPM_VPUCDR, 0x60000002);
    qtest_writel(qts, VIC, 1);
    g_assert_true(frame_came(qts));
    g_assert_true(frame_came(qts));
    g_assert_false(hung(qts));
    qtest_quit(qts);
}

static const Case vpu_tests[] = {
    /* measured on a T23N */
    { GATE_IVDC | GATE_VPU, 0x60000000, true },
    { GATE_VPU, 0x60000000, true },
    { GATE_IVDC, 0x60000000, true },
    { 0, 0x60000000, true },
    { 0, 0x60000002, false },
    /* as its kernels have it at their first frame */
    { 0, 0x40000002, false },
    { 0, 0x40000001, false },
    /* a gate shut with the divider set: not measured at these two */
    { GATE_VPU, 0x60000002, false },
    { GATE_IVDC, 0x60000002, false },
    /* measured on a T23N under a 7.4 kernel */
    { GATE_IVDC | GATE_VPU, 0x40000002, false },
};

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    for (unsigned i = 0; i < ARRAY_SIZE(vpu_tests); i++) {
        const Case *c = &vpu_tests[i];
        const char *what = c->stalls ? "stalls" : "runs";
        g_autofree char *name =
            g_strdup_printf("ingenic-isp-vpu/t23/gates-%x-div-%08x-%s",
                            c->gates, c->div, what);

        qtest_add_data_func(name, c, test_vpu);
    }
    return g_test_run();
}
