/*
 * QTest testcase for the T23's LZMA decompressor and its clocks
 *
 * As a T23N has it: the engine, inside the IVDC at 0x132f0000, unpacks
 * with CLKGR1 bits 3 and 0 clear, the IVDC's 0x5c bit 0 set and the VPU
 * divider (CPM 0x30) at the vendor loader's 0x60000002, MPLL / 3, and a
 * finished run reads 0x80004008, 0x00004000 once switched off. With the
 * divider as U-Boot's clock driver parks it, 0x60000000 = MPLL / 1, a run
 * ends in status 0x7881 with wrong output, and with bit 31 clear every
 * word reads 0x00007401.
 *
 * The model's own choices, not measured: a gated engine reads 1 and keeps
 * no write, a too-fast run writes nothing, and a start with 0x5c bit 0
 * clear does nothing.
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "libqtest.h"

#define CPM_CPMPCR  0x10000014
#define MPLL_1200M  0x06405101      /* as the loaders set it */
#define CPM_CLKGR1  0x10000028
#define CPM_VPUCDR  0x10000030
#define IVDC_LZMA   0x1320005c
#define LZMA        0x132f0000
#define SRC         0x00100000
#define DST         0x00200000
#define CTRL        0x00
#define BS_BASE     0x04
#define BS_SIZE     0x08
#define DST_BASE    0x0c
#define OUT_LEN     0x14
#define ENABLE      (1u << 31)

#define GATE_IVDC   (1u << 3)
#define GATE_VPU    (1u << 0)
#define VPU_400M    0x60000002      /* the vendor loader's: MPLL / 3 */
#define VPU_PARKED  0x60000000      /* MPLL / 1 */

static const uint8_t stream[] = {
    0x00, 0x00, 0x02, 0x00, 0xe3, 0x00, 0x00, 0x00, 0xa0, 0x31, 0x50, 0xe5,
    0x25, 0xdf, 0x88, 0x4b, 0x70, 0x98, 0x69, 0xf0, 0x55, 0x64, 0xdc, 0x0d,
    0x44, 0x6c, 0xed, 0x87, 0x0f, 0x00, 0x30, 0x30, 0x90, 0x60, 0xc0, 0x43,
    0x82, 0x0a, 0x03, 0x36, 0x3c, 0x84, 0x48, 0x90, 0xa3, 0x42, 0x8b, 0x01,
    0x33, 0x36, 0x9c, 0x78, 0xf0, 0x13, 0x22, 0x4a, 0x82, 0x34, 0x39, 0x8a,
    0x54, 0xa8, 0xd3, 0xa2, 0xcb, 0x80, 0x31, 0x33, 0x96, 0x6c, 0xd8, 0x73,
    0xe2, 0xca, 0x83, 0x37, 0x3f, 0x81, 0x42, 0x84, 0x8b, 0x12, 0x2b, 0x41,
    0xb2, 0x34, 0x99, 0x72, 0xe4, 0x2b, 0x52, 0xaa, 0x42, 0xb5, 0x3a, 0x8d,
    0x5a, 0xb4, 0xeb, 0xd2, 0x6b, 0xc0, 0xb0, 0x31
};

static void payload(uint8_t *out)
{
    for (int i = 0; i < 160; i++) {
        out[i] = (i % 16) * 37 + 11;
    }
    for (int i = 0; i < 67; i++) {
        out[160 + i] = i * 3;
    }
}

/* The vendor loader's run; true if the payload came out */
static bool unpack(QTestState *qts)
{
    uint8_t want[227], got[227];

    payload(want);
    qtest_memwrite(qts, SRC, stream, sizeof(stream));
    qtest_memset(qts, DST, 0xa5, sizeof(got));
    if (!(qtest_readl(qts, LZMA + CTRL) & ENABLE)) {
        qtest_writel(qts, LZMA + CTRL, ENABLE);
    }
    qtest_writel(qts, LZMA + CTRL, 1u << 1);
    qtest_writel(qts, LZMA + BS_BASE, SRC);
    qtest_writel(qts, LZMA + BS_SIZE, sizeof(stream));
    qtest_writel(qts, LZMA + DST_BASE, DST);
    qtest_writel(qts, LZMA + CTRL, 1);
    qtest_memread(qts, DST, got, sizeof(got));
    if (memcmp(got, want, sizeof(want))) {
        for (unsigned i = 0; i < sizeof(got); i++) {
            g_assert_cmphex(got[i], ==, 0xa5);
        }
        return false;
    }
    g_assert_cmpuint(qtest_readl(qts, LZMA + OUT_LEN), ==, sizeof(want));
    return true;
}

static QTestState *start(uint32_t gates, uint32_t vpucdr, uint32_t ivdc)
{
    QTestState *qts = qtest_init("-machine ingenic-t23");
    uint32_t gr = qtest_readl(qts, CPM_CLKGR1);

    g_assert_cmphex(gr & (GATE_IVDC | GATE_VPU), ==, GATE_IVDC | GATE_VPU);
    qtest_writel(qts, CPM_CPMPCR, MPLL_1200M);
    qtest_writel(qts, CPM_CLKGR1, (gr & ~(GATE_IVDC | GATE_VPU)) | gates);
    qtest_writel(qts, CPM_VPUCDR, vpucdr);
    qtest_writel(qts, IVDC_LZMA, ivdc);
    return qts;
}

static void test_vendor(void)
{
    QTestState *qts = start(0, VPU_400M, 1);

    g_assert_true(unpack(qts));
    g_assert_cmphex(qtest_readl(qts, LZMA + CTRL), ==, 0x80004008);
    /* switched off, as the kernel reads it after such a loader */
    qtest_writel(qts, LZMA + CTRL, ENABLE);
    g_assert_cmphex(qtest_readl(qts, LZMA + CTRL), ==, 0x00004000);
    g_assert_true(unpack(qts));
    g_assert_cmphex(qtest_readl(qts, LZMA + CTRL), ==, 0x80004008);
    qtest_quit(qts);
}

static void test_gated(const void *data)
{
    QTestState *qts = start((uintptr_t)data, VPU_400M, 1);

    g_assert_cmphex(qtest_readl(qts, LZMA + CTRL), ==, 1);
    g_assert_cmphex(qtest_readl(qts, LZMA + BS_BASE), ==, 1);
    g_assert_false(unpack(qts));
    g_assert_cmphex(qtest_readl(qts, LZMA + CTRL), ==, 1);

    /* the gates opened, it is as out of reset */
    qtest_writel(qts, CPM_CLKGR1,
                 qtest_readl(qts, CPM_CLKGR1) & ~(GATE_IVDC | GATE_VPU));
    qtest_writel(qts, IVDC_LZMA, 1);
    g_assert_cmphex(qtest_readl(qts, LZMA + BS_BASE), ==, 0);
    g_assert_true(unpack(qts));
    qtest_quit(qts);
}

/* The divider as U-Boot parks it: the engine on the bare MPLL */
static void test_fast(void)
{
    QTestState *qts = start(0, VPU_PARKED, 1);

    for (unsigned off = CTRL; off <= OUT_LEN; off += 4) {
        g_assert_cmphex(qtest_readl(qts, LZMA + off), ==, 0x00007401);
    }
    g_assert_false(unpack(qts));
    g_assert_cmphex(qtest_readl(qts, LZMA + CTRL), ==, 0x80007881);
    g_assert_cmpuint(qtest_readl(qts, LZMA + OUT_LEN), ==, 0);

    /* the loader's divider, written with CE as it writes it */
    qtest_writel(qts, CPM_VPUCDR, VPU_400M);
    g_assert_true(unpack(qts));
    g_assert_cmphex(qtest_readl(qts, LZMA + CTRL), ==, 0x80004008);
    qtest_quit(qts);
}

static void test_ivdc_off(void)
{
    QTestState *qts = start(0, VPU_400M, 0);

    g_assert_false(unpack(qts));
    g_assert_cmphex(qtest_readl(qts, LZMA + CTRL), ==, ENABLE);
    qtest_writel(qts, IVDC_LZMA, 1);
    g_assert_true(unpack(qts));
    qtest_quit(qts);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    qtest_add_func("ingenic/lzma-t23/vendor", test_vendor);
    qtest_add_data_func("ingenic/lzma-t23/ivdc-gated",
                        (void *)(uintptr_t)GATE_IVDC, test_gated);
    qtest_add_data_func("ingenic/lzma-t23/vpu-gated",
                        (void *)(uintptr_t)GATE_VPU, test_gated);
    qtest_add_func("ingenic/lzma-t23/fast", test_fast);
    qtest_add_func("ingenic/lzma-t23/ivdc-off", test_ivdc_off);
    return g_test_run();
}
