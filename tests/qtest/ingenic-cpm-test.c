/*
 * QTest testcase for the Ingenic CPM's reset values
 *
 * One case per part: the registers U-Boot leaves alone, as the part named
 * reads them after U-Boot. OPCR reads 0x80 or 0xe0 more there, from the
 * SPL; 0x1500 is its reset in the T21 manual. With nothing to boot the APLL
 * is off, as the bootrom leaves it for a flash boot, and reads on and locked
 * once enabled; CPCSR reads its stable flags. The memory power controls of the
 * T21 and T30 are at 0xf0 to 0xf8. USBPCR, USBVBFIL and USBPCR1 read as the
 * T21 manual gives them, as every part reads them at its bootrom or once the
 * kernel has set its own bits, and USBPCR1 keeps bit 28 of a write. DRCG
 * reads 1 up to the T32. From the T21 on, USBRDT holds only bits 31, 27 and
 * 2:0 of a write, as a T31X reads it back; the T10's and T20's read
 * 0x02000096 out of reset and hold any write. The MAC PHY control's top byte
 * is read-only: bits 30:29 are the speed the GMAC runs at, MAC_CONFIG.FES
 * (the T32's layout differs, unmeasured with its MAC on). The T21's and
 * T32's I2S duty registers read half the divider's N unless DEN is set, and
 * SSICDR keeps its change enable, bit 28; the T32's keeps bit 27 and reads
 * its busy bit, 28, clear. 0x58 is the T30's EPLL, the T32's SFC0CDR, which
 * keeps the divider its SPL writes, and the A1's USB0VBFIL; the A1's three
 * USB PHYs' reset detect timers hold bits 27 and 2:0 of a write, as an A1N
 * reads them. The A1's gates read as its bootrom leaves them, and CLKGR1 is
 * 16 bits wide.
 * The VPLL is off, as each part's bootrom leaves it (the T10 has none). The
 * DDR, VPU, RSA and ISP dividers keep four bits of a write, as each part
 * reads back the 0xff the vendor U-Boot writes; the T32's ISP divider keeps
 * bits 6 and 3:0 of its low byte.
 * LCR keeps only its low-power mode, bits 1:0: no part answers a power-down
 * request there.
 * A divider's value and STOP take only a write with its CE bit, as on a
 * T31X and a T41LQ: the T23's IVDC behind VPUCDR and the T41's behind
 * ISPACDR stay stopped through a STOP cleared without it.
 * The scratch pad (CPSPR, the A1's at 0x44) takes a write only while its
 * lock, CPSPPR, reads 0x5a5a; the lock keeps 16 bits of a write, and a reset
 * locks it again but leaves the pad as it was, as a T31X, T41NQ and A1N do
 * through a watchdog reset.
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "libqtest.h"

#define CPM             0x10000000
#define GMAC            0x134b0000      /* its MAC_CONFIG */
#define CPAPCR          0x10
#define A1_CPCSR        0xec
#define PLL_EN          0x00000001
#define PLL_ON_LOCK_EN  0x0000000d

typedef struct {
    uint32_t offset, value;
} Reg;

typedef struct {
    const char *part;
    const char *machine;
    const char *soc;            /* the device with the soc-variant property */
    bool t_series;              /* also reads the T-series registers below */
    Reg regs[24];               /* a zero value ends the list */
} CpmCase;

/* RSR, CPPCR, OPCR, CPSPPR and CPCSR on every part from the T10 to the T41 */
static const Reg t_series[] = {
    { 0x08, 0x00000001 }, { 0x0c, 0x00000020 }, { 0x24, 0x00001500 },
    { 0x38, 0x0000a5a5 }, { 0xd4, 0xf8000000 },
};

static const CpmCase cases[] = {
    { "t10l", "ingenic-t10", "ingenic-t31", true,
      { { 0x60, 0x00002002 }, { 0x48, 0x8a800090 }, { 0xe8, 0x40000000 },
        { 0xb0, 0x00000003 }, { 0xb8, 0xffffffff }, { 0xc4, 0x00900000 },
        { 0x3c, 0x409919b8 }, { 0x44, 0x00ff0080 }, { 0xd0, 0x00000001 },
        { 0x40, 0x02000096 } } },
    { "t20x", "ingenic-t20", "ingenic-t31", true,
      { { 0x60, 0x00002002 }, { 0x48, 0x8a800090 }, { 0xe8, 0x40000000 },
        { 0xb0, 0x00000001 },
        { 0xe0, 0x010049c0 }, { 0xc4, 0x00820000 },
        { 0x3c, 0x409919b8 }, { 0x44, 0x00ff0080 }, { 0xd0, 0x00000001 },
        { 0x40, 0x02000096 } } },
    { "t21n", "ingenic-t21", "ingenic-t31", true,
      { { 0x60, 0x00100002 }, { 0x70, 0x00000001 },
        { 0xf0, 0x01041041 }, { 0xf4, 0x01041041 }, { 0xf8, 0xffffffff },
        { 0x40, 0x00000004 }, { 0x48, 0x8a800090 }, { 0x8c, 0x00000002 },
        { 0xe8, 0x40c00000 }, { 0xb0, 0x00000001 },
        { 0xe0, 0x06305040 }, { 0xc4, 0x00000200 },
        { 0x3c, 0x409919b8 }, { 0x44, 0x00ff0080 }, { 0xd0, 0x00000001 } } },
    { "t23n", "ingenic-t23", "ingenic-t31", true,
      { { 0x70, 0x00100002 }, { 0x84, 0x00100002 },
        { 0x40, 0x00000004 }, { 0x48, 0x8a800090 }, { 0x8c, 0x00000020 },
        { 0xe8, 0x40000000 }, { 0xb0, 0x00000001 },
        { 0xe0, 0x010049c4 },
        { 0x3c, 0x409919b8 }, { 0x44, 0x00ff0080 }, { 0xd0, 0x00000001 } } },
    { "t30x", "ingenic-t30", "ingenic-t31", true,
      { { 0x60, 0x00100002 }, { 0x58, 0x06305040 },
        { 0xf0, 0x01041041 }, { 0xf4, 0x01041041 }, { 0xf8, 0xffffffff },
        { 0x40, 0x00000004 }, { 0x48, 0x8a800090 }, { 0x8c, 0x00000002 },
        { 0xe8, 0x40000000 }, { 0xb0, 0x00000001 },
        { 0xe0, 0x06305040 }, { 0xc4, 0x00820200 },
        { 0x3c, 0x409919b8 }, { 0x44, 0x00ff0080 }, { 0xd0, 0x00000001 } } },
    { "t31x", "ingenic-t31", "ingenic-t31", true,
      { { 0x70, 0x00100002 }, { 0x84, 0x00100002 },
        { 0x40, 0x00000004 }, { 0x48, 0x8a800090 }, { 0x8c, 0x00000020 },
        { 0xe8, 0x40000000 }, { 0xb0, 0x00000001 },
        { 0xe0, 0x010049c0 },
        { 0x3c, 0x409919b8 }, { 0x44, 0x00ff0080 }, { 0xd0, 0x00000001 } } },
    { "t32lq", "ingenic-t32", "ingenic-t31", true,
      { { 0x70, 0x00100002 }, { 0x78, 0x00000001 },
        { 0x84, 0x00100002 }, { 0x88, 0x00000001 },
        { 0x40, 0x00000004 }, { 0x48, 0x8a800090 }, { 0x8c, 0x00000020 },
        { 0xe8, 0x80000000 }, { 0x58, 0x00000100 }, { 0xa4, 0x00108000 },
        { 0xac, 0x00000100 }, { 0xd0, 0x00000001 }, { 0xb0, 0x00000001 },
        { 0xe0, 0x010049c0 }, { 0x68, 0x0010c000 },
        { 0x3c, 0x409919b8 }, { 0x44, 0x00ff0080 } } },
    { "t40n", "ingenic-t40", "ingenic-t40", true,
      { { 0x70, 0x00100002 }, { 0x84, 0x00100002 },
        { 0x3c, 0x409919b8 }, { 0x40, 0x00000004 }, { 0x48, 0x8a800090 },
        { 0x68, 0x00108000 }, { 0x6c, 0x00108000 }, { 0x8c, 0x00000006 },
        { 0xe8, 0x40000000 }, { 0xb0, 0x00000001 },
        { 0xe0, 0x010049c0 }, { 0xc4, 0x04000000 }, { 0x44, 0x00ff0080 } } },
    { "t40xp", "ingenic-t40", "ingenic-t40", true,
      { { 0x70, 0x00100002 }, { 0x84, 0x00100002 },
        { 0x3c, 0x409919b8 }, { 0x40, 0x00000004 }, { 0x48, 0x8a800090 },
        { 0x68, 0x00108000 }, { 0x6c, 0x00108000 }, { 0x8c, 0x00000006 },
        { 0xe8, 0x40000000 }, { 0xb0, 0x00000001 },
        { 0xe0, 0x010049c0 }, { 0xc4, 0x04000000 }, { 0x44, 0x00ff0080 } } },
    { "t41lq", "ingenic-t41", "ingenic-t40", true,
      { { 0x70, 0x00100002 }, { 0x84, 0x00100002 },
        { 0x3c, 0x409919b8 }, { 0x40, 0x00000004 }, { 0x48, 0x8a800090 },
        { 0x68, 0x00108000 }, { 0x6c, 0x00108000 }, { 0x8c, 0x0000008c },
        { 0xe8, 0x40000000 }, { 0xb0, 0x00000001 },
        { 0xe0, 0x08105020 }, { 0x44, 0x00ff0080 } } },
    { "a1n", "ingenic-a1", "ingenic-a1", false,
      { { 0x08, 0x00000001 }, { 0x0c, 0x00000020 }, { 0x34, 0x00001500 },
        { 0x48, 0x0000a5a5 }, { 0xa0, 0x00100002 }, { 0xa8, 0x00100002 },
        { 0x100, 0x00100002 }, { 0x108, 0x00100002 },
        { 0x50, 0x409919b8 }, { 0x54, 0x00000004 }, { 0x58, 0x00ff0080 },
        { 0x5c, 0x8a800090 }, { 0x70, 0x409919b8 }, { 0x74, 0x00000004 },
        { 0x78, 0x00ff0080 }, { 0x7c, 0x8a800090 }, { 0xe0, 0x00000015 },
        { 0x98, 0x00108000 }, { 0x9c, 0x00108000 }, { 0xb0, 0x00000800 },
        { 0x30, 0xf4b00700 }, { 0x38, 0x0000ffff } } },
};

static void check(QTestState *qts, const char *part, const Reg *r, int n)
{
    for (int i = 0; i < n && r[i].value; i++) {
        g_test_message("%s 0x%02x", part, r[i].offset);
        g_assert_cmphex(qtest_readl(qts, CPM + r[i].offset), ==, r[i].value);
    }
}

static void test_case(const void *data)
{
    const CpmCase *c = data;
    uint32_t apll;
    QTestState *qts = qtest_initf("-machine %s -global %s.soc-variant=%s",
                                  c->machine, c->soc, c->part);

    if (c->t_series) {
        check(qts, c->part, t_series, ARRAY_SIZE(t_series));
    } else {
        g_assert_cmphex(qtest_readl(qts, CPM + A1_CPCSR), ==, 0x7c000000);
    }
    check(qts, c->part, c->regs, ARRAY_SIZE(c->regs));
    apll = qtest_readl(qts, CPM + CPAPCR);
    g_assert_cmphex(apll & PLL_ON_LOCK_EN, ==, 0);
    qtest_writel(qts, CPM + CPAPCR, apll | PLL_EN);
    g_assert_cmphex(qtest_readl(qts, CPM + CPAPCR) & PLL_ON_LOCK_EN, ==,
                    PLL_ON_LOCK_EN);
    qtest_quit(qts);
}

static void test_usb_phy(const void *data)
{
    const char *machine = data;
    QTestState *qts = qtest_initf("-machine %s", machine);
    bool t20 = !strcmp(machine, "ingenic-t20");

    qtest_writel(qts, CPM + 0x40, 0x0a000096);
    g_assert_cmphex(qtest_readl(qts, CPM + 0x40), ==,
                    t20 ? 0x0a000096 : 0x08000006);
    qtest_writel(qts, CPM + 0x40, 0xffffffff);
    g_assert_cmphex(qtest_readl(qts, CPM + 0x40), ==,
                    t20 ? 0xffffffff : 0x88000007);
    qtest_writel(qts, CPM + 0xe8, 0x00000004);
    g_assert_cmphex(qtest_readl(qts, CPM + 0xe8), ==, 0x40000004);
    qtest_writel(qts, CPM + 0x48, 0x10000000);
    g_assert_cmphex(qtest_readl(qts, CPM + 0x48), ==, 0x10000000);
    qtest_quit(qts);
}

static void test_i2s_duty(const void *data)
{
    const char *machine = data;
    QTestState *qts = qtest_initf("-machine %s", machine);

    if (!strcmp(machine, "ingenic-t21")) {
        qtest_writel(qts, CPM + 0x60, 0x21000d2f);
        g_assert_cmphex(qtest_readl(qts, CPM + 0x60), ==, 0x21000d2f);
        g_assert_cmphex(qtest_readl(qts, CPM + 0x70), ==, 0x697);
        qtest_writel(qts, CPM + 0x70, 0x40000123);
        g_assert_cmphex(qtest_readl(qts, CPM + 0x70), ==, 0x40000123);
        qtest_writel(qts, CPM + 0x74, 0x58000017);
        g_assert_cmphex(qtest_readl(qts, CPM + 0x74), ==, 0x50000017);
    } else {
        qtest_writel(qts, CPM + 0x70, 0x28006ddd);
        qtest_writel(qts, CPM + 0x84, 0x02000777);
        g_assert_cmphex(qtest_readl(qts, CPM + 0x78), ==, 0x36ee);
        g_assert_cmphex(qtest_readl(qts, CPM + 0x88), ==, 0x3bb);
    }
    qtest_quit(qts);
}

static void test_wmask(const void *data)
{
    const char *machine = data;
    QTestState *qts = qtest_initf("-machine %s", machine);

    if (!strcmp(machine, "ingenic-t41")) {
        qtest_writel(qts, CPM + 0x80, 0x400000ff);
        g_assert_cmphex(qtest_readl(qts, CPM + 0x80), ==, 0x4000000f);
    } else {
        qtest_writel(qts, CPM + 0x2c, 0xa00000f1);
        g_assert_cmphex(qtest_readl(qts, CPM + 0x2c), ==, 0xa0000001);
        qtest_writel(qts, CPM + 0x30, 0x480000ff);
        g_assert_cmphex(qtest_readl(qts, CPM + 0x30), ==, 0x4800000f);
    }
    if (!strcmp(machine, "ingenic-t30")) {
        qtest_writel(qts, CPM + 0x80, 0x480000ff);
        g_assert_cmphex(qtest_readl(qts, CPM + 0x80), ==, 0x4800000f);
    }
    if (!strcmp(machine, "ingenic-t20")) {
        qtest_writel(qts, CPM + 0x60, 0x080020ff);
        g_assert_cmphex(qtest_readl(qts, CPM + 0x60), ==, 0x000020ff);
    }
    if (!strcmp(machine, "ingenic-t32")) {
        qtest_writel(qts, CPM + 0x80, 0x400000ff);
        g_assert_cmphex(qtest_readl(qts, CPM + 0x80), ==, 0x4000004f);
    }
    qtest_quit(qts);
}

static void test_mac_speed(const void *data)
{
    const char *machine = data;
    QTestState *qts = qtest_initf("-machine %s", machine);
    uint32_t phyc = qtest_readl(qts, CPM + 0xe8);
    uint32_t fast = strcmp(machine, "ingenic-t32") ? 1u << 29 : 0;

    qtest_writel(qts, GMAC, 0x0000c80c);
    g_assert_cmphex(qtest_readl(qts, CPM + 0xe8), ==, phyc | fast);
    qtest_writel(qts, GMAC, 0x0000880c);
    g_assert_cmphex(qtest_readl(qts, CPM + 0xe8), ==, phyc);
    qtest_quit(qts);
}

/*
 * The T20's MACPHYC keeps the INTF a driver writes beside the reset value's
 * bit 30, and the MAC reports it as its active PHY interface (ACTPHYIF,
 * HW feature bits 30:28); the other families' MACs do not follow it
 */
static void test_mac_intf(const void *data)
{
    const char *machine = data;
    QTestState *qts = qtest_initf("-machine %s", machine);
    bool t20 = !strcmp(machine, "ingenic-t20");
    static const uint32_t intf[] = { 4, 1, 0, 4 };

    g_assert_cmphex(qtest_readl(qts, GMAC + 0x1058) >> 28 & 7, ==, 0);
    for (int i = 0; i < ARRAY_SIZE(intf); i++) {
        qtest_writel(qts, CPM + 0xe8, intf[i]);
        g_assert_cmphex(qtest_readl(qts, CPM + 0xe8) & 0x40000007, ==,
                        0x40000000 | intf[i]);
        g_assert_cmphex(qtest_readl(qts, GMAC + 0x1058) >> 28 & 7, ==,
                        t20 ? intf[i] : 0);
    }
    qtest_quit(qts);
}

static void test_cpepcr(const void *data)
{
    const char *machine = data;
    QTestState *qts = qtest_initf("-machine %s", machine);
    bool t30 = !strcmp(machine, "ingenic-t30");

    qtest_writel(qts, CPM + 0x58, 0x60000117);
    g_assert_cmphex(qtest_readl(qts, CPM + 0x58), ==,
                    t30 ? 0x6000011f : 0x60000117);
    if (!strcmp(machine, "ingenic-a1")) {
        qtest_writel(qts, CPM + 0x74, 0xffffffff);
        g_assert_cmphex(qtest_readl(qts, CPM + 0x74), ==, 0x08000007);
        qtest_writel(qts, CPM + 0x68, 0xffffffff);
        g_assert_cmphex(qtest_readl(qts, CPM + 0x68), ==, 0xffffffff);
        qtest_writel(qts, CPM + 0x38, 0xfffffeff);
        g_assert_cmphex(qtest_readl(qts, CPM + 0x38), ==, 0x0000feff);
    } else if (!t30) {
        qtest_writel(qts, CPM + 0x74, 0x78000017);
        g_assert_cmphex(qtest_readl(qts, CPM + 0x74), ==, 0x68000017);
    }
    qtest_quit(qts);
}

static void test_a1_mac0phyc(const void *data)
{
    QTestState *qts = qtest_init("-machine ingenic-a1");

    /* the kernel's write of bit 31 reads back clear on an A1N */
    qtest_writel(qts, CPM + 0xc8, 0x80020202);
    g_assert_cmphex(qtest_readl(qts, CPM + 0xc8), ==, 0x00020202);
    qtest_writel(qts, CPM + 0xc8, 0x80000002);
    g_assert_cmphex(qtest_readl(qts, CPM + 0xc8), ==, 0x00000002);
    qtest_quit(qts);
}

static void test_a1_msc_cdr(const void *data)
{
    QTestState *qts = qtest_init("-machine ingenic-a1");

    /* CE and busy never read back, the divider and source do */
    for (int reg = 0x98; reg <= 0x9c; reg += 4) {
        qtest_writel(qts, CPM + reg, 0xf0308007);
        g_assert_cmphex(qtest_readl(qts, CPM + reg), ==, 0xc0308007);
    }
    qtest_quit(qts);
}

/* What the board's direct boot leaves, as an A1N reads it at U-Boot */
static void test_a1_direct(const void *data)
{
    static const Reg regs[] = {
        { 0x30, 0xf4b00500 }, { 0x34, 0x000015e0 }, { 0x38, 0x0000feff },
        { 0x3c, 0x60000001 }, { 0x98, 0xc0308007 }, { 0x9c, 0xc0108007 },
        { 0x4c, 0x00000006 }, { 0x5c, 0xfa800390 }, { 0xa4, 1 }, { 0xac, 1 },
        { 0x104, 1 }, { 0x10c, 1 }, { 0xc4, 0xe000003b },
        { 0xc8, 0x00020202 },
    };
    g_autofree char *kernel = NULL;
    int fd = g_file_open_tmp("a1-cpm-XXXXXX", &kernel, NULL);
    QTestState *qts;

    g_assert_cmpint(fd, >=, 0);
    g_assert_cmpint(write(fd, "\0\0\0\0\0\0\0\0", 8), ==, 8);
    close(fd);
    qts = qtest_initf("-machine ingenic-a1 -kernel %s", kernel);
    check(qts, "a1n", regs, ARRAY_SIZE(regs));
    qtest_quit(qts);
    unlink(kernel);
}

static void test_scratch_pad(const void *data)
{
    const char *machine = data;
    QTestState *qts = qtest_initf("-machine %s", machine);
    uint32_t pad = CPM + (strcmp(machine, "ingenic-a1") ? 0x34 : 0x44);
    uint32_t lock = pad + 4;

    qtest_writel(qts, pad, 0x12345678);
    g_assert_cmphex(qtest_readl(qts, pad), ==, 0);
    qtest_writel(qts, lock, 0xffffffff);
    g_assert_cmphex(qtest_readl(qts, lock), ==, 0xffff);
    qtest_writel(qts, pad, 0x12345678);
    g_assert_cmphex(qtest_readl(qts, pad), ==, 0);
    qtest_writel(qts, lock, 0xffff5a5a);
    g_assert_cmphex(qtest_readl(qts, lock), ==, 0x5a5a);
    qtest_writel(qts, pad, 0x1a2b3c4d);
    g_assert_cmphex(qtest_readl(qts, pad), ==, 0x1a2b3c4d);
    qtest_writel(qts, lock, 0xa5a5);
    qtest_writel(qts, pad, 0);
    g_assert_cmphex(qtest_readl(qts, pad), ==, 0x1a2b3c4d);

    qtest_writel(qts, lock, 0x5a5a);
    qtest_system_reset(qts);
    g_assert_cmphex(qtest_readl(qts, lock), ==, 0xa5a5);
    g_assert_cmphex(qtest_readl(qts, pad), ==, 0x1a2b3c4d);
    qtest_quit(qts);
}

static void test_lcr(const void *data)
{
    QTestState *qts = qtest_initf("-machine %s", (const char *)data);

    g_assert_cmphex(qtest_readl(qts, CPM + 0x04), ==, 0);
    qtest_writel(qts, CPM + 0x04, 0xffffffff);
    g_assert_cmphex(qtest_readl(qts, CPM + 0x04), ==, 0x3);
    qtest_quit(qts);
}

/*
 * The IVDC on its parent divider (the T23's VPUCDR, the T41's ISPACDR):
 * stopped through CE it reads 0 and keeps no write, where silicon hangs;
 * STOP cleared without CE leaves it so, as a T41LQ under its vendor U-Boot
 */
static void test_ivdc_clock(const void *data)
{
    const char *machine = data;
    QTestState *qts = qtest_initf("-machine %s", machine);
    uint32_t cdr = CPM + (strcmp(machine, "ingenic-t23") ? 0xac : 0x30);
    uint32_t ivdc_en = 0x13200040;

    /* the T23's IVDC answers 1 until its CLKGR1 bit 3 is clear */
    qtest_writel(qts, CPM + 0x28, 0);
    qtest_writel(qts, ivdc_en, 5);
    g_assert_cmphex(qtest_readl(qts, ivdc_en), ==, 5);
    qtest_writel(qts, cdr, 1u << 29 | 1u << 27 | 2);
    g_assert_cmphex(qtest_readl(qts, ivdc_en), ==, 0);
    qtest_writel(qts, ivdc_en, 7);
    qtest_writel(qts, cdr, 2);
    g_assert_cmphex(qtest_readl(qts, cdr), ==, 2);
    g_assert_cmphex(qtest_readl(qts, ivdc_en), ==, 0);
    qtest_writel(qts, cdr, 1u << 29 | 2);
    g_assert_cmphex(qtest_readl(qts, ivdc_en), ==, 5);
    qtest_quit(qts);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);

    for (int i = 0; i < ARRAY_SIZE(cases); i++) {
        g_autofree char *path = g_strdup_printf("ingenic-cpm/%s",
                                                cases[i].part);
        qtest_add_data_func(path, &cases[i], test_case);
    }
    qtest_add_data_func("ingenic-cpm/usb-phy/t20", "ingenic-t20", test_usb_phy);
    qtest_add_data_func("ingenic-cpm/usb-phy/t31", "ingenic-t31", test_usb_phy);
    qtest_add_data_func("ingenic-cpm/usb-phy/t40", "ingenic-t40", test_usb_phy);
    qtest_add_data_func("ingenic-cpm/wmask/t20", "ingenic-t20", test_wmask);
    qtest_add_data_func("ingenic-cpm/wmask/t31", "ingenic-t31", test_wmask);
    qtest_add_data_func("ingenic-cpm/wmask/t41", "ingenic-t41", test_wmask);
    qtest_add_data_func("ingenic-cpm/wmask/t32", "ingenic-t32", test_wmask);
    qtest_add_data_func("ingenic-cpm/wmask/t30", "ingenic-t30", test_wmask);
    qtest_add_data_func("ingenic-cpm/cpepcr/t30", "ingenic-t30", test_cpepcr);
    qtest_add_data_func("ingenic-cpm/mac-speed/t21", "ingenic-t21",
                        test_mac_speed);
    qtest_add_data_func("ingenic-cpm/mac-speed/t31", "ingenic-t31",
                        test_mac_speed);
    qtest_add_data_func("ingenic-cpm/mac-speed/t32", "ingenic-t32",
                        test_mac_speed);
    qtest_add_data_func("ingenic-cpm/mac-speed/t41", "ingenic-t41",
                        test_mac_speed);
    qtest_add_data_func("ingenic-cpm/mac-intf/t20", "ingenic-t20",
                        test_mac_intf);
    qtest_add_data_func("ingenic-cpm/mac-intf/t31", "ingenic-t31",
                        test_mac_intf);
    qtest_add_data_func("ingenic-cpm/cpepcr/t32", "ingenic-t32", test_cpepcr);
    qtest_add_data_func("ingenic-cpm/cpepcr/a1", "ingenic-a1", test_cpepcr);
    qtest_add_data_func("ingenic-cpm/i2s-duty/t21", "ingenic-t21",
                        test_i2s_duty);
    qtest_add_data_func("ingenic-cpm/i2s-duty/t32", "ingenic-t32",
                        test_i2s_duty);
    qtest_add_data_func("ingenic-cpm/ivdc-clock/t23", "ingenic-t23",
                        test_ivdc_clock);
    qtest_add_data_func("ingenic-cpm/ivdc-clock/t41", "ingenic-t41",
                        test_ivdc_clock);
    qtest_add_data_func("ingenic-cpm/lcr/t10", "ingenic-t10", test_lcr);
    qtest_add_data_func("ingenic-cpm/lcr/t31", "ingenic-t31", test_lcr);
    qtest_add_data_func("ingenic-cpm/lcr/t41", "ingenic-t41", test_lcr);
    qtest_add_data_func("ingenic-cpm/lcr/a1", "ingenic-a1", test_lcr);
    qtest_add_data_func("ingenic-cpm/scratch-pad/t31", "ingenic-t31",
                        test_scratch_pad);
    qtest_add_data_func("ingenic-cpm/scratch-pad/t41", "ingenic-t41",
                        test_scratch_pad);
    qtest_add_data_func("ingenic-cpm/mac0phyc/a1", NULL, test_a1_mac0phyc);
    qtest_add_data_func("ingenic-cpm/msc-cdr/a1", NULL, test_a1_msc_cdr);
    qtest_add_data_func("ingenic-cpm/direct-boot/a1", NULL, test_a1_direct);
    qtest_add_data_func("ingenic-cpm/scratch-pad/a1", "ingenic-a1",
                        test_scratch_pad);
    return g_test_run();
}
