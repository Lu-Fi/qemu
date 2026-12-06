/*
 * QTest testcase for the Ingenic GPIO's pad registers and power-on values
 *
 * Each port as its part's bootrom leaves it on silicon, read through the
 * bootrom on a T10L, T31X, T32LQ, T41NQ and A1N, with the pins the bootrom
 * puts in a function for flash and cards as inputs again. A pad register
 * (pulls, drive strength, slew rate, ...) holds what is written, with set
 * and clear ports at +4 and +8; the T32's PxUPD, at 0x1e4, has none. An
 * offset a family lacks reads 0. The T30's keep only the bits of the pins
 * a port has, and 0x100 is read-only there. The T20's pull disable at 0x60
 * reads 0 and drops writes on the T21 and T30.
 *
 * The pulls: a two-bit field a pin on the T21 and T30 (1 up, 2 down), an
 * up and a down enable bit a pin from the T23 and T31 on, as a T21N's, a
 * T23N's and a T31X's pads follow them. A pad named in float-pX reads 0
 * while its pull-down is on; any other pad reads what outside holds on it,
 * whatever its pulls. Measured on silicon: a T21N's port C keeps only its
 * pins' bits of the pulls and its PC17 field 2 and 3 pull down; a floating
 * T23DL or T31X pad reads 0 with no pull and keeps its level with both
 * enables on; a T20X's PC9 follows its PXPEN bit.
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "libqtest.h"

#define GPIO            0x10010000

typedef struct GpioReset {
    const char *args;
    uint32_t stride;
    struct {
        unsigned port;
        uint32_t off, value;
    } r[6];
} GpioReset;

static const GpioReset resets[] = {
    { "-machine ingenic-t10 -global ingenic-t31.soc-variant=t10l", 0x100, {
        { 0, 0x20, 0x1fffffff }, { 1, 0x40, 0x01c80000 },
        { 1, 0x60, 0xff06040e }, { 2, 0x30, 0x0007fbff },
    } },
    { "-machine ingenic-t31 -global ingenic-t31.soc-variant=t31x", 0x1000, {
        { 0, 0x20, 0x1fc7ffc0 }, { 0, 0x110, 0x1fc33800 },
        { 0, 0x130, 0xaaaaa000 }, { 0, 0x140, 0x02aaa02a },
        { 2, 0x110, 0x00004309 }, { 2, 0x160, 0x001e0000 },
    } },
    { "-machine ingenic-t32 -global ingenic-t31.soc-variant=t32lq", 0x1000, {
        { 0, 0x110, 0x1f80fc00 }, { 2, 0x20, 0x83fffbff },
        { 2, 0x130, 0x55855565 }, { 2, 0x1e4, 0 },
    } },
    { "-machine ingenic-t41 -global ingenic-t40.soc-variant=t41nq", 0x1000, {
        { 0, 0x20, 0xffffffc0 }, { 0, 0x130, 0x000fffc0 },
        { 0, 0x140, 0xfff00000 }, { 1, 0x20, 0xfe4fefff },
        { 3, 0x130, 0x00001fff },
    } },
    { "-machine ingenic-a1", 0x1000, {
        { 1, 0x110, 0x00000a00 }, { 2, 0x40, 0x000f0000 },
        { 2, 0x110, 0x02400001 }, { 4, 0x130, 0x0001ffff },
    } },
};

static void test_reset(const void *data)
{
    const GpioReset *c = data;
    QTestState *qts = qtest_init(c->args);

    for (unsigned i = 0; i < ARRAY_SIZE(c->r) && c->r[i].off; i++) {
        uint32_t a = GPIO + c->r[i].port * c->stride + c->r[i].off;

        g_assert_cmphex(qtest_readl(qts, a), ==, c->r[i].value);
    }
    qtest_quit(qts);
}

static void test_pads(void)
{
    QTestState *qts = qtest_init("-machine ingenic-t32 "
                                 "-global ingenic-t31.soc-variant=t32lq");
    uint32_t pc = GPIO + 0x2000;

    /* drive strength 0 on PC: set and clear ports */
    qtest_writel(qts, pc + 0x130, 0);
    qtest_writel(qts, pc + 0x134, 0x00f0000f);
    g_assert_cmphex(qtest_readl(qts, pc + 0x130), ==, 0x00f0000f);
    qtest_writel(qts, pc + 0x138, 0x0000000c);
    g_assert_cmphex(qtest_readl(qts, pc + 0x130), ==, 0x00f00003);

    /* PxUPD holds its write; 0x1e8 is no clear of it */
    qtest_writel(qts, pc + 0x1e4, 1);
    qtest_writel(qts, pc + 0x1e8, 1);
    g_assert_cmphex(qtest_readl(qts, pc + 0x1e4), ==, 1);
    qtest_quit(qts);

    /* the T30: PD's pins, two bits a pin in the pulls and drive strength */
    qts = qtest_init("-machine ingenic-t30 "
                     "-global ingenic-t31.soc-variant=t30x");
    qtest_writel(qts, GPIO + 0x114, 0x1);
    g_assert_cmphex(qtest_readl(qts, GPIO + 0x110), ==, 0x05400001);
    g_assert_cmphex(qtest_readl(qts, GPIO + 0x140), ==, 0x02aaa2aa);
    /* PD's PXPIN as a T30X's U-Boot prompt reads it: only its pins, high */
    g_assert_cmphex(qtest_readl(qts, GPIO + 0x3000), ==, 0x0fcff3fc);
    qtest_writel(qts, GPIO + 0x3110, 0xffffffff);
    g_assert_cmphex(qtest_readl(qts, GPIO + 0x3110), ==, 0xff0ffff0);
    qtest_writel(qts, GPIO + 0x3124, 0xffffffff);
    g_assert_cmphex(qtest_readl(qts, GPIO + 0x3120), ==, 0x00fff0ff);
    qtest_writel(qts, GPIO + 0x3130, 0xffffffff);
    g_assert_cmphex(qtest_readl(qts, GPIO + 0x3130), ==, 0xff0ffff0);
    qtest_writel(qts, GPIO + 0x3150, 0xffffffff);
    g_assert_cmphex(qtest_readl(qts, GPIO + 0x3150), ==, 0x0fcff3fc);
    qtest_writel(qts, GPIO + 0x3104, 0x1);
    g_assert_cmphex(qtest_readl(qts, GPIO + 0x3100), ==, 0);
    g_assert_cmphex(qtest_readl(qts, GPIO + 0x100), ==, 1);
    qtest_writel(qts, GPIO + 0x2188, 0x1);
    g_assert_cmphex(qtest_readl(qts, GPIO + 0x2180), ==, 0x1ffffbfe);
    qtest_writel(qts, GPIO + 0x2184, 0xffffffff);
    g_assert_cmphex(qtest_readl(qts, GPIO + 0x2180), ==, 0x1ffffbff);
    qtest_writel(qts, GPIO + 0x2064, 0xffffffff);
    qtest_writel(qts, GPIO + 0x2060, 0x3);
    g_assert_cmphex(qtest_readl(qts, GPIO + 0x2060), ==, 0);
    qtest_writel(qts, GPIO + 0x2074, 0x1);
    g_assert_cmphex(qtest_readl(qts, GPIO + 0x2070), ==, 0);
    qtest_quit(qts);

    /* the T21's 0x60 is gone too */
    qts = qtest_init("-machine ingenic-t21 "
                     "-global ingenic-t31.soc-variant=t21n");
    qtest_writel(qts, GPIO + 0x64, 0x19800000);
    g_assert_cmphex(qtest_readl(qts, GPIO + 0x60), ==, 0);
    /* three ports: a T21N reads 0 over the fourth's registers */
    for (unsigned off = 0; off < 0x200; off += 4) {
        qtest_writel(qts, GPIO + 0x3000 + off, 0xffffffff);
        g_assert_cmphex(qtest_readl(qts, GPIO + 0x3000 + off), ==, 0);
    }
    qtest_quit(qts);

    /* a T32LQ reads 0 at 0x170 and drops the writes to it, set and clear */
    qts = qtest_init("-machine ingenic-t32");
    qtest_writel(qts, GPIO + 0x1174, 0xffffffff);
    g_assert_cmphex(qtest_readl(qts, GPIO + 0x1170), ==, 0);
    qtest_writel(qts, GPIO + 0x1170, 0xffffffff);
    g_assert_cmphex(qtest_readl(qts, GPIO + 0x1170), ==, 0);
    qtest_writel(qts, GPIO + 0x1178, 0xffffffff);
    g_assert_cmphex(qtest_readl(qts, GPIO + 0x1170), ==, 0);
    qtest_quit(qts);
}

static unsigned pin(QTestState *qts, unsigned port, unsigned bit)
{
    return qtest_readl(qts, GPIO + port * 0x1000) >> bit & 1;
}

/* Enable bits: PUEN at 0x110, PDEN at 0x120, set and clear ports */
static void test_pull_split(void)
{
    QTestState *qts = qtest_init("-machine ingenic-t31 "
                                 "-global ingenic-t31.soc-variant=t31x "
                                 "-global ingenic-gpio.float-pb=0x08040000");
    uint32_t pb = GPIO + 0x1000, b27 = 1u << 27, b18 = 1u << 18;

    /* PB18, PB27 and PB28 reset pulled down: the floating two read so */
    g_assert_cmphex(qtest_readl(qts, pb + 0x120), ==, 0x98060400);
    g_assert_cmpuint(pin(qts, 1, 27), ==, 0);
    g_assert_cmpuint(pin(qts, 1, 18), ==, 0);
    g_assert_cmpuint(pin(qts, 1, 28), ==, 1);

    /* no pull, up, down again: bit 27 of each register, no other pad's */
    qtest_writel(qts, pb + 0x128, b27);
    g_assert_cmpuint(pin(qts, 1, 27), ==, 0);
    g_assert_cmpuint(pin(qts, 1, 18), ==, 0);
    qtest_writel(qts, pb + 0x114, b27);
    g_assert_cmphex(qtest_readl(qts, pb + 0x110), ==, 0x67094800 | b27);
    g_assert_cmpuint(pin(qts, 1, 27), ==, 1);
    qtest_writel(qts, pb + 0x118, b27);
    qtest_writel(qts, pb + 0x124, b27);
    g_assert_cmpuint(pin(qts, 1, 27), ==, 0);
    /* the T21's field for PB27 is PB22's and PB23's pull-down here */
    qtest_writel(qts, pb + 0x128, b27);
    qtest_writel(qts, pb + 0x124, 2u << 22);
    g_assert_cmpuint(pin(qts, 1, 27), ==, 0);
    qtest_writel(qts, pb + 0x128, 2u << 22);

    /* a falling edge interrupt on PB27 latches as its pull-up goes */
    qtest_writel(qts, pb + 0x114, b27);
    qtest_writel(qts, pb + 0x58, b27);
    qtest_writel(qts, pb + 0x34, b27);
    qtest_writel(qts, pb + 0x48, b27);
    qtest_writel(qts, pb + 0x14, b27);
    g_assert_cmphex(qtest_readl(qts, pb + 0x50) & b27, ==, 0);
    qtest_writel(qts, pb + 0x118, b27);
    g_assert_cmphex(qtest_readl(qts, pb + 0x50) & b27, ==, b27);
    qtest_writel(qts, pb + 0x18, b27);
    qtest_writel(qts, pb + 0x58, b27);

    /* an output drives its own level, and outside can hold a pad low */
    qtest_writel(qts, pb + 0x38, b18);
    qtest_writel(qts, pb + 0x44, b18);
    g_assert_cmpuint(pin(qts, 1, 18), ==, 1);
    qtest_writel(qts, pb + 0x34, b18);
    g_assert_cmpuint(pin(qts, 1, 18), ==, 0);
    qtest_writel(qts, pb + 0x128, b18);
    qtest_writel(qts, pb + 0x114, b18);
    g_assert_cmpuint(pin(qts, 1, 18), ==, 1);
    qtest_qmp_assert_success(qts, "{ 'execute': 'qom-set', 'arguments': "
                             "{ 'path': '/machine/soc/gpio', "
                             "'property': 'in-pb', 'value': %u } }", ~b18);
    g_assert_cmpuint(pin(qts, 1, 18), ==, 0);
    qtest_quit(qts);

    /* no pad floats unless told: a pull-down leaves the pad as it reads */
    qts = qtest_init("-machine ingenic-t31 "
                     "-global ingenic-t31.soc-variant=t31x");
    g_assert_cmpuint(pin(qts, 1, 27), ==, 1);
    qtest_writel(qts, pb + 0x118, UINT32_MAX);
    qtest_writel(qts, pb + 0x124, UINT32_MAX);
    g_assert_cmphex(qtest_readl(qts, pb), ==, UINT32_MAX);
    qtest_quit(qts);
}

/* The T20's ports are 0x100 apart */
static unsigned pc9(QTestState *qts)
{
    return qtest_readl(qts, GPIO + 0x200) >> 9 & 1;
}

/* Fields: pins 0-15 in 0x110, 16-31 in 0x120, 1 up and 2 down */
static void test_pull_field(void)
{
    QTestState *qts = qtest_init("-machine ingenic-t21 "
                                 "-global ingenic-t31.soc-variant=t21n "
                                 "-global ingenic-gpio.float-pc=0x00020800");
    uint32_t pc = GPIO + 0x2000;

    /* PC17 resets pulled down, PC11 with no pull */
    g_assert_cmphex(qtest_readl(qts, pc + 0x110), ==, 0x90050009);
    g_assert_cmphex(qtest_readl(qts, pc + 0x120), ==, 0x0000002a);
    g_assert_cmpuint(pin(qts, 2, 17), ==, 0);
    g_assert_cmpuint(pin(qts, 2, 11), ==, 1);
    /* PC16 and PC18 are pulled down too, and do not float */
    g_assert_cmpuint(pin(qts, 2, 16), ==, 1);
    g_assert_cmpuint(pin(qts, 2, 18), ==, 1);

    qtest_writel(qts, pc + 0x114, 2u << 22);
    g_assert_cmpuint(pin(qts, 2, 11), ==, 0);
    qtest_writel(qts, pc + 0x118, 3u << 22);
    qtest_writel(qts, pc + 0x114, 1u << 22);
    g_assert_cmpuint(pin(qts, 2, 11), ==, 1);
    qtest_writel(qts, pc + 0x118, 3u << 22);
    g_assert_cmpuint(pin(qts, 2, 11), ==, 1);
    /* bit 11 of 0x120, a T31's pull-down of the pad, is PC21's field */
    qtest_writel(qts, pc + 0x124, 1u << 11);
    g_assert_cmpuint(pin(qts, 2, 11), ==, 1);

    qtest_writel(qts, pc + 0x120, 0x00000026);
    g_assert_cmpuint(pin(qts, 2, 17), ==, 1);
    qtest_writel(qts, pc + 0x120, 0x00000022);
    g_assert_cmpuint(pin(qts, 2, 17), ==, 1);
    qtest_writel(qts, pc + 0x120, 0x0000002a);
    g_assert_cmpuint(pin(qts, 2, 17), ==, 0);
    qtest_quit(qts);

    /* T21N, measured: port C's pull registers keep their pins' bits */
    qts = qtest_init("-machine ingenic-t21 "
                     "-global ingenic-t31.soc-variant=t21n "
                     "-global ingenic-gpio.float-pc=0x00020000");
    qtest_writel(qts, pc + 0x110, UINT32_MAX);
    g_assert_cmphex(qtest_readl(qts, pc + 0x110), ==, 0xffcfffff);
    qtest_writel(qts, pc + 0x120, UINT32_MAX);
    g_assert_cmphex(qtest_readl(qts, pc + 0x120), ==, 0x3f);
    qtest_writel(qts, pc + 0x110, 0);
    qtest_writel(qts, pc + 0x114, UINT32_MAX);
    g_assert_cmphex(qtest_readl(qts, pc + 0x110), ==, 0xffcfffff);
    qtest_writel(qts, pc + 0x118, UINT32_MAX);
    g_assert_cmphex(qtest_readl(qts, pc + 0x110), ==, 0);
    qtest_writel(qts, pc + 0x124, UINT32_MAX);
    g_assert_cmphex(qtest_readl(qts, pc + 0x120), ==, 0x3f);
    /* the other ports are not measured: all bits hold */
    qtest_writel(qts, GPIO + 0x110, UINT32_MAX);
    g_assert_cmphex(qtest_readl(qts, GPIO + 0x110), ==, UINT32_MAX);

    /* PC17's field: 0 and 1 pull up, 2 and 3 pull down */
    static const struct { uint32_t field; unsigned level; } pc17[] = {
        { 0, 1 }, { 1, 1 }, { 2, 0 }, { 3, 0 },
    };
    for (unsigned i = 0; i < ARRAY_SIZE(pc17); i++) {
        qtest_writel(qts, pc + 0x120, pc17[i].field << 2);
        g_assert_cmpuint(pin(qts, 2, 17), ==, pc17[i].level);
    }
    qtest_quit(qts);

    /* T20X, measured on PC9: PXPEN clear pulls down, set pulls up */
    qts = qtest_init("-machine ingenic-t20 "
                     "-global ingenic-gpio.float-pc=0x00000200");
    g_assert_cmphex(qtest_readl(qts, GPIO + 0x260), ==, 0x00010000);
    g_assert_cmpuint(pc9(qts), ==, 0);
    g_assert_cmpuint((qtest_readl(qts, GPIO + 0x200) >> 8 & 1), ==, 1);
    qtest_writel(qts, GPIO + 0x264, 1u << 9);
    g_assert_cmpuint(pc9(qts), ==, 1);
    qtest_writel(qts, GPIO + 0x268, 1u << 9);
    g_assert_cmpuint(pc9(qts), ==, 0);
    qtest_quit(qts);
}

/* T23DL PB18 and T31X PB28, measured: the float-pad levels */
static void test_pull_free(void)
{
    static const struct { const char *args; } parts[] = {
        { "-machine ingenic-t31 -global ingenic-t31.soc-variant=t31x "
          "-global ingenic-gpio.float-pb=0x10000000" },
        { "-machine ingenic-t23 -global ingenic-t31.soc-variant=t23dl "
          "-global ingenic-gpio.float-pb=0x00040000" },
    };
    static const unsigned bits[] = { 28, 18 };

    for (unsigned i = 0; i < ARRAY_SIZE(parts); i++) {
        QTestState *qts = qtest_init(parts[i].args);
        uint32_t pb = GPIO + 0x1000, b = 1u << bits[i];

        /* clear both enables: no pull reads 0 */
        qtest_writel(qts, pb + 0x118, b);
        qtest_writel(qts, pb + 0x128, b);
        g_assert_cmpuint(pin(qts, 1, bits[i]), ==, 0);
        /* up reads 1, down 0 */
        qtest_writel(qts, pb + 0x114, b);
        g_assert_cmpuint(pin(qts, 1, bits[i]), ==, 1);
        qtest_writel(qts, pb + 0x118, b);
        qtest_writel(qts, pb + 0x124, b);
        g_assert_cmpuint(pin(qts, 1, bits[i]), ==, 0);
        /* both, from down: no pull, it keeps the 0 */
        qtest_writel(qts, pb + 0x114, b);
        g_assert_cmpuint(pin(qts, 1, bits[i]), ==, 0);
        /* both, from up: it keeps the 1 */
        qtest_writel(qts, pb + 0x128, b);
        g_assert_cmpuint(pin(qts, 1, bits[i]), ==, 1);
        qtest_writel(qts, pb + 0x124, b);
        g_assert_cmpuint(pin(qts, 1, bits[i]), ==, 1);
        /* leaving both for down reads 0 again */
        qtest_writel(qts, pb + 0x118, b);
        g_assert_cmpuint(pin(qts, 1, bits[i]), ==, 0);
        qtest_quit(qts);
    }

    /* a T32LQ's pads are not measured: no pull and both read as before */
    QTestState *qts = qtest_init("-machine ingenic-t32 "
                                 "-global ingenic-gpio.float-pb=0x00040000");
    qtest_writel(qts, GPIO + 0x1118, 1u << 18);
    qtest_writel(qts, GPIO + 0x1128, 1u << 18);
    g_assert_cmpuint(pin(qts, 1, 18), ==, 1);
    qtest_writel(qts, GPIO + 0x1124, 1u << 18);
    qtest_writel(qts, GPIO + 0x1114, 1u << 18);
    g_assert_cmpuint(pin(qts, 1, 18), ==, 1);
    qtest_quit(qts);
}

int main(int argc, char **argv)
{
    static const char *const names[] = { "t10", "t31", "t32", "t41", "a1" };

    g_test_init(&argc, &argv, NULL);
    for (unsigned i = 0; i < ARRAY_SIZE(resets); i++) {
        g_autofree char *path = g_strdup_printf("ingenic-gpio/reset/%s",
                                                names[i]);

        qtest_add_data_func(path, &resets[i], test_reset);
    }
    qtest_add_func("ingenic-gpio/pads", test_pads);
    qtest_add_func("ingenic-gpio/pull/split", test_pull_split);
    qtest_add_func("ingenic-gpio/pull/field", test_pull_field);
    qtest_add_func("ingenic-gpio/pull/free", test_pull_free);
    return g_test_run();
}
