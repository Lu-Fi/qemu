/*
 * QTest testcase for the FCSR and FIR of the Ingenic XBurst1 cores
 *
 * As measured on a T31X, with T21N and T32LQ agreeing: FCSR resets to 0
 * and bits 18, 19 and 20 (NAN2008, ABS2008, MAC2008) are all writable,
 * though the NaNs stay legacy. FIR reads 0x00b70000. A 7.4 kernel probes
 * the bits, and with NAN2008 stuck set it refuses a legacy-NaN userspace.
 *
 * A program run under TCG reads both after reset, then writes each bit and
 * all three, and clears them again.
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "libqtest.h"

#define PROG_LOAD       0x80010000
#define PROG_OUT        0x00200000
#define PROG_DONE       0x00201000

enum { ZERO = 0, T0 = 8, T1, T2 };

static uint32_t lui(int rt, uint16_t imm)
{
    return 0x3c000000 | rt << 16 | imm;
}

static uint32_t ori(int rt, int rs, uint16_t imm)
{
    return 0x34000000 | rs << 21 | rt << 16 | imm;
}

static uint32_t sw(int rt, int base, uint16_t off)
{
    return 0xac000000 | base << 21 | rt << 16 | off;
}

static uint32_t mtc0(int rt, int rd)
{
    return 0x40800000 | rt << 16 | rd << 11;
}

static uint32_t cfc1(int rt, int fs)
{
    return 0x44400000 | rt << 16 | fs << 11;
}

static uint32_t ctc1(int rt, int fs)
{
    return 0x44c00000 | rt << 16 | fs << 11;
}

#define EHB     0x000000c0

static const uint32_t writes[] = {
    0x00040000, 0x00080000, 0x00100000, 0x001c0000, 0x00180000, 0,
};

static char *image(void)
{
    size_t size = 4096;
    g_autofree uint8_t *img = g_malloc0(64 + size);
    uint8_t *code = img + 64;
    unsigned k = 0, n = 0, i;
    char *path;
    int fd = g_file_open_tmp("ingenic-fcsr-prog-XXXXXX", &path, NULL);

#define I(x) stl_le_p(&code[4 * k++], (x))
    I(lui(T1, 0x8020));
    /* Status: CU0 and CU1 */
    I(lui(T0, 0x3000));
    I(mtc0(T0, 12));
    I(EHB);
    I(cfc1(T0, 0));
    I(sw(T0, T1, 4 * n++));
    I(cfc1(T0, 31));
    I(sw(T0, T1, 4 * n++));
    for (i = 0; i < ARRAY_SIZE(writes); i++) {
        I(lui(T0, writes[i] >> 16));
        I(ori(T0, T0, writes[i] & 0xffff));
        I(ctc1(T0, 31));
        I(cfc1(T2, 31));
        I(sw(T2, T1, 4 * n++));
    }
    I(ori(T2, ZERO, 0x600d));
    I(sw(T2, T1, 0x1000));
    I(0x1000ffff);                      /* b . */
    I(0);
#undef I
    g_assert(4 * k <= size);

    stl_be_p(img, 0x27051956);
    stl_be_p(img + 12, size);
    stl_be_p(img + 16, PROG_LOAD);
    stl_be_p(img + 20, PROG_LOAD);
    img[28] = 5;                        /* Linux */
    img[29] = 5;                        /* MIPS */
    img[30] = 2;                        /* kernel */
    g_assert(write(fd, img, 64 + size) == 64 + size);
    close(fd);
    return path;
}

static void test_fcsr(const void *data)
{
    const char *machine = data;
    g_autofree char *img = image();
    QTestState *qts = qtest_initf("-machine %s -m 128 -kernel %s -accel tcg",
                                  machine, img);
    int i;

    for (i = 0; i < 1000 && qtest_readl(qts, PROG_DONE) != 0x600d; i++) {
        g_usleep(10 * 1000);
    }
    g_assert_cmphex(qtest_readl(qts, PROG_DONE), ==, 0x600d);
    g_assert_cmphex(qtest_readl(qts, PROG_OUT), ==, 0x00b70000);
    g_assert_cmphex(qtest_readl(qts, PROG_OUT + 4), ==, 0);
    for (i = 0; i < ARRAY_SIZE(writes); i++) {
        uint32_t want = writes[i] & 0x001c0000;

        g_assert_cmphex(qtest_readl(qts, PROG_OUT + 8 + 4 * i) & 0x001c0000,
                        ==, want);
    }
    qtest_quit(qts);
    unlink(img);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    qtest_add_data_func("ingenic-fcsr/t30", "ingenic-t30", test_fcsr);
    qtest_add_data_func("ingenic-fcsr/t31", "ingenic-t31", test_fcsr);
    return g_test_run();
}
