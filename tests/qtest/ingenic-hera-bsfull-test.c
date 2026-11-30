/*
 * QTest testcase for the HERA's multi-section stream output
 *
 * With multi-section on (0x9005c) the stream goes out in halves of 0x90064
 * KiB, alternately at 0x90008 and 0x9001c, the core holding BSFULL at each
 * stop until 0x90060 takes 1. A T33L's length at a stop (0x44) already
 * counts the first bytes of the next half, which are written there: 256033
 * at the first stop of a 1080p picture in halves of 256000 bytes. A picture
 * of noise is coded whole, then in halves of 1 KiB with the stops the
 * model's default 33 bytes past each half, and with bsfull-overshoot=0 at
 * the halves' ends: the lengths at the stops, the bytes already in the next
 * half, and the same stream put together from the halves.
 *
 * Copyright (C) 2026 Lu-Fi <lutz@fiebach.de>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "libqtest.h"

#define HERA            0x13200000
#define WIDTH           192
#define ROWS            128
#define SRC_Y           0x00800000
#define SRC_C           0x00820000
#define LIST            0x00860000
#define BS0             0x00880000
#define BS1             0x008c0000
#define HL_VLD          (1u << 31)
#define HL_TERM         (1u << 30)

#define INTR_STAT       0x2c
#define INTR_CLR        0x30
#define  INTR_ENDF      1
#define  INTR_BSFULL    2
#define BSLEN           0x44
#define HALF            1024
#define MAX_LEN         0x20000

static void start(QTestState *qts, bool sections)
{
    uint8_t y[WIDTH * ROWS], cc[WIDTH * ROWS / 2];
    uint32_t pairs[16], n = 0, seed = 1;
    const struct {
        uint32_t reg, val;
    } regs[] = {
        { 0x2000c, SRC_Y }, { 0x20010, SRC_C },
        { 0x20014, WIDTH | WIDTH << 16 },
        { 0x68004, WIDTH << 16 | ROWS },
        { 0x68000, 2 << 2 | 1 << 4 | 2 << 18 },
        { 0x60004, 20 << 1 }, { 0x20004, 1 },
    };

    for (int i = 0; i < sizeof(y); i++) {
        seed = seed * 1103515245 + 12345;
        y[i] = seed >> 16;
    }
    memset(cc, 128, sizeof(cc));
    qtest_memwrite(qts, SRC_Y, y, sizeof(y));
    qtest_memwrite(qts, SRC_C, cc, sizeof(cc));
    for (int i = 0; i < ARRAY_SIZE(regs); i++) {
        pairs[n++] = cpu_to_le32(regs[i].val);
        pairs[n++] = cpu_to_le32(HL_VLD | (i == ARRAY_SIZE(regs) - 1 ?
                                           HL_TERM : 0) | regs[i].reg);
    }
    qtest_memwrite(qts, LIST, pairs, n * 4);
    qtest_writel(qts, HERA + 0x90008, BS0);
    qtest_writel(qts, HERA + 0x9001c, BS1);
    qtest_writel(qts, HERA + 0x90064, sections ? HALF / 1024 : 0);
    qtest_writel(qts, HERA + 0x9005c, sections);
    qtest_writel(qts, HERA + 0x90068, LIST);
    qtest_writel(qts, HERA + 0x8, 1);
}

static uint32_t wait_stop(QTestState *qts)
{
    uint32_t sta = 0;

    for (int i = 0; i < 20000; i++) {
        sta = qtest_readl(qts, HERA + INTR_STAT) & (INTR_ENDF | INTR_BSFULL);
        if (sta) {
            break;
        }
        g_usleep(500);
    }
    g_assert_cmphex(sta, !=, 0);
    return sta;
}

/* The picture's stream, whole */
static uint32_t whole(uint8_t *out)
{
    QTestState *qts = qtest_init("-machine ingenic-t32");
    uint32_t len;

    start(qts, false);
    g_assert_cmphex(wait_stop(qts), ==, INTR_ENDF);
    len = qtest_readl(qts, HERA + BSLEN);
    g_assert_cmpuint(len, >, 4 * HALF);
    g_assert_cmpuint(len, <, MAX_LEN);
    qtest_memread(qts, BS0, out, len);
    qtest_quit(qts);
    return len;
}

static void test_bsfull(gconstpointer data)
{
    const unsigned over = GPOINTER_TO_UINT(data);
    g_autofree uint8_t *want = g_malloc(MAX_LEN);
    g_autofree uint8_t *got = g_malloc0(MAX_LEN);
    const uint32_t want_len = whole(want);
    QTestState *qts = qtest_initf("-machine ingenic-t32%s", over ? "" :
                                  " -global ingenic-hera.bsfull-overshoot=0");
    uint32_t len, stops = 0;
    uint8_t next[64];

    g_assert_cmpuint(over, <=, sizeof(next));
    start(qts, true);
    while (wait_stop(qts) == INTR_BSFULL) {
        const uint32_t done = stops * HALF;

        stops++;
        /* the length at a stop: this half and the first of the next */
        len = qtest_readl(qts, HERA + BSLEN);
        g_assert_cmpuint(len, ==, stops * HALF + over);
        g_assert_cmpuint(len, <, want_len);
        /* which are there already */
        qtest_memread(qts, stops & 1 ? BS1 : BS0, next, over);
        g_assert_cmpmem(next, over, want + stops * HALF, over);
        /* one full half a stop, as libimp takes them */
        qtest_memread(qts, stops & 1 ? BS0 : BS1, got + done, HALF);
        qtest_writel(qts, HERA + INTR_CLR, INTR_BSFULL);
        qtest_writel(qts, HERA + 0x90060, 1);
    }
    len = qtest_readl(qts, HERA + BSLEN);
    g_assert_cmpuint(len, ==, want_len);
    /* a stop for every half the stream runs more than the overshoot past */
    g_assert_cmpuint(stops, ==, (want_len - over - 1) / HALF);
    /* the rest: byte p in half p / HALF at p % HALF */
    for (uint32_t p = stops * HALF; p < len; ) {
        uint32_t n = MIN(len - p, HALF - p % HALF);

        qtest_memread(qts, (p / HALF & 1 ? BS1 : BS0) + p % HALF, got + p, n);
        p += n;
    }
    g_assert_cmpmem(got, len, want, want_len);
    qtest_quit(qts);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    qtest_add_data_func("ingenic/hera-bsfull/overshoot", GUINT_TO_POINTER(33),
                        test_bsfull);
    qtest_add_data_func("ingenic/hera-bsfull/exact", GUINT_TO_POINTER(0),
                        test_bsfull);
    return g_test_run();
}
