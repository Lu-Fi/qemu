/*
 * QTest testcase for the HERA's reconstruction position read-back
 *
 * The T33's libimp gives the reconstruction address of an intra picture
 * itself. After every picture it reads 0x10168 and 0x1016c and lists what
 * it read as the next P picture's reconstruction and, a picture later, as
 * its reference. An I and a P picture are coded three times: with no
 * addresses (the model keeps the reference itself), with the addresses a
 * libimp would list from the read-back, and the same in a ring that the P
 * picture's reconstruction wraps in. The positions are where the model's
 * rows ended, and the P picture's bytes are the same all three times. A
 * T32LQ reads 0 at both after each picture, its libimp listing every
 * address itself: on a T32 they stay 0.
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
#define BS              0x00880000
#define REC_Y           0x00900000
#define REC_C           0x00980000
#define HL_VLD          (1u << 31)
#define HL_TERM         (1u << 30)

#define ODMA_CTRL       0x10004
#define ODMA_RECON_Y    0x10008
#define ODMA_RECON_C    0x1000c
#define ODMA_RING       0x10030
#define ODMA_POS_Y      0x10168
#define ODMA_POS_C      0x1016c
#define JRFD_CTRL       0x28004
#define JRFD_REF_Y      0x28014
#define JRFD_REF_C      0x28018
#define JRFD_RING       0x28020
#define BUF_SHARE       (1u << 31)
#define POS_EN          (1u << 30)

#define Y_SIZE          (WIDTH * ROWS)
#define C_SIZE          (WIDTH * ROWS / 2)
/* a ring of a picture and a half: the second picture wraps in it */
#define Y_RING          (Y_SIZE * 3 / 2)
#define C_RING          (C_SIZE * 3 / 2)

typedef struct Pair {
    uint32_t reg, val;
} Pair;

static void fill(uint8_t *y, uint8_t *cc, int step)
{
    for (int r = 0; r < ROWS; r++) {
        for (int x = 0; x < WIDTH; x++) {
            y[r * WIDTH + x] = 40 + (x / 16 * 7 + r / 16 * 13) % 160 +
                               (x >= 64 && x < 128 ? step : 0);
        }
    }
    for (int i = 0; i < C_SIZE; i++) {
        cc[i] = 128 + (i % WIDTH / 32) * (i & 1 ? 3 : -3);
    }
}

static uint32_t job(QTestState *qts, bool intra, int step,
                    const Pair *more, unsigned n_more, uint8_t *out)
{
    uint8_t y[Y_SIZE], cc[C_SIZE];
    uint32_t pairs[64], n = 0, len;
    const Pair regs[] = {
        { 0x2000c, SRC_Y }, { 0x20010, SRC_C },
        { 0x20014, WIDTH | WIDTH << 16 },
        { 0x68004, WIDTH << 16 | ROWS },
        { 0x68000, (intra ? 2 : 1) << 2 | 1 << 4 | 2 << 18 },
        { 0x60004, 28 << 1 }, { 0x20004, 1 },
    };

    g_assert_cmpuint(n_more + ARRAY_SIZE(regs), <=, ARRAY_SIZE(pairs) / 2);
    fill(y, cc, step);
    qtest_memwrite(qts, SRC_Y, y, Y_SIZE);
    qtest_memwrite(qts, SRC_C, cc, C_SIZE);
    for (unsigned i = 0; i < n_more; i++) {
        pairs[n++] = cpu_to_le32(more[i].val);
        pairs[n++] = cpu_to_le32(HL_VLD | more[i].reg);
    }
    for (unsigned i = 0; i < ARRAY_SIZE(regs); i++) {
        pairs[n++] = cpu_to_le32(regs[i].val);
        pairs[n++] = cpu_to_le32(HL_VLD | (i == ARRAY_SIZE(regs) - 1 ?
                                           HL_TERM : 0) | regs[i].reg);
    }
    qtest_memwrite(qts, LIST, pairs, n * 4);
    qtest_writel(qts, HERA + 0x2c, 0x7ff);
    qtest_writel(qts, HERA + 0x90008, BS);
    qtest_writel(qts, HERA + 0x90068, LIST);
    qtest_writel(qts, HERA + 0x8, 1);
    for (int i = 0; i < 20000 && !(qtest_readl(qts, HERA + 0x2c) & 1); i++) {
        g_usleep(500);
    }
    g_assert_cmphex(qtest_readl(qts, HERA + 0x2c) & 1, ==, 1);
    len = qtest_readl(qts, HERA + 0x44);
    g_assert_cmpuint(len, >, 0);
    g_assert_cmpuint(len, <, 0x20000);
    qtest_memread(qts, BS, out, len);
    qtest_writel(qts, HERA + 0x30, 0x7ff);
    return len;
}

/* An I and a P picture; the P picture's bytes */
static uint32_t pictures(bool listed, bool ring, uint8_t *out)
{
    QTestState *qts = qtest_init("-machine ingenic-t33");
    const uint32_t share = ring ? BUF_SHARE : 0;
    const uint32_t y_len = ring ? Y_RING : 0, c_len = ring ? C_RING : 0;
    const Pair rings[] = {
        { ODMA_CTRL, share | POS_EN }, { JRFD_CTRL, share },
        { ODMA_RING, REC_Y }, { ODMA_RING + 4, REC_C },
        { ODMA_RING + 8, REC_Y + y_len }, { ODMA_RING + 12, REC_C + c_len },
        { JRFD_RING, REC_Y }, { JRFD_RING + 4, REC_C },
        { JRFD_RING + 8, REC_Y + y_len }, { JRFD_RING + 12, REC_C + c_len },
    };
    Pair more[ARRAY_SIZE(rings) + 4];
    uint32_t pos_y, pos_c, len;
    unsigned n = 0;

    g_assert_cmphex(qtest_readl(qts, HERA + ODMA_POS_Y), ==, 0);
    g_assert_cmphex(qtest_readl(qts, HERA + ODMA_POS_C), ==, 0);
    if (!listed) {
        job(qts, true, 0, NULL, 0, out);
        /* a picture the model keeps moves nothing */
        g_assert_cmphex(qtest_readl(qts, HERA + ODMA_POS_Y), ==, 0);
        g_assert_cmphex(qtest_readl(qts, HERA + ODMA_POS_C), ==, 0);
        len = job(qts, false, 9, NULL, 0, out);
        qtest_quit(qts);
        return len;
    }

    memcpy(more, rings, sizeof(rings));
    n = ARRAY_SIZE(rings);
    more[n++] = (Pair) { ODMA_RECON_Y, REC_Y };
    more[n++] = (Pair) { ODMA_RECON_C, REC_C };
    job(qts, true, 0, more, n, out);
    pos_y = qtest_readl(qts, HERA + ODMA_POS_Y);
    pos_c = qtest_readl(qts, HERA + ODMA_POS_C);
    g_assert_cmphex(pos_y, ==, REC_Y + Y_SIZE);
    g_assert_cmphex(pos_c, ==, REC_C + C_SIZE);
    /* read only */
    qtest_writel(qts, HERA + ODMA_POS_Y, 0x12345678);
    qtest_writel(qts, HERA + ODMA_POS_C, 0x12345678);
    g_assert_cmphex(qtest_readl(qts, HERA + ODMA_POS_Y), ==, pos_y);
    g_assert_cmphex(qtest_readl(qts, HERA + ODMA_POS_C), ==, pos_c);

    n = ARRAY_SIZE(rings);
    more[n++] = (Pair) { ODMA_RECON_Y, pos_y };
    more[n++] = (Pair) { ODMA_RECON_C, pos_c };
    more[n++] = (Pair) { JRFD_REF_Y, REC_Y };
    more[n++] = (Pair) { JRFD_REF_C, REC_C };
    len = job(qts, false, 9, more, n, out);
    if (ring) {
        g_assert_cmphex(qtest_readl(qts, HERA + ODMA_POS_Y), ==,
                        REC_Y + Y_SIZE / 2);
        g_assert_cmphex(qtest_readl(qts, HERA + ODMA_POS_C), ==,
                        REC_C + C_SIZE / 2);
    } else {
        g_assert_cmphex(qtest_readl(qts, HERA + ODMA_POS_Y), ==,
                        REC_Y + 2 * Y_SIZE);
        g_assert_cmphex(qtest_readl(qts, HERA + ODMA_POS_C), ==,
                        REC_C + 2 * C_SIZE);
    }
    qtest_quit(qts);
    return len;
}

static void test_odma_pos(gconstpointer data)
{
    bool ring = GPOINTER_TO_INT(data);
    g_autofree uint8_t *kept = g_malloc(0x20000);
    g_autofree uint8_t *listed = g_malloc(0x20000);
    uint32_t kept_len = pictures(false, false, kept);
    uint32_t listed_len = pictures(true, ring, listed);

    g_test_message("P: %u bytes kept, %u listed", kept_len, listed_len);
    g_assert_cmpuint(listed_len, ==, kept_len);
    g_assert_cmpmem(listed, listed_len, kept, kept_len);
}

/*
 * A P picture's position moves with bit 30 of the list's 0x10004 set and
 * stays 0 with it clear, on a T33 and on a T32
 */
static void test_odma_gate(gconstpointer data)
{
    const char *machine = data;
    g_autofree uint8_t *out = g_malloc(0x20000);

    for (int en = 0; en < 2; en++) {
        QTestState *qts = qtest_init(machine);
        const Pair more[] = {
            { ODMA_CTRL, en ? POS_EN : 0 },
            { ODMA_RECON_Y, REC_Y }, { ODMA_RECON_C, REC_C },
        };
        const Pair pmore[] = {
            { ODMA_CTRL, en ? POS_EN : 0 },
            { ODMA_RECON_Y, REC_Y + Y_SIZE },
            { ODMA_RECON_C, REC_C + C_SIZE },
            { JRFD_REF_Y, REC_Y }, { JRFD_REF_C, REC_C },
        };

        job(qts, true, 0, more, ARRAY_SIZE(more), out);
        g_assert_cmphex(qtest_readl(qts, HERA + ODMA_POS_Y), ==,
                        en ? REC_Y + Y_SIZE : 0);
        job(qts, false, 9, pmore, ARRAY_SIZE(pmore), out);
        g_assert_cmphex(qtest_readl(qts, HERA + ODMA_POS_Y), ==,
                        en ? REC_Y + 2 * Y_SIZE : 0);
        g_assert_cmphex(qtest_readl(qts, HERA + ODMA_POS_C), ==,
                        en ? REC_C + 2 * C_SIZE : 0);
        qtest_quit(qts);
    }
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    qtest_add_data_func("ingenic/hera-odma/gate-t33",
                        "-machine ingenic-t33", test_odma_gate);
    qtest_add_data_func("ingenic/hera-odma/gate-t32",
                        "-machine ingenic-t32", test_odma_gate);
    qtest_add_data_func("ingenic/hera-odma/plain", GINT_TO_POINTER(0),
                        test_odma_pos);
    qtest_add_data_func("ingenic/hera-odma/ring", GINT_TO_POINTER(1),
                        test_odma_pos);
    return g_test_run();
}
