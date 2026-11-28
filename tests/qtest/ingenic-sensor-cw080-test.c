/*
 * QTest testcase for the image sensors of the CW080 (PRJ010): the chip IDs
 * the SDK 2.1.0 drivers' detect routines read, a register that reads back
 * what was written, and the frame rate each driver's modes give from the
 * line and frame length its table writes, as the frames of the sensor
 * reach the VIC (the stamp the model draws counts them).
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "libqtest.h"

#define ISP             0x13300000
#define VIC             (ISP + 0x80000)
#define VIC_CTRL        0x010
#define VIC_MODE        0x01c
#define VIC_FMT         0x024
#define VIC_STA2        0x1e4
#define MDMA            0x300
#define CPM_CLKGR0      0x10000020
#define I2C0            0x10050000
#define TAR             0x04
#define DC              0x10
#define RAWINT          0x34
#define CTXABRT         0x54
#define ENB             0x6c
#define RXFLR           0x78
#define TXABRT          0x80

#define CMD_READ        0x100
#define CMD_STOP        0x200
#define INT_TX_ABRT     (1u << 6)
#define ABRT_7B_NOACK   1u

#define BUF             0x00400000
#define W               64
#define H               32
#define SEC_NS          1000000000LL

typedef struct Reg {
    uint16_t reg;
    uint8_t val;
} Reg;

typedef struct Sensor {
    const char *model;
    unsigned addr;
    Reg id[3];
    Reg rw;                     /* a register to write and read back */
} Sensor;

static const Sensor sensors[] = {
    { "gc8613a", 0x31, { { 0x03f0, 0x86 }, { 0x03f1, 0x13 }, { 0x03f2, 0x23 } },
      { 0x0225, 0x5a } },
    { "gc13b0", 0x4a, { { 0x03f0, 0x13 }, { 0x03f1, 0xb0 } },
      { 0x0205, 0x30 } },
    { "imx681", 0x10, { { 0x0016, 0x06 }, { 0x0017, 0x81 } },
      { 0x022b, 0x85 } },
    { "sc431hai", 0x30, { { 0x3107, 0xcd }, { 0x3108, 0x6b } },
      { 0x3e09, 0x28 } },
};

static QTestState *start(const char *model, unsigned fps)
{
    QTestState *qts = qtest_initf("-machine ingenic-t32 "
                                  "-global ingenic-t31.soc-variant=cw080sn "
                                  "-device image-sensor,mclk-gate=off,"
                                  "bus=i2c0,model=%s,fps=%u,stamp=on,"
                                  "motion=off", model, fps);

    qtest_writel(qts, CPM_CLKGR0, 0);
    return qts;
}

static void select_target(QTestState *qts, unsigned addr)
{
    qtest_writel(qts, I2C0 + ENB, 0);
    qtest_writel(qts, I2C0 + TAR, addr);
    qtest_writel(qts, I2C0 + ENB, 1);
}

static uint32_t read_reg(QTestState *qts, uint16_t reg)
{
    qtest_readl(qts, I2C0 + CTXABRT);
    qtest_writel(qts, I2C0 + DC, reg >> 8);
    qtest_writel(qts, I2C0 + DC, reg & 0xff);
    qtest_writel(qts, I2C0 + DC, CMD_READ | CMD_STOP);
    g_assert_cmpuint(qtest_readl(qts, I2C0 + RXFLR), ==, 1);
    return qtest_readl(qts, I2C0 + DC) & 0xff;
}

static void write_reg(QTestState *qts, uint16_t reg, uint8_t val)
{
    qtest_writel(qts, I2C0 + DC, reg >> 8);
    qtest_writel(qts, I2C0 + DC, reg & 0xff);
    qtest_writel(qts, I2C0 + DC, CMD_STOP | val);
}

static void write_regs(QTestState *qts, const Reg *r, unsigned n)
{
    for (unsigned i = 0; i < n; i++) {
        write_reg(qts, r[i].reg, r[i].val);
    }
}

static void test_id(const void *data)
{
    const Sensor *s = data;
    QTestState *qts = start(s->model, 30);

    select_target(qts, s->addr);
    for (unsigned i = 0; i < ARRAY_SIZE(s->id) && s->id[i].reg; i++) {
        g_assert_cmphex(read_reg(qts, s->id[i].reg), ==, s->id[i].val);
    }
    qtest_quit(qts);
}

static void test_rw(const void *data)
{
    const Sensor *s = data;
    QTestState *qts = start(s->model, 30);

    select_target(qts, s->addr);
    g_assert_cmphex(read_reg(qts, s->rw.reg), !=, s->rw.val);
    write_reg(qts, s->rw.reg, s->rw.val);
    g_assert_cmphex(read_reg(qts, s->rw.reg), ==, s->rw.val);
    qtest_quit(qts);
}

/* Nothing answers at the other drivers' addresses */
static void test_noack(const void *data)
{
    const Sensor *s = data;
    QTestState *qts = start(s->model, 30);

    select_target(qts, s->addr == 0x30 ? 0x31 : 0x30);
    qtest_readl(qts, I2C0 + CTXABRT);
    qtest_writel(qts, I2C0 + DC, 0x03);
    qtest_writel(qts, I2C0 + DC, 0xf0);
    qtest_writel(qts, I2C0 + DC, CMD_READ | CMD_STOP);
    g_assert_cmphex(qtest_readl(qts, I2C0 + RAWINT) & INT_TX_ABRT, ==,
                    INT_TX_ABRT);
    g_assert_cmphex(qtest_readl(qts, I2C0 + TXABRT) & ABRT_7B_NOACK, ==,
                    ABRT_7B_NOACK);
    qtest_quit(qts);
}

static uint16_t raw_at(QTestState *qts, uint32_t x)
{
    return qtest_readw(qts, BUF + x * 2);
}

/*
 * The number of the frame the VIC takes next: the stamp's 24 bits, cells 4
 * to 27 high first, on a sample the raw frame has set or clear
 */
static uint32_t next_frame(QTestState *qts)
{
    uint32_t n = 0;

    qtest_writel(qts, VIC + MDMA + 0x08, 1);
    qtest_writel(qts, VIC + MDMA + 0x18, BUF);
    qtest_writel(qts, VIC + MDMA, 0x80010020);
    qtest_clock_step(qts, SEC_NS / 10);
    g_assert_cmphex(qtest_readl(qts, VIC + MDMA + 0x80), ==, BUF);
    for (unsigned c = 4; c < 28; c++) {
        n = n << 1 | (raw_at(qts, 2 * c) ? 1 : 0);
    }
    return n;
}

typedef struct Mode {
    const char *name;
    const char *model;
    unsigned addr, fps;
    Reg r[10];                  /* what the mode's table writes that matters */
} Mode;

/*
 * Each driver's modes, the registers its init tables write for the clock,
 * the line length and the frame length, and the frame rate they give
 */
static const Mode modes[] = {
    { "gc8613a-4k20", "gc8613a", 0x31, 20,
      { { 0x0114, 0x01 }, { 0x0342, 0x04 }, { 0x0343, 0xb0 },
        { 0x0340, 0x08 }, { 0x0341, 0xca }, { 0x0100, 0x09 } } },
    { "gc8613a-4k30", "gc8613a", 0x31, 30,
      { { 0x0114, 0x01 }, { 0x0342, 0x03 }, { 0x0343, 0x20 },
        { 0x0340, 0x08 }, { 0x0341, 0xca }, { 0x0100, 0x09 } } },
    { "gc8613a-4k15", "gc8613a", 0x31, 15,
      { { 0x0114, 0x01 }, { 0x0342, 0x03 }, { 0x0343, 0x20 },
        { 0x0340, 0x11 }, { 0x0341, 0x94 }, { 0x0100, 0x09 } } },
    { "gc8613a-4k30-4lane", "gc8613a", 0x31, 30,
      { { 0x0114, 0x03 }, { 0x0342, 0x02 }, { 0x0343, 0x78 },
        { 0x0340, 0x12 }, { 0x0341, 0x14 }, { 0x0100, 0x09 } } },
    { "gc13b0-3840x2880", "gc13b0", 0x4a, 15,
      { { 0x0342, 0x0e }, { 0x0343, 0x00 }, { 0x0340, 0x06 },
        { 0x0341, 0x86 }, { 0x0100, 0x01 } } },
    { "gc13b0-1920x1080", "gc13b0", 0x4a, 30,
      { { 0x0342, 0x05 }, { 0x0343, 0xa0 }, { 0x0340, 0x06 },
        { 0x0341, 0x3c }, { 0x0100, 0x01 } } },
    { "imx681-3840x2160", "imx681", 0x10, 30,
      { { 0x0342, 0x2a }, { 0x0343, 0x15 }, { 0x033e, 0x08 },
        { 0x033f, 0xb3 }, { 0x0100, 0x01 } } },
    { "imx681-1920x1080-60", "imx681", 0x10, 60,
      { { 0x0342, 0x26 }, { 0x0343, 0x06 }, { 0x033e, 0x04 },
        { 0x033f, 0xc0 }, { 0x0100, 0x01 } } },
    { "sc431hai-2560x1440", "sc431hai", 0x30, 25,
      { { 0x36e9, 0x53 }, { 0x36ea, 0x23 }, { 0x36eb, 0x0d },
        { 0x36ec, 0x55 }, { 0x36ed, 0x18 }, { 0x320c, 0x05 },
        { 0x320d, 0x78 }, { 0x320e, 0x07 }, { 0x320f, 0x08 },
        { 0x0100, 0x01 } } },
    { "sc431hai-1280x720", "sc431hai", 0x30, 20,
      { { 0x36e9, 0x53 }, { 0x36ea, 0x23 }, { 0x36eb, 0x0c },
        { 0x36ec, 0x55 }, { 0x36ed, 0x18 }, { 0x320c, 0x05 },
        { 0x320d, 0xdc }, { 0x320e, 0x10 }, { 0x320f, 0x68 },
        { 0x0100, 0x01 } } },
};

/* the frames the VIC counts in two seconds, as its raw capture sees them */
static uint32_t frames_in_two_seconds(const Mode *m, const Reg *extra,
                                      unsigned n_extra)
{
    QTestState *qts = start(m->model, 200);
    uint32_t frames;

    qtest_writel(qts, 0x10054000 + 0x0c, 1);        /* DPHY_RSTZ */
    qtest_writel(qts, 0x10054000 + 0x10, 1);        /* CSI2_RESETN */
    qtest_writel(qts, 0x10023000 + 0x0c, 1);
    qtest_writel(qts, 0x10023000 + 0x10, 1);
    qtest_writel(qts, VIC + VIC_MODE, 2);           /* MIPI */
    qtest_writel(qts, VIC + VIC_FMT, 1);            /* RAW10 */
    qtest_writel(qts, VIC + MDMA + 0x04, W << 16 | H);
    qtest_writel(qts, VIC + MDMA + 0x10, W * 2);
    select_target(qts, m->addr);
    write_regs(qts, m->r, ARRAY_SIZE(m->r));
    if (extra) {
        write_regs(qts, extra, n_extra);
    }
    qtest_writel(qts, VIC + VIC_CTRL, 1);
    qtest_clock_step(qts, 2 * SEC_NS);
    frames = next_frame(qts);
    qtest_quit(qts);
    return frames;
}

static void test_mode(const void *data)
{
    const Mode *m = data;
    uint32_t n = frames_in_two_seconds(m, NULL, 0);

    /* frame 1 at the first period, read within the tenth second after two */
    g_test_message("%s: frame %u", m->name, n);
    g_assert_cmpuint(n, >=, 2 * m->fps);
    g_assert_cmpuint(n, <=, 2 * m->fps + m->fps / 10 + 2);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    for (unsigned i = 0; i < ARRAY_SIZE(sensors); i++) {
        g_autofree char *id = g_strdup_printf("ingenic-sensor-cw080/%s-id",
                                              sensors[i].model);
        g_autofree char *rw = g_strdup_printf("ingenic-sensor-cw080/%s-rw",
                                              sensors[i].model);
        g_autofree char *noack = g_strdup_printf(
            "ingenic-sensor-cw080/%s-noack", sensors[i].model);

        qtest_add_data_func(id, &sensors[i], test_id);
        qtest_add_data_func(rw, &sensors[i], test_rw);
        qtest_add_data_func(noack, &sensors[i], test_noack);
    }
    for (unsigned i = 0; i < ARRAY_SIZE(modes); i++) {
        g_autofree char *name = g_strdup_printf("ingenic-sensor-cw080/%s",
                                                modes[i].name);

        qtest_add_data_func(name, &modes[i], test_mode);
    }
    return g_test_run();
}
