/*
 * QTest testcase for the Ingenic SD slot's card-detect GPIO
 *
 * A machine with a card drive holds its reference board's card-detect GPIO
 * low while the first slot has a card and lets it go high once the card is
 * ejected, as a socket's switch drives it, on the MSC (T10 to T31) and on
 * the SDHCI (T32, T33, T40, T41, A1). sd-cd moves the switch to another
 * pin, by number or by name, and the reference pin then stays high; none
 * leaves every pin alone, as does a machine without a card drive.
 * The SDHCI's read-only registers read as a T32LQ, T41NQ or A1N reads
 * them: its capabilities, preset values and version 4.20, with the host
 * regulator voltage stable. No pin reaches the SDHCI's own card-detect
 * input: both slots read a card, stable and the pin high, with or without
 * one, and only the card-detect test bits take it away, which cuts the bus
 * power and raises the removal status, as on a T41LQ and an A1N; power
 * written on after that holds.
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "libqtest.h"

#define GPIO            0x10010000
#define SDHCI           0x13060000

typedef struct {
    const char *machine;
    const char *soc;            /* the device with the sd-cd property */
    uint32_t stride;            /* between GPIO ports */
    int ref;                    /* the reference board's pin */
    int alt;                    /* another board's */
} SdCase;

static const SdCase cases[] = {
    { "ingenic-t10", "ingenic-t31", 0x100, 59, 43 },
    { "ingenic-t20", "ingenic-t31", 0x100, 59, 43 },
    { "ingenic-t21", "ingenic-t31", 0x1000, 52, 59 },
    { "ingenic-t23", "ingenic-t31", 0x1000, 59, 61 },
    { "ingenic-t30", "ingenic-t31", 0x1000, 59, 43 },
    { "ingenic-t31", "ingenic-t31", 0x1000, 59, 49 },
    { "ingenic-t32", "ingenic-t31", 0x1000, 60, 42 },
    { "ingenic-t33", "ingenic-t31", 0x1000, 60, 47 },
    { "ingenic-t40", "ingenic-t40", 0x1000, 70, 112 },
    { "ingenic-t41", "ingenic-t40", 0x1000, 59, 58 },
    { "ingenic-a1", "ingenic-a1", 0x1000, 75, 56 },
};

static bool pin_high(QTestState *qts, const SdCase *c, int pin)
{
    return qtest_readl(qts, GPIO + (pin / 32) * c->stride) &
           (1u << (pin % 32));
}

static char *card_file(void)
{
    char *path = NULL;
    int fd = g_file_open_tmp("ingenic-sd-XXXXXX", &path, NULL);

    g_assert(fd >= 0);
    g_assert(ftruncate(fd, 4 * 1024 * 1024) == 0);
    close(fd);
    return path;
}

/* The card is ejected and put back: @pin follows, @quiet stays high */
static void card_cycle(QTestState *qts, const SdCase *c, const char *path,
                       int pin, int quiet)
{
    g_assert_false(pin_high(qts, c, pin));
    g_assert_true(pin_high(qts, c, quiet));
    qtest_qmp_assert_success(qts, "{'execute': 'eject', 'arguments': "
                             "{'device': 'sd0', 'force': true}}");
    g_assert_true(pin_high(qts, c, pin));
    g_assert_true(pin_high(qts, c, quiet));
    qtest_qmp_assert_success(qts, "{'execute': 'blockdev-change-medium', "
                             "'arguments': {'device': 'sd0', "
                             "'filename': %s, 'format': 'raw'}}", path);
    g_assert_false(pin_high(qts, c, pin));
    g_assert_true(pin_high(qts, c, quiet));
    /* a reset does not reach the socket */
    qtest_system_reset(qts);
    g_assert_false(pin_high(qts, c, pin));
}

static void test_default(const void *data)
{
    const SdCase *c = data;
    g_autofree char *path = card_file();
    QTestState *qts = qtest_initf("-machine %s "
                                  "-drive file=%s,if=sd,format=raw",
                                  c->machine, path);

    card_cycle(qts, c, path, c->ref, c->alt);
    qtest_quit(qts);
    unlink(path);
}

static void test_override(const void *data)
{
    const SdCase *c = data;
    g_autofree char *path = card_file();
    QTestState *qts = qtest_initf("-machine %s -global %s.sd-cd=%d "
                                  "-drive file=%s,if=sd,format=raw",
                                  c->machine, c->soc, c->alt, path);

    card_cycle(qts, c, path, c->alt, c->ref);
    qtest_quit(qts);

    qts = qtest_initf("-machine %s -global %s.sd-cd=p%c%d "
                      "-drive file=%s,if=sd,format=raw",
                      c->machine, c->soc, 'a' + c->alt / 32, c->alt % 32,
                      path);
    card_cycle(qts, c, path, c->alt, c->ref);
    qtest_quit(qts);
    unlink(path);
}

static void test_none(const void *data)
{
    const SdCase *c = data;
    g_autofree char *path = card_file();
    QTestState *qts = qtest_initf("-machine %s -global %s.sd-cd=none "
                                  "-drive file=%s,if=sd,format=raw",
                                  c->machine, c->soc, path);

    g_assert_true(pin_high(qts, c, c->ref));
    qtest_quit(qts);
    unlink(path);
}

/* No card drive: no socket, with or without a pin named */
static void test_no_card(const void *data)
{
    const SdCase *c = data;
    QTestState *qts = qtest_initf("-machine %s", c->machine);

    g_assert_true(pin_high(qts, c, c->ref));
    qtest_quit(qts);
    qts = qtest_initf("-machine %s -global %s.sd-cd=%d",
                      c->machine, c->soc, c->alt);
    g_assert_true(pin_high(qts, c, c->alt));
    qtest_quit(qts);
}

static void test_sdhci_ids(const void *data)
{
    const char *machine = data;
    QTestState *qts = qtest_initf("-machine %s", machine);
    bool t32 = !strcmp(machine, "ingenic-t32");

    g_assert_cmphex(qtest_readl(qts, SDHCI + 0x40), ==,
                    t32 ? 0x276dc898 : 0x2769fa98);
    g_assert_cmphex(qtest_readl(qts, SDHCI + 0x44), ==, 0x08002077);
    g_assert_cmphex(qtest_readl(qts, SDHCI + 0x60), ==, 0x000401f4);
    g_assert_cmphex(qtest_readl(qts, SDHCI + 0x64), ==, 0x00040002);
    g_assert_cmphex(qtest_readl(qts, SDHCI + 0x68), ==, 0x00010002);
    g_assert_cmphex(qtest_readl(qts, SDHCI + 0x6c), ==, 0x00020000);
    g_assert_cmphex(qtest_readw(qts, SDHCI + 0xfe), ==, 0x0005);
    g_assert_cmphex(qtest_readl(qts, SDHCI + 0x24) & (1u << 25), ==, 1u << 25);
    qtest_quit(qts);
}

static void test_sdhci_log(const void *data)
{
    g_autofree char *path = NULL;
    g_autofree char *log = NULL;
    int fd = g_file_open_tmp("ingenic-sd-log-XXXXXX", &path, NULL);
    QTestState *qts;

    g_assert(fd >= 0);
    close(fd);
    qts = qtest_initf("-machine %s -d unimp,guest_errors -D %s",
                      (const char *)data, path);
    qtest_quit(qts);
    g_assert(g_file_get_contents(path, &log, NULL, NULL));
    g_assert_null(strstr(log, "unknown CAPAB"));
    unlink(path);
}

static void test_cd_tied(const void *data)
{
    const char *machine = data;
    QTestState *qts = qtest_initf("-machine %s", machine);

    for (int slot = 0; slot < 2; slot++) {
        uint32_t base = SDHCI + slot * 0x10000;

        g_assert_cmphex(qtest_readl(qts, base + 0x24) & 0x70000, ==, 0x70000);
        qtest_writel(qts, base + 0x34, 0xc0);
        qtest_writel(qts, base + 0x28, 0xf00);
        g_assert_cmphex(qtest_readl(qts, base + 0x28), ==, 0xf00);
        g_assert_cmphex(qtest_readl(qts, base + 0x30), ==, 0);
        /* test level 0: no card */
        qtest_writel(qts, base + 0x28, 0xf80);
        g_assert_cmphex(qtest_readl(qts, base + 0x24) & 0x70000, ==, 0x60000);
        g_assert_cmphex(qtest_readl(qts, base + 0x28), ==, 0xe80);
        g_assert_cmphex(qtest_readl(qts, base + 0x30), ==, 0x80);
        qtest_writel(qts, base + 0x30, 0xffff);
        qtest_writel(qts, base + 0x28, 0xf80);
        g_assert_cmphex(qtest_readl(qts, base + 0x28), ==, 0xf80);
        /* test level 1: a card again */
        qtest_writel(qts, base + 0x28, 0xc0);
        g_assert_cmphex(qtest_readl(qts, base + 0x24) & 0x70000, ==, 0x70000);
        g_assert_cmphex(qtest_readl(qts, base + 0x30), ==, 0x40);
        qtest_writel(qts, base + 0x30, 0xffff);
        qtest_writel(qts, base + 0x28, 0);
        g_assert_cmphex(qtest_readl(qts, base + 0x30), ==, 0);
    }
    qtest_quit(qts);
}

static uint32_t sd_cmd(QTestState *qts, unsigned cmd, uint32_t arg,
                       unsigned flags)
{
    qtest_writel(qts, SDHCI + 0x30, 0xffffffff);
    qtest_writel(qts, SDHCI + 0x08, arg);
    qtest_writew(qts, SDHCI + 0x0e, cmd << 8 | flags);
    g_assert_cmphex(qtest_readl(qts, SDHCI + 0x30) & 1, ==, 1);
    return qtest_readl(qts, SDHCI + 0x10);
}

/* Four bytes of an SDIO function's register 0, by SDMA to addr */
static void sdma_read(QTestState *qts, uint32_t addr)
{
    qtest_writel(qts, SDHCI + 0x00, addr);
    qtest_writew(qts, SDHCI + 0x04, 4);
    qtest_writew(qts, SDHCI + 0x06, 1);
    /* a read, with DMA */
    qtest_writew(qts, SDHCI + 0x0c, 0x11);
    sd_cmd(qts, 53, 1 << 28 | 1 << 26 | 4, 0x22);
    g_assert_cmphex(qtest_readl(qts, SDHCI + 0x30) & 2, ==, 2);
}

static unsigned count(const char *s, const char *sub)
{
    unsigned n = 0;

    for (s = strstr(s, sub); s; s = strstr(s + 1, sub)) {
        n++;
    }
    return n;
}

/*
 * A transfer whose buffer is in the exception vectors' page, or not in
 * RAM (what virt_to_phys() makes of a small number), is a guest error in
 * the log; it runs all the same
 */
static void test_sdhci_bad_buffer(const void *data)
{
    g_autofree char *path = NULL;
    g_autofree char *log = NULL;
    int fd = g_file_open_tmp("ingenic-sd-log-XXXXXX", &path, NULL);
    QTestState *qts;
    uint32_t r;

    g_assert(fd >= 0);
    close(fd);
    qts = qtest_initf("-machine %s -device atbm6441,bus=msc0 "
                      "-d guest_errors -D %s", (const char *)data, path);
    qtest_writeb(qts, SDHCI + 0x29, 0x0f);
    qtest_writel(qts, SDHCI + 0x34, 0xffffffff);
    qtest_writew(qts, SDHCI + 0x2c, 0x0007);
    sd_cmd(qts, 0, 0, 0);
    sd_cmd(qts, 5, 0, 0x02);
    sd_cmd(qts, 5, 0x200000, 0x02);
    r = sd_cmd(qts, 3, 0, 0x02);
    sd_cmd(qts, 7, r & 0xffff0000, 0x03);
    /* enable function 1 */
    sd_cmd(qts, 52, 1u << 31 | 0x02 << 9 | 0x02, 0x02);

    qtest_writel(qts, 0x00200000, 0x55aa55aa);
    sdma_read(qts, 0x00200000);
    g_assert_cmphex(qtest_readl(qts, 0x00200000), ==, 0);
    qtest_writel(qts, 0x4d8, 0x55aa55aa);
    sdma_read(qts, 0x4d8);
    g_assert_cmphex(qtest_readl(qts, 0x4d8), ==, 0);
    sdma_read(qts, 0x800004d8);
    qtest_quit(qts);

    g_assert(g_file_get_contents(path, &log, NULL, NULL));
    g_assert_nonnull(strstr(log, "sdhci: DMA to 0x000004d8, 4 bytes: below "
                                 "the machine's first DMA address"));
    /* not in RAM, or on a T32 the first page again: its DDR answers there */
    g_assert_nonnull(strstr(log, "sdhci: DMA to 0x800004d8, 4 bytes: "));
    g_assert_cmpuint(count(log, "sdhci: DMA"), ==, 2);
    unlink(path);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);

    for (int i = 0; i < ARRAY_SIZE(cases); i++) {
        static const struct {
            const char *name;
            GTestDataFunc fn;
        } tests[] = {
            { "card-detect", test_default },
            { "override", test_override },
            { "none", test_none },
            { "no-card", test_no_card },
        };

        for (int j = 0; j < ARRAY_SIZE(tests); j++) {
            g_autofree char *name = g_strdup_printf("ingenic-sd/%s/%s",
                                                    tests[j].name,
                                                    cases[i].machine + 8);

            qtest_add_data_func(name, &cases[i], tests[j].fn);
        }
    }
    qtest_add_data_func("ingenic-sd/sdhci-ids/t32", "ingenic-t32",
                        test_sdhci_ids);
    qtest_add_data_func("ingenic-sd/sdhci-ids/t41", "ingenic-t41",
                        test_sdhci_ids);
    qtest_add_data_func("ingenic-sd/sdhci-ids/a1", "ingenic-a1",
                        test_sdhci_ids);
    qtest_add_data_func("ingenic-sd/sdhci-log/t32", "ingenic-t32",
                        test_sdhci_log);
    qtest_add_data_func("ingenic-sd/sdhci-log/t41", "ingenic-t41",
                        test_sdhci_log);
    qtest_add_data_func("ingenic-sd/sdhci-log/a1", "ingenic-a1",
                        test_sdhci_log);
    qtest_add_data_func("ingenic-sd/cd-tied/t32", "ingenic-t32",
                        test_cd_tied);
    qtest_add_data_func("ingenic-sd/cd-tied/t41", "ingenic-t41",
                        test_cd_tied);
    qtest_add_data_func("ingenic-sd/cd-tied/a1", "ingenic-a1",
                        test_cd_tied);
    qtest_add_data_func("ingenic-sd/sdhci-bad-buffer/t32", "ingenic-t32",
                        test_sdhci_bad_buffer);
    qtest_add_data_func("ingenic-sd/sdhci-bad-buffer/t41", "ingenic-t41",
                        test_sdhci_bad_buffer);
    return g_test_run();
}
