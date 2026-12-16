/*
 * QTest testcase for how the T23's and T32's RISC-V cores start and talk to
 * the host
 *
 * A real core, in a qemu-system-riscv32 linked to the SoC, runs a program
 * at the reset address: a T23N drops the low byte of CRER and adds 0x80
 * (given 0x01560080 it ran the stub at 0x01560080, not the one at
 * 0x01560100; a vendor image's CRER of 0x03ece000 starts its reset code at
 * 0x03ece080); a T32's is CRER+0x80. The core's word to the host (0x0c)
 * is INTC source 4 on both. A T23N reads CCSR 0x39 with its core asleep in
 * wfi (bits 0 and 5 as written, 4 running, 3 asleep; bit 2 stayed clear
 * there, 0.5 s after it started and at its stop); spinning, the model reads
 * it without bit 3.
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "libqtest.h"

#define CCU         0x12220000
#define CCSR        0x00
#define CRER        0x04
#define FROM_HOST   0x08
#define TO_HOST     0x0c
#define HOLD        0xf0
#define INTC_ISR    0x10001000
#define FW          0x00100000

static const uint32_t program[] = {
    0x122202b7,         /* lui  t0, 0x12220 */
    0xcafe0337,         /* lui  t1, 0xcafe0 */
    0x00130313,         /* addi t1, t1, 1 */
    0x0062a623,         /* sw   t1, 12(t0): the word to the host */
    0x0082a383,         /* spin: lw t2, 8(t0): the host's word */
    0xfe038ee3,         /* beqz t2, spin */
    0x10500073,         /* park: wfi */
    0xffdff06f,         /* j    park */
};

static const uint32_t stray[] = {
    0x122202b7,         /* lui  t0, 0x12220 */
    0xdead0337,         /* lui  t1, 0xdead0 */
    0x00230313,         /* addi t1, t1, 2 */
    0x0062a623,         /* sw   t1, 12(t0) */
    0x0000006f,         /* j    . */
};

static uint32_t rd(QTestState *qts, uint32_t off)
{
    return qtest_readl(qts, CCU + off);
}

static bool wait_for(QTestState *qts, uint32_t off, uint32_t mask,
                     uint32_t val)
{
    for (int i = 0; i < 3000; i++) {
        if ((rd(qts, off) & mask) == val) {
            return true;
        }
        g_usleep(10 * 1000);
    }
    return false;
}

static void run(const char *soc_machine, const char *core_machine,
                bool t23, uint32_t crer)
{
    g_autofree char *bin_dir = g_path_get_dirname(getenv("QTEST_QEMU_BINARY"));
    g_autofree char *rv = g_build_filename(bin_dir, "qemu-system-riscv32",
                                           NULL);
    g_autofree char *dir = NULL;
    g_autofree char *sock = NULL;
    g_autofree char *args = NULL;
    QTestState *soc, *core;

    if (!g_file_test(rv, G_FILE_TEST_IS_EXECUTABLE)) {
        g_test_skip("no qemu-system-riscv32 to link the core");
        return;
    }
    dir = g_dir_make_tmp("ingenic-riscv-start-XXXXXX", NULL);
    sock = g_build_filename(dir, "rv.sock", NULL);
    soc = qtest_initf("-machine %s,memory-backend=ddr -m 128M "
                      "-object memory-backend-shm,id=ddr,size=128M "
                      "-chardev socket,id=rv,path=%s,server=on,wait=off "
                      "-global ingenic-riscv.chardev=rv", soc_machine, sock);

    /* the program at the reset address, strays where another start lands */
    qtest_memwrite(soc, FW, stray, sizeof(stray));
    qtest_memwrite(soc, FW + 0x80, program, sizeof(program));
    qtest_memwrite(soc, FW + 0x100, stray, sizeof(stray));
    qtest_writel(soc, CCU + HOLD, 0x80000000);
    qtest_writel(soc, CCU + CCSR, 0x23);
    qtest_writel(soc, CCU + CRER, crer);
    qtest_writel(soc, CCU + FROM_HOST, 0);
    qtest_writel(soc, CCU + TO_HOST, 0);
    if (t23) {
        g_assert_cmphex(rd(soc, CCSR), ==, 0x21);
    }

    setenv("QTEST_QEMU_BINARY_RV", rv, true);
    args = g_strdup_printf("-machine %s,socket=%s -accel tcg", core_machine,
                           sock);
    core = qtest_init_ext("QTEST_QEMU_BINARY_RV", args, NULL, true);
    qtest_writel(soc, CCU + HOLD, 0);

    /* it started at the reset address; its word is INTC source 4 */
    g_assert_true(wait_for(soc, TO_HOST, ~0u, 0xcafe0001));
    g_assert_cmphex(qtest_readl(soc, INTC_ISR) >> 4 & 1, ==, 1);
    qtest_writel(soc, CCU + TO_HOST, 0);
    g_assert_cmphex(qtest_readl(soc, INTC_ISR) >> 4 & 1, ==, 0);

    if (t23) {
        /* spinning on the host's word: running, not asleep */
        g_assert_cmphex(rd(soc, CCSR), ==, 0x31);
        /* the word lets it on to its wfi: asleep */
        qtest_writel(soc, CCU + FROM_HOST, 0x100);
        g_assert_true(wait_for(soc, CCSR, 0x38, 0x38));
        g_assert_cmphex(rd(soc, CCSR), ==, 0x39);
        /* held, it is neither */
        qtest_writel(soc, CCU + HOLD, 0x80000000);
        g_assert_cmphex(rd(soc, CCSR), ==, 0x21);
    }

    qtest_quit(core);
    qtest_quit(soc);
    unlink(sock);
    rmdir(dir);
}

static void test_t23(void)
{
    run("ingenic-t23", "ingenic-t23-riscv", true, FW + 0x80);
}

static void test_t23_vendor(void)
{
    run("ingenic-t23", "ingenic-t23-riscv", true, FW);
}

static void test_t32(void)
{
    run("ingenic-t32", "ingenic-t32-riscv", false, FW);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);

    qtest_add_func("ingenic-riscv-start/t23", test_t23);
    qtest_add_func("ingenic-riscv-start/t23/vendor", test_t23_vendor);
    qtest_add_func("ingenic-riscv-start/t32", test_t32);
    return g_test_run();
}
