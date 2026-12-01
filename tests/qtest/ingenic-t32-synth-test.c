/*
 * QTest: a synthetic op_run on the real linked T32 TNPU core.
 *
 * The existing ingenic-tnna tests puppeteer the TNNA from the core qtest with
 * the CPU halted. This exercises the path they cannot: a qtest-controlled
 * ingenic-t32 SoC programs the TNPU clock and drops a small hand-written RV32
 * program at the core boot address, then releases a REAL-mode linked
 * qemu-system-riscv32 -M ingenic-tnpu core. The core itself runs the program,
 * which drives the TNNA DMA (Fin SRC -> Fout DST) and signals TOHOST. The qtest
 * only stages the synthetic input and checks the output in shared DDR.
 *
 * Everything is synthetic and in-tree: the program, its input (DDR words that
 * hold their own address) and the expected output (the Fin/Fout tiling that
 * ingenic-tnna-test.c:test_dma_fin independently verifies) are all built here.
 * No vendor model, weights or capture is involved.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "libqtest.h"

#define CPM          0x10000000u
#define CPM_CPCCR    0x00u
#define CPM_CPAPCR   0x10u
#define CPM_CLKGR1   0x28u
#define CPM_TNPUCDR  0x98u
#define WINDOW       0x12608000u
#define STUB_OFF     0x80u
#define CCU          0x12700000u
#define CCU_CRER     0x04u
#define CCU_TOHOST   0x0cu
#define CCU_SRESET   0xf0u
#define SRC          0x01810000u
#define DST          0x01820000u
#define ZEROS        0x01830000u

/*
 * RV32IMAC (llvm-mc). Drives the TNNA DMA at 0x12508000: Fin loads SRC into the
 * engine (after a ZEROS prime), Fout writes it to DST, then CCU TOHOST = 1.
 * The geometry words match ingenic-tnna-test.c:test_dma_fin.
 *
 *   li t0,0x12508000
 *   li t1,0x01830001; sw t1,0x20(t0)   # FIN EREG0L = ZEROS|1
 *   li t1,0x00400100; sw t1,0x24(t0)   # FIN EREG0H
 *   li t1,1;          sw t1,0x00(t0)   # FIN RUN (prime)
 *   li t1,0x01000030; sw t1,0x04(t0)   # FIN GREG0
 *   li t1,0x00000009; sw t1,0x08(t0)   # FIN GREG1
 *   li t1,0x00050014; sw t1,0x0c(t0)   # FIN GREG2
 *   li t1,0x01810001; sw t1,0x20(t0)   # FIN EREG0L = SRC|1
 *   li t1,0x20020100; sw t1,0x24(t0)   # FIN EREG0H
 *   li t1,1;          sw t1,0x00(t0)   # FIN RUN (load SRC)
 *   li t1,0x01820000; sw t1,0x60(t0)   # FOUT EREG0L = DST
 *   li t1,0x00400100; sw t1,0x64(t0)   # FOUT EREG0H
 *   li t1,1;          sw t1,0x40(t0)   # FOUT RUN (write DST)
 *   li t2,0x1270000c; li t3,1; sw t3,0(t2); 1: j 1b
 */
static const uint8_t op[] = {
    0xb7, 0x82, 0x50, 0x12, 0x37, 0x03, 0x83, 0x01, 0x05, 0x03, 0x23, 0xa0,
    0x62, 0x02, 0x37, 0x03, 0x40, 0x00, 0x13, 0x03, 0x03, 0x10, 0x23, 0xa2,
    0x62, 0x02, 0x05, 0x43, 0x23, 0xa0, 0x62, 0x00, 0x37, 0x03, 0x00, 0x01,
    0x13, 0x03, 0x03, 0x03, 0x23, 0xa2, 0x62, 0x00, 0x25, 0x43, 0x23, 0xa4,
    0x62, 0x00, 0x37, 0x03, 0x05, 0x00, 0x51, 0x03, 0x23, 0xa6, 0x62, 0x00,
    0x37, 0x03, 0x81, 0x01, 0x05, 0x03, 0x23, 0xa0, 0x62, 0x02, 0x37, 0x03,
    0x02, 0x20, 0x13, 0x03, 0x03, 0x10, 0x23, 0xa2, 0x62, 0x02, 0x05, 0x43,
    0x23, 0xa0, 0x62, 0x00, 0x37, 0x03, 0x82, 0x01, 0x23, 0xa0, 0x62, 0x06,
    0x37, 0x03, 0x40, 0x00, 0x13, 0x03, 0x03, 0x10, 0x23, 0xa2, 0x62, 0x06,
    0x05, 0x43, 0x23, 0xa0, 0x62, 0x04, 0xb7, 0x03, 0x70, 0x12, 0xb1, 0x03,
    0x05, 0x4e, 0x23, 0xa0, 0xc3, 0x01, 0x01, 0xa0,
};

static void fill_addr(QTestState *s, uint32_t base, int words)
{
    for (int i = 0; i < words; i++) {
        qtest_writel(s, base + 4 * i, base + 4 * i);
    }
}

static void fill_zero(QTestState *s, uint32_t base, int words)
{
    for (int i = 0; i < words; i++) {
        qtest_writel(s, base + 4 * i, 0);
    }
}

/* DST + off holds 16 B copied from SRC + from (words of their own address) */
static void check_unit(QTestState *s, uint32_t off, uint32_t from)
{
    for (int i = 0; i < 4; i++) {
        g_assert_cmphex(qtest_readl(s, DST + off + 4 * i), ==,
                        SRC + from + 4 * i);
    }
}

static void check_zero(QTestState *s, uint32_t off)
{
    for (int i = 0; i < 4; i++) {
        g_assert_cmphex(qtest_readl(s, DST + off + 4 * i), ==, 0);
    }
}

static void test_synth(void)
{
    static const struct { uint32_t off, from; } units[] = {
        { 0x000, 0x000 }, { 0x010, 0x010 }, { 0x050, 0x090 }, { 0x060, 0x0a0 },
        { 0x0a0, 0x120 }, { 0x0b0, 0x130 }, { 0x140, 0x300 }, { 0x150, 0x310 },
        { 0x190, 0x390 }, { 0x1a0, 0x3a0 }, { 0x1e0, 0x420 }, { 0x1f0, 0x430 },
    };
    g_autofree char *bin_dir = g_path_get_dirname(getenv("QTEST_QEMU_BINARY"));
    g_autofree char *rv = g_build_filename(bin_dir, "qemu-system-riscv32",
                                           NULL);
    g_autofree char *dir = NULL;
    g_autofree char *sock = NULL;
    g_autofree char *args = NULL;
    QTestState *soc, *core;
    uint32_t tohost = 0;
    int u = 0;

    if (!g_file_test(rv, G_FILE_TEST_IS_EXECUTABLE)) {
        g_test_skip("no qemu-system-riscv32 to link the TNPU core");
        return;
    }
    dir = g_dir_make_tmp("ingenic-t32-synth-XXXXXX", NULL);
    sock = g_build_filename(dir, "tnpu.sock", NULL);
    soc = qtest_initf("-machine ingenic-t32,memory-backend=ddr -m 128M "
                      "-object memory-backend-shm,id=ddr,size=128M "
                      "-chardev socket,id=tnpu,path=%s,server=on,wait=off "
                      "-global ingenic-tnpu.chardev=tnpu", sock);

    /* synthetic input and cleared output in shared DDR */
    fill_addr(soc, SRC, 512);
    fill_zero(soc, ZEROS, 256);
    fill_zero(soc, DST, 256);

    /* program the TNPU clock so the core is not frozen when released */
    qtest_writel(soc, CPM + CPM_CPAPCR, 0x04b0510d);
    qtest_writel(soc, CPM + CPM_CPCCR, 0x9a7b5510);
    qtest_writel(soc, CPM + CPM_TNPUCDR, 0x20000001);
    qtest_writel(soc, CPM + CPM_CLKGR1,
                 qtest_readl(soc, CPM + CPM_CLKGR1) & ~0x800u);

    /* op program into the window; CRER = window boots the core at +0x80 */
    qtest_memwrite(soc, WINDOW + STUB_OFF, op, sizeof(op));
    qtest_writel(soc, CCU + CCU_CRER, WINDOW);
    qtest_writel(soc, CCU + CCU_SRESET, 0x80000000u);
    qtest_writel(soc, CCU + CCU_SRESET, 0);

    /*
     * The core, its CPU running: the SoC answers its hello with the clock
     * and the release, so it starts the program as soon as it has linked
     */
    g_setenv("QTEST_QEMU_BINARY_TNPU", rv, true);
    args = g_strdup_printf("-machine ingenic-tnpu,socket=%s -accel tcg", sock);
    core = qtest_init_ext("QTEST_QEMU_BINARY_TNPU", args, NULL, true);
    for (int i = 0; i < 3000 && tohost != 1; i++) {
        g_usleep(10 * 1000);
        tohost = qtest_readl(soc, CCU + CCU_TOHOST);
    }
    g_assert_cmphex(tohost, ==, 1);

    for (uint32_t off = 0; off < 0x400; off += 16) {
        if (u < ARRAY_SIZE(units) && units[u].off == off) {
            check_unit(soc, off, units[u++].from);
        } else {
            check_zero(soc, off);
        }
    }

    qtest_quit(core);
    qtest_quit(soc);
    unlink(sock);
    rmdir(dir);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    qtest_add_func("ingenic-t32-synth/run", test_synth);
    return g_test_run();
}
