/*
 * QTest testcase for the T32Pro TNPU core's posted stores
 *
 * A core's stores to the TNNA's command ports (0x15070000) do not wait for
 * the SoC. The test is the SoC end of the link: it holds the replies back,
 * so a burst of stores must return before any, and then checks that the
 * SoC saw the stores in order, that a store outside the window and a load
 * came after them on the link, and that the replies to the stores were not
 * taken for the load's. A core running a loop of stores is stopped and
 * migrated to a file while they are in flight, and carries on after.
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include <sys/socket.h>
#include <sys/un.h>
#include <sys/mman.h>
#include "qobject/qdict.h"
#include "qemu/bswap.h"
#include "qemu/thread.h"
#include "libqtest.h"
#include "hw/misc/ingenic-riscv-link.h"

#define PORTS       0x15070000
#define OUTSIDE     0x15071000
#define WAIT_PORT   (PORTS + 0x48)

typedef struct {
    int fd;
    unsigned flush_at;          /* replies held back up to this many */
    unsigned writes;            /* in-window stores seen */
    unsigned unreplied;
    bool in_order;
    bool done;
    unsigned delay_us;          /* each reply held this long */
    unsigned replied;
} Soc;

static bool soc_recv(Soc *f, IngenicRiscvMsg *m)
{
    return recv(f->fd, m, sizeof(*m), MSG_WAITALL) == sizeof(*m);
}

static void soc_reply(Soc *f, uint32_t data)
{
    if (f->delay_us) {
        g_usleep(f->delay_us);
    }
    qatomic_inc(&f->replied);
    IngenicRiscvMsg m = {
        .type = cpu_to_le32(IRL_DATA), .data = cpu_to_le32(data),
    };

    g_assert_cmpint(send(f->fd, &m, sizeof(m), 0), ==, sizeof(m));
}

static void soc_flush(Soc *f)
{
    for (; f->unreplied; f->unreplied--) {
        soc_reply(f, 0);
    }
}

/*
 * The SoC: every in-window store is counted and answered later, a store
 * outside the window and a load at once, behind what is owed
 */
static void *soc_thread(void *opaque)
{
    Soc *f = opaque;
    IngenicRiscvMsg m;

    while (soc_recv(f, &m)) {
        uint32_t type = le32_to_cpu(m.type);
        uint32_t addr = le32_to_cpu(m.addr);

        if (type == IRL_WRITE && addr - PORTS < 0x1000) {
            if (le32_to_cpu(m.data) != f->writes) {
                f->in_order = false;
            }
            qatomic_set(&f->writes, f->writes + 1);
            f->unreplied++;
            if (f->unreplied >= f->flush_at) {
                soc_flush(f);
            }
        } else if (type == IRL_WRITE || type == IRL_READ) {
            soc_flush(f);
            soc_reply(f, type == IRL_READ ? f->writes : 0);
        }
    }
    f->done = true;
    return NULL;
}

static QTestState *start(Soc *f, const char *dir, unsigned flush_at,
                         QemuThread *th)
{
    g_autofree char *rv = g_build_filename(
        g_path_get_dirname(getenv("QTEST_QEMU_BINARY")), "qemu-system-riscv32",
        NULL);
    g_autofree char *path = g_build_filename(dir, "core.sock", NULL);
    struct sockaddr_un sa = { .sun_family = AF_UNIX };
    QTestState *qts;
    int lfd = socket(AF_UNIX, SOCK_STREAM, 0);
    IngenicRiscvMsg hello;

    g_assert_cmpint(lfd, >=, 0);
    g_strlcpy(sa.sun_path, path, sizeof(sa.sun_path));
    g_assert_cmpint(bind(lfd, (struct sockaddr *)&sa, sizeof(sa)), ==, 0);
    g_assert_cmpint(listen(lfd, 1), ==, 0);

    g_setenv("QTEST_QEMU_BINARY_RV", rv, true);
    qts = qtest_init_ext("QTEST_QEMU_BINARY_RV",
                         g_strdup_printf("-machine ingenic-t32pro-tnpu,"
                                         "core=0,socket=%s -display none",
                                         path), NULL, true);
    memset(f, 0, sizeof(*f));
    f->fd = accept(lfd, NULL, NULL);
    g_assert_cmpint(f->fd, >=, 0);
    close(lfd);
    f->flush_at = flush_at;
    f->in_order = true;
    g_assert_true(soc_recv(f, &hello));
    g_assert_cmpuint(le32_to_cpu(hello.type), ==, IRL_HELLO);
    qemu_thread_create(th, "fake-soc", soc_thread, f, QEMU_THREAD_JOINABLE);
    return qts;
}

static void finish(Soc *f, QemuThread *th, QTestState *qts, const char *dir)
{
    g_autofree char *path = g_build_filename(dir, "core.sock", NULL);

    qtest_quit(qts);
    shutdown(f->fd, SHUT_RDWR);
    qemu_thread_join(th);
    close(f->fd);
    unlink(path);
    rmdir(dir);
}

/* The load is behind the stores, and the replies to them are not its own */
static void burst(unsigned n, unsigned flush_at)
{
    g_autofree char *dir = g_dir_make_tmp("ingenic-tnpu-post-XXXXXX", NULL);
    g_autofree char *rv = g_build_filename(
        g_path_get_dirname(getenv("QTEST_QEMU_BINARY")), "qemu-system-riscv32",
        NULL);
    Soc f;
    QemuThread th;
    QTestState *qts;

    if (!g_file_test(rv, G_FILE_TEST_IS_EXECUTABLE)) {
        g_test_skip("no qemu-system-riscv32");
        return;
    }
    qts = start(&f, dir, flush_at, &th);
    for (unsigned i = 0; i < n; i++) {
        qtest_writel(qts, PORTS + 0x08 + 4 * (i % 3), i);
    }
    g_assert_cmphex(qtest_readl(qts, WAIT_PORT), ==, n);

    /* a store outside the window is not posted: the SoC has all before it */
    qtest_writel(qts, PORTS + 0x0c, n);
    qtest_writel(qts, OUTSIDE, 0);
    g_assert_cmphex(qtest_readl(qts, WAIT_PORT), ==, n + 1);
    g_assert_true(f.in_order);
    finish(&f, &th, qts, dir);
}

/* Fewer than the core may have in flight, none answered until the load */
static void test_held(void)
{
    burst(20, 32);
}

/* Many more, the SoC answering in batches */
static void test_many(void)
{
    burst(300, 8);
}

/*
 * A core's code, a loop of 3000 stores to a command port, a load of the
 * wait port, whose value it keeps at 0x20001000 and 0x600d after it
 */
static const uint32_t loop_code[] = {
    0x15070537, 0x000012b7, 0xbb828293, 0x00000313,
    0x00652423, 0x00130313, 0xfe534ce3, 0x04852583,
    0x20001637, 0x00b62023, 0x000063b7, 0x00d38393,
    0x00762223, 0x0000006f,
};
#define LOOP_STORES 3000

static void soc_send(Soc *f, uint32_t type, uint32_t addr, uint32_t size,
                     uint32_t data, int fd)
{
    IngenicRiscvMsg m = {
        .type = cpu_to_le32(type), .addr = cpu_to_le32(addr),
        .size = cpu_to_le32(size), .data = cpu_to_le32(data),
    };
    char ctl[CMSG_SPACE(sizeof(int))] = { 0 };
    struct iovec iov = { .iov_base = &m, .iov_len = sizeof(m) };
    struct msghdr mh = { .msg_iov = &iov, .msg_iovlen = 1 };

    if (fd >= 0) {
        struct cmsghdr *c;

        mh.msg_control = ctl;
        mh.msg_controllen = sizeof(ctl);
        c = CMSG_FIRSTHDR(&mh);
        c->cmsg_level = SOL_SOCKET;
        c->cmsg_type = SCM_RIGHTS;
        c->cmsg_len = CMSG_LEN(sizeof(int));
        memcpy(CMSG_DATA(c), &fd, sizeof(int));
    }
    g_assert_cmpint(sendmsg(f->fd, &mh, 0), ==, sizeof(m));
}

static void wait_status(QTestState *qts, const char *want)
{
    for (int i = 0; i < 600; i++) {
        QDict *r = qtest_qmp(qts, "{'execute': 'query-migrate'}");
        const char *st = qdict_get_try_str(qdict_get_qdict(r, "return"),
                                           "status");
        bool hit = st && !strcmp(st, want);

        g_assert_true(!st || strcmp(st, "failed"));
        qobject_unref(r);
        if (hit) {
            return;
        }
        g_usleep(10 * 1000);
    }
    g_assert_not_reached();
}

/*
 * Stopped with stores in flight (each reply held 100us), every one is
 * answered and no more leave; the migration to a file runs, the core
 * carries on and the SoC has all 3000 in order and the load's count
 */
static void stop_migrate(const char *extra)
{
    g_autofree char *dir = g_dir_make_tmp("ingenic-tnpu-post-XXXXXX", NULL);
    g_autofree char *rv = g_build_filename(
        g_path_get_dirname(getenv("QTEST_QEMU_BINARY")), "qemu-system-riscv32",
        NULL);
    g_autofree char *state = g_build_filename(dir, "state", NULL);
    g_autofree char *uri = NULL;
    g_autofree char *path = g_build_filename(dir, "core.sock", NULL);
    struct sockaddr_un sa = { .sun_family = AF_UNIX };
    IngenicRiscvMsg hello;
    QTestState *qts;
    QemuThread th;
    Soc f = { .flush_at = 1, .in_order = true, .delay_us = 100 };
    uint8_t *ddr;
    unsigned w;
    int lfd, mfd;

    if (!g_file_test(rv, G_FILE_TEST_IS_EXECUTABLE)) {
        g_test_skip("no qemu-system-riscv32");
        return;
    }
    mfd = memfd_create("ddr", 0);
    g_assert_cmpint(mfd, >=, 0);
    g_assert_cmpint(ftruncate(mfd, 0x10000), ==, 0);
    ddr = mmap(NULL, 0x10000, PROT_READ | PROT_WRITE, MAP_SHARED, mfd, 0);
    g_assert(ddr != MAP_FAILED);
    memcpy(ddr, loop_code, sizeof(loop_code));

    lfd = socket(AF_UNIX, SOCK_STREAM, 0);
    g_strlcpy(sa.sun_path, path, sizeof(sa.sun_path));
    g_assert_cmpint(bind(lfd, (struct sockaddr *)&sa, sizeof(sa)), ==, 0);
    g_assert_cmpint(listen(lfd, 1), ==, 0);
    g_setenv("QTEST_QEMU_BINARY_RV", rv, true);
    qts = qtest_init_ext("QTEST_QEMU_BINARY_RV",
                         g_strdup_printf("-machine ingenic-t32pro-tnpu,"
                                         "core=1,socket=%s -display none "
                                         "-accel tcg %s", path, extra),
                         NULL, true);
    f.fd = accept(lfd, NULL, NULL);
    g_assert_cmpint(f.fd, >=, 0);
    close(lfd);
    g_assert_true(soc_recv(&f, &hello));
    qemu_thread_create(&th, "fake-soc", soc_thread, &f, QEMU_THREAD_JOINABLE);
    soc_send(&f, IRL_MEM, 0, 0x10000, 0, mfd);
    soc_send(&f, IRL_CLOCK, 0, 0, 1, -1);
    soc_send(&f, IRL_RUN, 0x20000000, 0, 1, -1);

    while (qatomic_read(&f.writes) < 300) {
        g_usleep(1000);
    }
    qobject_unref(qtest_qmp(qts, "{'execute': 'stop'}"));
    w = qatomic_read(&f.writes);
    g_assert_cmpuint(qatomic_read(&f.replied), ==, w);
    g_usleep(50 * 1000);
    g_assert_cmpuint(qatomic_read(&f.writes), ==, w);
    g_assert_cmpuint(w, <, LOOP_STORES);

    uri = g_strdup_printf("file:%s", state);
    qobject_unref(qtest_qmp(qts, "{'execute': 'migrate', 'arguments': "
                                 "{'uri': %s}}", uri));
    wait_status(qts, "completed");
    qobject_unref(qtest_qmp(qts, "{'execute': 'cont'}"));
    for (int i = 0; i < 3000 && ldl_le_p(ddr + 0x1004) != 0x600d; i++) {
        g_usleep(10 * 1000);
    }
    g_assert_cmphex(ldl_le_p(ddr + 0x1004), ==, 0x600d);
    g_assert_cmpuint(ldl_le_p(ddr + 0x1000), ==, LOOP_STORES);
    g_assert_cmpuint(f.writes, ==, LOOP_STORES);
    g_assert_true(f.in_order);

    qtest_quit(qts);
    shutdown(f.fd, SHUT_RDWR);
    qemu_thread_join(&th);
    close(f.fd);
    munmap(ddr, 0x10000);
    close(mfd);
    unlink(state);
    unlink(path);
    rmdir(dir);
}

static void test_stop(void)
{
    stop_migrate("");
}

static void test_stop_icount(void)
{
    stop_migrate("-icount shift=0,align=off");
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    qtest_add_func("ingenic-tnpu-post/held", test_held);
    qtest_add_func("ingenic-tnpu-post/many", test_many);
    qtest_add_func("ingenic-tnpu-post/stop-migrate", test_stop);
    qtest_add_func("ingenic-tnpu-post/stop-migrate-icount", test_stop_icount);
    return g_test_run();
}
