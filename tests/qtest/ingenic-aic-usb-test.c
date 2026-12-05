/*
 * QTest testcase for the AIC8800 USB Wi-Fi parts
 *
 * The test is the A1's DWC2 host driver: it resets the port, addresses the
 * chip and reads its device descriptor, as it comes up as its boot ROM.
 * The chip id is read through the ROM's debug messages on bulk endpoint 1
 * and the firmware started the way the driver does. The chip then drops
 * off the bus and comes back under the product id of the firmware it runs:
 * 8800 to 8801 for the AIC8800, 8d80 to 8d81 for the D80 and 8d40 to 8d41
 * for the D40L, which answers the chip id of the SDIO D40L, the plain U02
 * that the D80 is not.
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "libqtest.h"
#include "qemu/bitops.h"
#include "qemu/bswap.h"
#include "hw/usb/dwc2-regs.h"

#define USB_DIR_OUT                 0x00
#define USB_DIR_IN                  0x80
#define USB_ENDPOINT_XFER_CONTROL   0
#define USB_ENDPOINT_XFER_BULK      2
#define USB_REQ_SET_ADDRESS         0x05
#define USB_REQ_GET_DESCRIPTOR      0x06
#define USB_REQ_SET_CONFIGURATION   0x09

#define OTG             0x13640000      /* the A1's OTG1 */
#define SETUP_BUF       0x01000000
#define DATA_BUF        0x01001000

#define VID_AIC         0xa69c
#define REG_CHIP_ID     0x40500000
#define TYPE_CMD        0x11
#define DBG_MEM_READ_REQ    0x0400
#define DBG_START_APP_REQ   0x040d

typedef struct {
    QTestState *qts;
} Host;

static uint32_t reg_r(Host *h, uint32_t off)
{
    return qtest_readl(h->qts, OTG + off);
}

static void reg_w(Host *h, uint32_t off, uint32_t val)
{
    qtest_writel(h->qts, OTG + off, val);
}

/* One transfer on channel 0; returns the bytes moved */
static unsigned xfer(Host *h, unsigned addr, unsigned ep, unsigned type,
                     bool in, unsigned pid, uint32_t dma, unsigned len)
{
    unsigned mps = type == USB_ENDPOINT_XFER_BULK ? 512 : 64;
    unsigned pkts = len ? DIV_ROUND_UP(len, mps) : 1;
    uint32_t hcint = 0;

    reg_w(h, HCINT(0), 0xffffffff);
    reg_w(h, HCTSIZ(0), len | (pkts << TSIZ_PKTCNT_SHIFT) |
                        (pid << TSIZ_SC_MC_PID_SHIFT));
    reg_w(h, HCDMA(0), dma);
    reg_w(h, HCCHAR(0), mps | (ep << HCCHAR_EPNUM_SHIFT) |
                        (in ? HCCHAR_EPDIR : 0) |
                        (type << HCCHAR_EPTYPE_SHIFT) |
                        (addr << HCCHAR_DEVADDR_SHIFT) | HCCHAR_CHENA);
    for (int i = 0; i < 5000; i++) {
        hcint = reg_r(h, HCINT(0));
        if (hcint & (HCINTMSK_XFERCOMPL | HCINTMSK_STALL | HCINTMSK_XACTERR)) {
            break;
        }
        qtest_clock_step(h->qts, 1000000);
    }
    g_assert_cmphex(hcint & (HCINTMSK_STALL | HCINTMSK_XACTERR), ==, 0);
    g_assert_cmphex(hcint & HCINTMSK_XFERCOMPL, ==, HCINTMSK_XFERCOMPL);
    return len - (reg_r(h, HCTSIZ(0)) & TSIZ_XFERSIZE_MASK);
}

/* A control transfer; returns the data stage's bytes */
static int ctrl(Host *h, unsigned addr, uint8_t rt, uint8_t req, uint16_t val,
                uint16_t idx, uint16_t len, uint8_t *data)
{
    uint8_t setup[8] = { rt, req };
    bool in = rt & USB_DIR_IN;
    unsigned n = 0;

    stw_le_p(setup + 2, val);
    stw_le_p(setup + 4, idx);
    stw_le_p(setup + 6, len);
    qtest_memwrite(h->qts, SETUP_BUF, setup, 8);
    xfer(h, addr, 0, USB_ENDPOINT_XFER_CONTROL, false, TSIZ_SC_MC_PID_SETUP,
         SETUP_BUF, 8);
    if (len) {
        if (!in) {
            qtest_memwrite(h->qts, DATA_BUF, data, len);
        }
        n = xfer(h, addr, 0, USB_ENDPOINT_XFER_CONTROL, in,
                 TSIZ_SC_MC_PID_DATA1, DATA_BUF, len);
        if (in) {
            qtest_memread(h->qts, DATA_BUF, data, n);
        }
    }
    xfer(h, addr, 0, USB_ENDPOINT_XFER_CONTROL, !in || !len,
         TSIZ_SC_MC_PID_DATA1, DATA_BUF, 0);
    return in ? n : 0;
}


typedef struct {
    const char *device;
    uint16_t rom_pid, app_pid;
    uint32_t chip_id;
} Chip;

/* Reset the port the chip sits on and give it address 1 */
static void enumerate(Host *h)
{
    uint8_t d[8];

    for (int i = 0; i < 100 && !(reg_r(h, HPRT0) & HPRT0_CONNSTS); i++) {
        qtest_clock_step(h->qts, 1000000);
    }
    g_assert(reg_r(h, HPRT0) & HPRT0_CONNSTS);
    reg_w(h, HPRT0, HPRT0_PWR | HPRT0_RST);
    reg_w(h, HPRT0, HPRT0_PWR);
    g_assert(reg_r(h, HPRT0) & HPRT0_ENA);
    g_assert_cmpint(ctrl(h, 0, USB_DIR_OUT, USB_REQ_SET_ADDRESS, 1, 0, 0, d),
                    ==, 0);
    g_assert_cmpint(ctrl(h, 1, USB_DIR_OUT, USB_REQ_SET_CONFIGURATION, 1, 0, 0,
                         d), ==, 0);
}

static void check_ids(Host *h, uint16_t pid)
{
    uint8_t d[18];

    g_assert_cmpint(ctrl(h, 1, USB_DIR_IN, USB_REQ_GET_DESCRIPTOR, 0x0100, 0,
                         18, d), ==, 18);
    g_assert_cmphex(lduw_le_p(d + 8), ==, VID_AIC);
    g_assert_cmphex(lduw_le_p(d + 10), ==, pid);
}

/* A message to the ROM as the driver frames it, and the answer */
static void msg(Host *h, uint16_t id, const uint32_t *p, unsigned words,
                uint8_t *rsp)
{
    uint8_t buf[64] = { };

    stw_le_p(buf, 12 + words * 4);
    buf[2] = TYPE_CMD;
    stw_le_p(buf + 8, id);
    stw_le_p(buf + 10, id >> 10);
    stw_le_p(buf + 14, words * 4);
    for (unsigned i = 0; i < words; i++) {
        stl_le_p(buf + 16 + i * 4, p[i]);
    }
    qtest_memwrite(h->qts, DATA_BUF, buf, 16 + words * 4);
    xfer(h, 1, 1, USB_ENDPOINT_XFER_BULK, false, TSIZ_SC_MC_PID_DATA0,
         DATA_BUF, 16 + words * 4);
    if (rsp) {
        g_assert_cmpuint(xfer(h, 1, 1, USB_ENDPOINT_XFER_BULK, true,
                              TSIZ_SC_MC_PID_DATA0, DATA_BUF, 64), >=, 24);
        qtest_memread(h->qts, DATA_BUF, rsp, 64);
        g_assert_cmphex(lduw_le_p(rsp + 4), ==, id + 1);
    }
}

static void test_chip(const void *data)
{
    const Chip *chip = data;
    uint32_t addr = REG_CHIP_ID, start[2] = { 0x00120000, 1 };
    Host h = { };
    uint8_t rsp[64];

    h.qts = qtest_initf("-machine ingenic-a1 "
                        "-device %s,bus=usb-bus.1,port=1", chip->device);
    enumerate(&h);
    check_ids(&h, chip->rom_pid);

    msg(&h, DBG_MEM_READ_REQ, &addr, 1, rsp);
    g_assert_cmphex(ldl_le_p(rsp + 16), ==, addr);
    g_assert_cmphex(ldl_le_p(rsp + 20), ==, chip->chip_id);

    /* the chip leaves the bus as it takes this: no answer is read */
    msg(&h, DBG_START_APP_REQ, start, 2, NULL);
    /* off the bus, then back as the firmware */
    for (int i = 0; i < 100 && (reg_r(&h, HPRT0) & HPRT0_CONNSTS); i++) {
        qtest_clock_step(h.qts, 1000000);
    }
    g_assert(!(reg_r(&h, HPRT0) & HPRT0_CONNSTS));
    enumerate(&h);
    check_ids(&h, chip->app_pid);
    qtest_quit(h.qts);
}

int main(int argc, char **argv)
{
    static const Chip chips[] = {
        { "aic8800", 0x8800, 0x8801, 0x00030000 },
        { "aic8800d80", 0x8d80, 0x8d81, 0x02c30000 },
        { "aic8800d40l", 0x8d40, 0x8d41, 0x02030000 },
    };

    g_test_init(&argc, &argv, NULL);
    if (!qtest_has_machine("ingenic-a1")) {
        return g_test_run();
    }
    for (int i = 0; i < ARRAY_SIZE(chips); i++) {
        if (qtest_has_device(chips[i].device)) {
            g_autofree char *name = g_strdup_printf("aic-usb/%s",
                                                    chips[i].device);

            qtest_add_data_func(name, &chips[i], test_chip);
        }
    }
    return g_test_run();
}
