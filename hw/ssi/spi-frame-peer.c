/*
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * SPI frame peer: an SPI slave on a QEMU SSI bus whose data comes from and
 * goes to a chardev, one chip-select frame at a time. Written to emulate a
 * WiFi co-processor (XR871) behind a T30's SSI0 with an external process.
 *
 *   -chardev socket,id=xr,path=/tmp/x.sock,server=on,wait=off
 *   -device spi-frame-peer,bus=ssi0,cs=0,chardev=xr,ready-gpio=77
 *
 * Chardev protocol, both directions: u16 little-endian length + payload.
 *   peer -> host: what the master shifted in during one CS-active frame,
 *                 sent when CS is released (at most 4096 bytes kept)
 *   host -> peer: one queued frame (up to 16). A frame is shifted out by
 *                 the next CS-active frame that starts while it is queued
 *                 and is then retired, however many bytes the master
 *                 clocked; frames with nothing queued at CS start shift
 *                 out 0x00.
 * A host message with length 0xffff and one data byte sets the ready line
 * to bit 0 of that byte instead of queueing a frame.
 *
 * The optional "ready-gpio" line (an Ingenic GPIO pin number, e.g. 77 =
 * PC13, driven through the controller's "pull" input) is high while the
 * peer is connected, like the XR871's "buffer armed" line.
 */

#include "qemu/osdep.h"
#include "qemu/error-report.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "hw/ssi/ssi.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "hw/core/irq.h"
#include "hw/gpio/ingenic-gpio.h"
#include "chardev/char-fe.h"
#include "migration/vmstate.h"
#include "qom/object.h"
#include "trace.h"

#define TYPE_SPI_FRAME_PEER "spi-frame-peer"
OBJECT_DECLARE_SIMPLE_TYPE(SpiFramePeer, SPI_FRAME_PEER)

#define SFP_MAX_FRAME 4096
#define SFP_QUEUE 16
#define SFP_CTRL_READY 0xffff

struct SpiFramePeer {
    SSIPeripheral parent_obj;
    CharFrontend chr;
    int32_t ready_gpio;
    qemu_irq ready;
    bool ready_level;
    bool connected;

    /* master -> slave, current frame */
    uint8_t rx[SFP_MAX_FRAME];
    uint32_t rx_len, rx_lost;
    bool selected;

    /* slave -> master, queued frames from the chardev */
    uint8_t txq[SFP_QUEUE][SFP_MAX_FRAME];
    uint32_t txq_len[SFP_QUEUE];
    uint32_t txq_head, txq_count, tx_pos;
    bool tx_frame;          /* this CS frame carries txq[txq_head] */

    /* chardev input parser */
    uint8_t in[2 + SFP_MAX_FRAME];
    uint32_t in_have;
    uint32_t skip;          /* payload bytes of an oversized message left */
};

static void sfp_set_ready(SpiFramePeer *s, bool level)
{
    s->ready_level = level;
    trace_spi_frame_peer_ready(level);
    qemu_set_irq(s->ready, level);
}

static void sfp_flush_rx(SpiFramePeer *s)
{
    uint8_t hdr[2] = { s->rx_len & 0xff, s->rx_len >> 8 };

    if (!s->rx_len) {
        return;
    }
    if (s->rx_lost) {
        trace_spi_frame_peer_truncated(s->rx_len + s->rx_lost);
    }
    if (qemu_chr_fe_backend_connected(&s->chr)) {
        qemu_chr_fe_write_all(&s->chr, hdr, 2);
        qemu_chr_fe_write_all(&s->chr, s->rx, s->rx_len);
    }
    s->rx_len = 0;
    s->rx_lost = 0;
}

static uint32_t sfp_transfer(SSIPeripheral *dev, uint32_t val)
{
    SpiFramePeer *s = SPI_FRAME_PEER(dev);
    uint8_t out = 0;

    if (s->rx_len < SFP_MAX_FRAME) {
        s->rx[s->rx_len++] = val;
    } else {
        s->rx_lost++;
    }
    if (s->tx_frame) {
        uint32_t h = s->txq_head;

        if (s->tx_pos < s->txq_len[h]) {
            out = s->txq[h][s->tx_pos];
        }
        s->tx_pos++;
    }
    return out;
}

static int sfp_set_cs(SSIPeripheral *dev, bool level)
{
    SpiFramePeer *s = SPI_FRAME_PEER(dev);
    /* the core passes the pin level; CS is active low */
    bool select = !level;

    if (select && !s->selected) {
        s->rx_len = 0;
        s->rx_lost = 0;
        s->tx_pos = 0;
        /* only a frame queued before CS went active goes out in this one */
        s->tx_frame = s->txq_count > 0;
    } else if (!select && s->selected) {
        trace_spi_frame_peer_frame(s->rx_len + s->rx_lost, s->txq_count);
        if (s->tx_frame) {
            s->txq_head = (s->txq_head + 1) % SFP_QUEUE;
            s->txq_count--;
            s->tx_frame = false;
            qemu_chr_fe_accept_input(&s->chr);
        }
        sfp_flush_rx(s);
    }
    s->selected = select;
    return 0;
}

/* never more than the rest of the current message: a full queue stops input */
static int sfp_can_receive(void *opaque)
{
    SpiFramePeer *s = opaque;
    uint32_t len = s->in[0] | s->in[1] << 8;

    if (s->skip) {
        return MIN(s->skip, (uint32_t)sizeof(s->in));
    }
    if (s->txq_count >= SFP_QUEUE) {
        return 0;
    }
    if (s->in_have < 2) {
        return 2 - s->in_have;
    }
    if (len == SFP_CTRL_READY) {
        return 3 - s->in_have;
    }
    return 2 + len - s->in_have;
}

static void sfp_receive(void *opaque, const uint8_t *buf, int size)
{
    SpiFramePeer *s = opaque;

    while (size > 0) {
        uint32_t need, n, len;

        if (s->skip) {
            n = MIN((uint32_t)size, s->skip);
            s->skip -= n;
            buf += n;
            size -= n;
            continue;
        }
        len = s->in[0] | s->in[1] << 8;
        if (s->in_have < 2) {
            need = 2;
        } else if (len == SFP_CTRL_READY) {
            need = 3;
        } else {
            need = 2 + len;
        }
        n = MIN((uint32_t)size, need - s->in_have);
        memcpy(s->in + s->in_have, buf, n);
        s->in_have += n;
        buf += n;
        size -= n;
        if (s->in_have < 2) {
            continue;
        }
        len = s->in[0] | s->in[1] << 8;
        if (len != SFP_CTRL_READY && len > SFP_MAX_FRAME) {
            /* drop it whole so the stream stays in step */
            warn_report_once("spi-frame-peer: %u-byte message from the "
                             "peer dropped (max %u)", len, SFP_MAX_FRAME);
            s->skip = len;
            s->in_have = 0;
        } else if (len == SFP_CTRL_READY && s->in_have == 3) {
            sfp_set_ready(s, s->in[2] & 1);
            s->in_have = 0;
        } else if (len != SFP_CTRL_READY && s->in_have == 2 + len) {
            if (s->txq_count < SFP_QUEUE) {
                uint32_t t = (s->txq_head + s->txq_count) % SFP_QUEUE;

                s->txq_len[t] = len;
                memcpy(s->txq[t], s->in + 2, len);
                s->txq_count++;
            }
            s->in_have = 0;
        }
    }
}

/* forget everything of a peer that went away, also a half-read message */
static void sfp_drop_peer_state(SpiFramePeer *s)
{
    s->in_have = 0;
    s->skip = 0;
    s->txq_head = 0;
    s->txq_count = 0;
    s->tx_pos = 0;
    s->tx_frame = false;
}

static void sfp_event(void *opaque, QEMUChrEvent event)
{
    SpiFramePeer *s = opaque;

    if (event == CHR_EVENT_OPENED) {
        s->connected = true;
        sfp_set_ready(s, true);
    } else if (event == CHR_EVENT_CLOSED) {
        s->connected = false;
        sfp_drop_peer_state(s);
        sfp_set_ready(s, false);
    }
}

static void sfp_reset_hold(Object *obj, ResetType type)
{
    SpiFramePeer *s = SPI_FRAME_PEER(obj);

    s->rx_len = 0;
    s->rx_lost = 0;
    s->selected = false;
    s->txq_head = 0;
    s->txq_count = 0;
    s->tx_pos = 0;
    s->tx_frame = false;
}

/* the GPIO controller resets its inputs too: drive the line again after it */
static void sfp_reset_exit(Object *obj, ResetType type)
{
    SpiFramePeer *s = SPI_FRAME_PEER(obj);

    qemu_set_irq(s->ready, s->connected && s->ready_level);
}

/* the queue mirrors an external process: nothing to carry over */
static const VMStateDescription vmstate_sfp = {
    .name = TYPE_SPI_FRAME_PEER,
    .unmigratable = 1,
};

static void sfp_realize(SSIPeripheral *dev, Error **errp)
{
    SpiFramePeer *s = SPI_FRAME_PEER(dev);

    if (s->ready_gpio >= 0) {
        bool ambiguous = false;
        Object *g = object_resolve_path_type("", TYPE_INGENIC_GPIO,
                                             &ambiguous);
        uint64_t ports;

        if (!g) {
            error_setg(errp, ambiguous ?
                       "spi-frame-peer: more than one ingenic-gpio" :
                       "spi-frame-peer: no ingenic-gpio for ready-gpio");
            return;
        }
        ports = object_property_get_uint(g, "nr-ports", &error_abort);
        if (s->ready_gpio >= ports * 32) {
            error_setg(errp, "spi-frame-peer: ready-gpio %d beyond the %u "
                       "pins of the GPIO controller", s->ready_gpio,
                       (unsigned)(ports * 32));
            return;
        }
        s->ready = qdev_get_gpio_in_named(DEVICE(g), "pull", s->ready_gpio);
    }
    qemu_chr_fe_set_handlers(&s->chr, sfp_can_receive, sfp_receive,
                             sfp_event, NULL, s, NULL, true);
}

static const Property sfp_props[] = {
    DEFINE_PROP_CHR("chardev", SpiFramePeer, chr),
    DEFINE_PROP_INT32("ready-gpio", SpiFramePeer, ready_gpio, -1),
};

static void sfp_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    SSIPeripheralClass *k = SSI_PERIPHERAL_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    k->realize = sfp_realize;
    k->transfer = sfp_transfer;
    k->set_cs = sfp_set_cs;
    k->cs_polarity = SSI_CS_LOW;
    rc->phases.hold = sfp_reset_hold;
    rc->phases.exit = sfp_reset_exit;
    dc->vmsd = &vmstate_sfp;
    device_class_set_props(dc, sfp_props);
    dc->desc = "SPI slave forwarding CS frames to a chardev";
    set_bit(DEVICE_CATEGORY_MISC, dc->categories);
}

static const TypeInfo sfp_info = {
    .name = TYPE_SPI_FRAME_PEER,
    .parent = TYPE_SSI_PERIPHERAL,
    .instance_size = sizeof(SpiFramePeer),
    .class_init = sfp_class_init,
};

static void sfp_register_types(void)
{
    type_register_static(&sfp_info);
}

type_init(sfp_register_types)
