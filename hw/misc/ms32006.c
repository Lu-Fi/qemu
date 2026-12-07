/*
 * MS32006 and MS32007 two-channel stepper motor driver (I2C)
 *
 * Eight-bit registers behind a pointer that steps on each byte, as the
 * vendor sample_motor_i2c driver uses the chip at 7-bit address 0x10. The
 * table is the one of the register-compatible HT7520A and SC7500 datasheets
 * (no MS32006/7 datasheet is public); items marked [HT] are from the HT7520A
 * text, [ko] from a vendor module's i2cmotor_get_position, [assumed] are ours:
 *
 *   0x00       bit 0 run (0 resets the chip: registers back to 0, HiZ), bit 2
 *              pause A, bit 1 pause B, bit 7 four-phase five-wire motor
 *   0x01 0x02  channel A cycle: 14 bits (0x01 low, 0x02 bits 5:0); 0x02 bits
 *              7:6 the mode: 00 full, 10 half (the SDK's MOTOR_HALF), 01 1/32,
 *              11 1/64 [HT]
 *   0x03 0x04  channel A pulses: 12 bits (0x03 low, 0x04 bits 3:0), bit 6
 *              counter-clockwise, bit 7 output enable
 *   0x05-0x08  the same for channel B
 *   0x09       bit 7 starts A, bit 6 starts B (both read back 0: they clear
 *              themselves [HT]), bit 5 reads A_MS[0], bits 3:2 DC_CT, the
 *              IR-cut bridge: 00 HiZ, 01 forward, 10 reverse, 11 brake [HT]
 *   0x0b 0x0c  A state: bit 7 A_MS[1], bit 6 A_BUSY (a command is cached),
 *              bit 5 OTP_ERR (always 0), bit 4 A_WORK (1 running), bits 3:0
 *              and 0x0c STEPS_CU[11:8] and [7:0] [HT][ko]
 *   0x0d 0x0e  the same for B, bit 5 of 0x0d is B_MS[0]
 *   0x0f       clock select (the MS32007 takes the internal clock)
 *
 * A cycle below 8 disables the channel, else a started channel makes one
 * pulse every "cycle * 4 * 32 / fclk" seconds [HT] (fclk is the "fclk"
 * property, 24 MHz as the T23 gives it on a pad, the driver's ms32006_fclk),
 * then stops. The silicon makes pulse * mode-step-size steps; this model
 * counts one position unit per pulse whatever the mode. STEPS_CU counts the
 * pulses the current command has made, up from 0 [HT], and reads 0 while the
 * channel is paused [HT] (the SC7500 datasheet reads the count then;
 * [assumed] the HT7520A's). After the command ends it keeps the final count
 * until the next start [assumed] and WORK reads 0; WORK stays 1 while paused
 * [assumed]. A start while the channel runs loads the registers into a
 * one-deep cache (BUSY 1) that runs when the current command ends and sets
 * BUSY back to 0; a later start overwrites the cache [HT]. A command keeps
 * the cycle, mode and direction it started with. Clearing the output enable
 * stops the channel and drops the cache (pause, then enable 0, clears the
 * unfinished steps [HT]); a pause bit holds it. Positions are the
 * "position-a" and "position-b" properties, clockwise positive. A channel
 * runs between 0 and "range" steps (0: no stop) and a step into a stop is
 * lost. "ircut" is DC_CT as the guest last wrote it and "ircut-last" the last
 * value that was not HiZ, for a test that sees the coil pulsed.
 *
 * Wiring, from the T23 RD_T23_PIKE V1.1 schematic and BOM: the 5 V part
 * (RuiMeng, two stepper channels and one DC channel) has SDATA and SCLK on
 * the SoC's I2C with pull-ups, an address pin (ADDR0), and the clock pin on
 * FCLK, PB27's PWM2 at 24 MHz (or a 24 MHz crystal): OUT1A to OUT2B drive
 * motor 1 (horizontal), OUT3A to OUT4B motor 2 (vertical) and OUT5A and OUT5B
 * the IR-cut coil.
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/qapi-builtin-type-infos.h"
#include "qapi/visitor.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "hw/core/qdev-properties.h"
#include "hw/i2c/i2c.h"
#include "migration/vmstate.h"
#include "qom/object.h"
#include "trace.h"

#define TYPE_MS32006 "ms32006"
OBJECT_DECLARE_SIMPLE_TYPE(Ms32006State, MS32006)

typedef struct Ms32006Cmd {
    uint16_t pulses;
    uint16_t cycle;
    uint8_t mode;
    bool ccw;
} Ms32006Cmd;

typedef struct Ms32006Chan {
    uint16_t left;
    uint16_t done;
    bool run;
    bool busy;
    Ms32006Cmd cur;
    Ms32006Cmd cache;
    int64_t pos;
    uint64_t stalls;
    QEMUTimer *timer;
} Ms32006Chan;

struct Ms32006State {
    I2CSlave parent_obj;

    uint32_t fclk;
    int32_t range;
    uint8_t reg[16];
    uint8_t pointer;
    bool first;
    uint8_t ircut_last;
    Ms32006Chan ch[2];
};

static unsigned ms_base(int c)
{
    return c ? 5 : 1;
}

static bool ms_paused(const Ms32006State *s, int c)
{
    return s->reg[0] & (c ? 2 : 4);
}

static bool ms_active(const Ms32006State *s, int c)
{
    return s->ch[c].run && s->ch[c].left && (s->reg[0] & 1) &&
           !ms_paused(s, c);
}

static void ms_arm(Ms32006State *s, int c)
{
    int64_t period;

    if (!ms_active(s, c)) {
        timer_del(s->ch[c].timer);
        return;
    }
    period = (int64_t)s->ch[c].cur.cycle * 128 * NANOSECONDS_PER_SECOND /
             MAX(s->fclk, 1);
    timer_mod(s->ch[c].timer,
              qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + period);
}

static bool ms_snapshot(Ms32006State *s, int c, Ms32006Cmd *cmd)
{
    unsigned b = ms_base(c);

    cmd->pulses = s->reg[b + 2] | (s->reg[b + 3] & 15) << 8;
    cmd->cycle = s->reg[b] | (s->reg[b + 1] & 0x3f) << 8;
    cmd->mode = s->reg[b + 1] >> 6;
    cmd->ccw = s->reg[b + 3] & 0x40;
    return (s->reg[b + 3] & 0x80) && cmd->pulses && cmd->cycle >= 8;
}

static void ms_load(Ms32006Chan *ch, const Ms32006Cmd *cmd)
{
    ch->cur = *cmd;
    ch->left = cmd->pulses;
    ch->done = 0;
    ch->run = true;
}

static void ms_tick(Ms32006State *s, int c)
{
    Ms32006Chan *ch = &s->ch[c];
    int64_t target = ch->pos + (ch->cur.ccw ? -1 : 1);

    if (!ms_active(s, c)) {
        return;
    }
    if (s->range > 0 && (target < 0 || target > s->range)) {
        ch->stalls++;
        trace_ms32006_stall(c, ch->pos);
    } else {
        ch->pos = target;
        trace_ms32006_move(c, target, ch->left - 1);
    }
    ch->done++;
    if (--ch->left == 0) {
        if (ch->busy) {
            ms_load(ch, &ch->cache);
            ch->busy = false;
        } else {
            ch->run = false;
        }
    }
    ms_arm(s, c);
}

static void ms_tick_a(void *opaque)
{
    ms_tick(opaque, 0);
}

static void ms_tick_b(void *opaque)
{
    ms_tick(opaque, 1);
}

static void ms_start(Ms32006State *s, int c)
{
    Ms32006Chan *ch = &s->ch[c];
    Ms32006Cmd cmd;

    if (!ms_snapshot(s, c, &cmd)) {
        return;
    }
    if (ch->run) {
        ch->cache = cmd;
        ch->busy = true;
    } else {
        ms_load(ch, &cmd);
    }
}

static void ms_write(Ms32006State *s, unsigned addr, uint8_t v)
{
    addr &= 15;
    s->reg[addr] = v;
    trace_ms32006_write(addr, v);
    for (int c = 0; c < 2; c++) {
        if (addr == ms_base(c) + 3 && !(v & 0x80)) {
            s->ch[c].run = false;
            s->ch[c].busy = false;
            s->ch[c].left = 0;
        }
    }
    if (addr == 9) {
        s->reg[9] = v & 0x3f;
        if (v & 0x0c) {
            s->ircut_last = (v >> 2) & 3;
        }
        for (int c = 0; c < 2; c++) {
            if (v & (c ? 0x40 : 0x80)) {
                ms_start(s, c);
            }
        }
    }
    if (addr == 0 && !(v & 1)) {
        memset(s->reg + 1, 0, sizeof(s->reg) - 1);
        for (int c = 0; c < 2; c++) {
            s->ch[c].run = false;
            s->ch[c].busy = false;
            s->ch[c].left = 0;
            s->ch[c].done = 0;
        }
    }
    for (int c = 0; c < 2; c++) {
        ms_arm(s, c);
    }
}

static unsigned ms_mode(const Ms32006State *s, int c)
{
    return s->ch[c].run ? s->ch[c].cur.mode : s->reg[ms_base(c) + 1] >> 6;
}

static uint8_t ms_state(Ms32006State *s, int c, bool low)
{
    const Ms32006Chan *ch = &s->ch[c];
    unsigned steps = ms_paused(s, c) ? 0 : ch->done;
    unsigned mode = ms_mode(s, c);

    if (low) {
        return steps & 0xff;
    }
    return (mode & 2 ? 0x80 : 0) | (ch->busy ? 0x40 : 0) |
           (ch->run ? 0x10 : 0) | (c && (mode & 1) ? 0x20 : 0) |
           ((steps >> 8) & 15);
}

static uint8_t ms_read(Ms32006State *s, unsigned addr)
{
    switch (addr & 15) {
    case 0x09:
        return (s->reg[9] & ~0x20) | (ms_mode(s, 0) & 1) << 5;
    case 0x0b:
        return ms_state(s, 0, false);
    case 0x0c:
        return ms_state(s, 0, true);
    case 0x0d:
        return ms_state(s, 1, false);
    case 0x0e:
        return ms_state(s, 1, true);
    default:
        return s->reg[addr & 15];
    }
}

static int ms_event(I2CSlave *i2c, enum i2c_event event)
{
    if (event == I2C_START_SEND) {
        MS32006(i2c)->first = true;
    }
    return 0;
}

static uint8_t ms_recv(I2CSlave *i2c)
{
    Ms32006State *s = MS32006(i2c);

    return ms_read(s, s->pointer++);
}

static int ms_send(I2CSlave *i2c, uint8_t data)
{
    Ms32006State *s = MS32006(i2c);

    if (s->first) {
        s->pointer = data;
        s->first = false;
    } else {
        ms_write(s, s->pointer++, data);
    }
    return 0;
}

static void ms_get_pos(Object *obj, Visitor *v, const char *name,
                       void *opaque, Error **errp)
{
    int64_t pos = MS32006(obj)->ch[GPOINTER_TO_INT(opaque)].pos;

    visit_type_int(v, name, &pos, errp);
}

static void ms_get_stalls(Object *obj, Visitor *v, const char *name,
                          void *opaque, Error **errp)
{
    uint64_t n = MS32006(obj)->ch[GPOINTER_TO_INT(opaque)].stalls;

    visit_type_uint64(v, name, &n, errp);
}

static void ms_get_ircut(Object *obj, Visitor *v, const char *name,
                         void *opaque, Error **errp)
{
    Ms32006State *s = MS32006(obj);
    int64_t n = GPOINTER_TO_INT(opaque) ? s->ircut_last : (s->reg[9] >> 2) & 3;

    visit_type_int(v, name, &n, errp);
}

static void ms_init(Object *obj)
{
    qdev_prop_set_uint8(DEVICE(obj), "address", 0x10);
    object_property_add(obj, "position-a", "int",
                        &int_type_info, ms_get_pos,
                        NULL, NULL, GINT_TO_POINTER(0));
    object_property_add(obj, "position-b", "int",
                        &int_type_info, ms_get_pos,
                        NULL, NULL, GINT_TO_POINTER(1));
    object_property_add(obj, "stalls-a", "uint64",
                        &uint64_type_info, ms_get_stalls,
                        NULL, NULL, GINT_TO_POINTER(0));
    object_property_add(obj, "stalls-b", "uint64",
                        &uint64_type_info, ms_get_stalls,
                        NULL, NULL, GINT_TO_POINTER(1));
    object_property_add(obj, "ircut", "int", &int_type_info, ms_get_ircut,
                        NULL, NULL, GINT_TO_POINTER(0));
    object_property_add(obj, "ircut-last", "int", &int_type_info,
                        ms_get_ircut, NULL, NULL, GINT_TO_POINTER(1));
}

static void ms_realize(DeviceState *dev, Error **errp)
{
    Ms32006State *s = MS32006(dev);

    s->ch[0].timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, ms_tick_a, s);
    s->ch[1].timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, ms_tick_b, s);
}

static void ms_reset_hold(Object *obj, ResetType type)
{
    Ms32006State *s = MS32006(obj);

    memset(s->reg, 0, sizeof(s->reg));
    s->pointer = 0;
    s->first = true;
    s->ircut_last = 0;
    for (int c = 0; c < 2; c++) {
        timer_del(s->ch[c].timer);
        s->ch[c].left = 0;
        s->ch[c].done = 0;
        s->ch[c].busy = false;
        s->ch[c].run = false;
        s->ch[c].pos = 0;
        s->ch[c].stalls = 0;
    }
}

static const Property ms_props[] = {
    DEFINE_PROP_UINT32("fclk", Ms32006State, fclk, 24000000),
    DEFINE_PROP_INT32("range", Ms32006State, range, 0),
};

static const VMStateDescription vmstate_ms_cmd = {
    .name = "ms32006-cmd",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT16(pulses, Ms32006Cmd),
        VMSTATE_UINT16(cycle, Ms32006Cmd),
        VMSTATE_UINT8(mode, Ms32006Cmd),
        VMSTATE_BOOL(ccw, Ms32006Cmd),
        VMSTATE_END_OF_LIST()
    },
};

static const VMStateDescription vmstate_ms_chan = {
    .name = "ms32006-chan",
    .version_id = 2,
    .minimum_version_id = 2,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT16(left, Ms32006Chan),
        VMSTATE_UINT16(done, Ms32006Chan),
        VMSTATE_BOOL(busy, Ms32006Chan),
        VMSTATE_STRUCT(cur, Ms32006Chan, 1, vmstate_ms_cmd, Ms32006Cmd),
        VMSTATE_STRUCT(cache, Ms32006Chan, 1, vmstate_ms_cmd, Ms32006Cmd),
        VMSTATE_BOOL(run, Ms32006Chan),
        VMSTATE_INT64(pos, Ms32006Chan),
        VMSTATE_UINT64(stalls, Ms32006Chan),
        VMSTATE_TIMER_PTR(timer, Ms32006Chan),
        VMSTATE_END_OF_LIST()
    },
};

static const VMStateDescription vmstate_ms = {
    .name = TYPE_MS32006,
    .version_id = 2,
    .minimum_version_id = 2,
    .fields = (const VMStateField[]) {
        VMSTATE_I2C_SLAVE(parent_obj, Ms32006State),
        VMSTATE_UINT8_ARRAY(reg, Ms32006State, 16),
        VMSTATE_UINT8(pointer, Ms32006State),
        VMSTATE_BOOL(first, Ms32006State),
        VMSTATE_UINT8(ircut_last, Ms32006State),
        VMSTATE_STRUCT_ARRAY(ch, Ms32006State, 2, 2, vmstate_ms_chan,
                             Ms32006Chan),
        VMSTATE_END_OF_LIST()
    },
};

static void ms_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    I2CSlaveClass *k = I2C_SLAVE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->realize = ms_realize;
    dc->vmsd = &vmstate_ms;
    dc->desc = "MS32006 stepper motor driver";
    device_class_set_props(dc, ms_props);
    set_bit(DEVICE_CATEGORY_MISC, dc->categories);
    rc->phases.hold = ms_reset_hold;
    k->event = ms_event;
    k->recv = ms_recv;
    k->send = ms_send;
}

static const TypeInfo ms_info = {
    .name = TYPE_MS32006,
    .parent = TYPE_I2C_SLAVE,
    .instance_size = sizeof(Ms32006State),
    .instance_init = ms_init,
    .class_init = ms_class_init,
};

static void ms_register_types(void)
{
    type_register_static(&ms_info);
}

type_init(ms_register_types)
