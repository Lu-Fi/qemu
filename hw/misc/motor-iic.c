/*
 * Two-axis stepper driver of the vendor motor_iic.ko (I2C)
 *
 * The chip behind the Veepai T23N PTZ firmware's motor_iic.ko (built
 * 2024-02-19, "iic motor driver version:1.0"), at 7-bit address 0x10. Its
 * registers are not those of the MS32006 of sample_motor_i2c (hw/misc/
 * ms32006.c): the same addresses mean other things, so this is a model of
 * its own. No datasheet is in the archive; every register below is read
 * from the module's code and the source is named in brackets
 * (IIC_Word_Write is one two-byte transfer, register then value;
 * I2C_Read_singleReg writes a register and reads one byte back; the first
 * byte of a transfer is a 5-bit register, the pointer steps on further
 * bytes).
 *
 * Two identical banks, Y at 0x00 and X at 0x09 (offsets from the bank):
 *   +0 0x10 and +3 0x00 at init, +2 0x04, +5 0x11     [init_gc6153]: stored
 *   +1         drive current: 0x3f at init, 0x7f, 0x60 or 0x40 per the
 *              torque setting when a move starts, 0 when it stops
 *              [init_gc6153, VP_*_motor_manual_start, VP_*_motor_disable]
 *   +6         0x22 at init, 2 when a move starts, 7 when it stops [same]
 *   +7 +8      the word port: +7 is bit 3 "first word of a table", bit 2
 *              counter-clockwise (VP_*_motor_manual_start: set when the
 *              direction is 2) and bits 1:0 the word's bits 9:8; +8 its
 *              low byte, and the write of +8 enters the word
 * Common: 0x12 0xc0, 0x13 0x03, 0x14 0x08, 0x17 0x00 then 0x13 [init_gc6153];
 * 0x15 0x7f and 0x16 n the IR-cut bridge, n 0 to 3 for the vendor's commands
 * 1 to 4 [tmi_ircut_control]: all stored and read back.
 * Position, read as a high byte then a low byte: Y at 0x18 and 0x19, X at
 * 0x1a and 0x1b [VP_*axis_angel_read, which shifts the 16 bits left by one
 * and returns that as the angle].
 *
 * A move is eight words (manual_start): the ramp, five periods falling from
 * 1.0 to 0.5 times 220 + 30 * the speed setting; the count of eight-step
 * groups (32 at most); the remaining steps' low 10 bits; their bits 15:10.
 * The vendor splits a request of more than 256 steps as 32 groups plus the
 * rest, so the steps are eight times the groups plus the rest. The stop
 * (motor_disable) is eight words, the ramp falling to 0 and three zeros: a
 * table of no steps stops the axis, from its seventh word on. The module
 * polls the position and ends a move when it reads the same twice
 * (jz_timer_thread_handle) and counts the steps done as the angle's rise
 * (VP_*axis_angel_phase_clear: a fall counts as 0), so the position counts
 * up in either direction, once for two steps, which is what makes the
 * module's step count come out as the steps asked for (assumption: 2:1 is
 * inferred from that, not measured).
 *
 * Assumptions, not in the code: a step takes "the last ramp period * 128 /
 * fclk" (the ms32006's formula; the unit of the periods is not known) and
 * the ramp is not timed; the sequence of 0x00 0x10 ... bits not named
 * above has no effect here. The "position-x" and "position-y" properties
 * are the net steps, clockwise positive.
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

#define TYPE_MOTOR_IIC "motor-iic"
OBJECT_DECLARE_SIMPLE_TYPE(MotorIicState, MOTOR_IIC)

#define MI_NREGS    0x20
#define MI_NWORDS   8
#define MI_POS_Y    0x18
#define MI_POS_X    0x1a

typedef struct MiAxis {
    uint16_t word[MI_NWORDS];
    uint8_t nwords;
    uint8_t hi;
    bool ccw;
    bool run;
    uint32_t left;
    uint32_t done;
    uint16_t angle;
    int64_t pos;
    QEMUTimer *timer;
} MiAxis;

struct MotorIicState {
    I2CSlave parent_obj;

    uint32_t fclk;
    uint8_t reg[MI_NREGS];
    uint8_t pointer;
    bool first;
    MiAxis ax[2];
};

/* axis 0 is X (bank at 0x09), axis 1 is Y (bank at 0x00) */
static unsigned mi_base(int a)
{
    return a ? 0 : 9;
}

static void mi_arm(MotorIicState *s, int a)
{
    MiAxis *x = &s->ax[a];
    int64_t period = (int64_t)MAX(x->word[4], 1) * 128 *
                     NANOSECONDS_PER_SECOND / MAX(s->fclk, 1);

    if (!x->run) {
        timer_del(x->timer);
        return;
    }
    timer_mod(x->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + period);
}

static void mi_tick(MotorIicState *s, int a)
{
    MiAxis *x = &s->ax[a];

    if (!x->run) {
        return;
    }
    x->pos += x->ccw ? -1 : 1;
    x->left--;
    if (++x->done % 2 == 0) {
        x->angle++;
    }
    trace_motor_iic_move(a ? 'y' : 'x', x->pos, x->left);
    if (!x->left) {
        x->run = false;
    }
    mi_arm(s, a);
}

static void mi_tick_x(void *opaque)
{
    mi_tick(opaque, 0);
}

static void mi_tick_y(void *opaque)
{
    mi_tick(opaque, 1);
}

static void mi_word(MotorIicState *s, int a, uint8_t lo)
{
    MiAxis *x = &s->ax[a];
    uint32_t steps;

    if (x->hi & 8) {
        x->nwords = 0;
        memset(x->word, 0, sizeof(x->word));
    }
    if (x->nwords >= MI_NWORDS) {
        return;
    }
    x->word[x->nwords++] = (x->hi & 3) << 8 | lo;
    x->ccw = x->hi & 4;

    if (x->nwords < 7) {
        return;
    }
    steps = x->word[5] * 8 + (x->word[6] | (x->nwords == 8 ?
                                            x->word[7] << 10 : 0));
    if (!x->word[5] && !x->word[6]) {
        steps = 0;
    }
    if (x->nwords == 7 && steps) {
        return;
    }
    x->run = steps != 0;
    x->left = steps;
    x->done = 0;
    trace_motor_iic_table(a ? 'y' : 'x', x->ccw, steps);
    mi_arm(s, a);
}

static void mi_write(MotorIicState *s, unsigned addr, uint8_t v)
{
    addr &= MI_NREGS - 1;
    s->reg[addr] = v;
    trace_motor_iic_write(addr, v);
    for (int a = 0; a < 2; a++) {
        unsigned b = mi_base(a);

        if (addr == b + 7) {
            s->ax[a].hi = v;
        } else if (addr == b + 8) {
            mi_word(s, a, v);
        }
    }
}

static uint8_t mi_read(MotorIicState *s, unsigned addr)
{
    addr &= MI_NREGS - 1;
    for (int a = 0; a < 2; a++) {
        unsigned p = a ? MI_POS_Y : MI_POS_X;

        if (addr == p) {
            return s->ax[a].angle >> 8;
        }
        if (addr == p + 1) {
            return s->ax[a].angle & 0xff;
        }
    }
    return s->reg[addr];
}

static int mi_event(I2CSlave *i2c, enum i2c_event event)
{
    if (event == I2C_START_SEND) {
        MOTOR_IIC(i2c)->first = true;
    }
    return 0;
}

static uint8_t mi_recv(I2CSlave *i2c)
{
    MotorIicState *s = MOTOR_IIC(i2c);

    return mi_read(s, s->pointer++);
}

static int mi_send(I2CSlave *i2c, uint8_t data)
{
    MotorIicState *s = MOTOR_IIC(i2c);

    if (s->first) {
        s->pointer = data;
        s->first = false;
    } else {
        mi_write(s, s->pointer++, data);
    }
    return 0;
}

static void mi_get_pos(Object *obj, Visitor *v, const char *name,
                       void *opaque, Error **errp)
{
    int64_t pos = MOTOR_IIC(obj)->ax[GPOINTER_TO_INT(opaque)].pos;

    visit_type_int(v, name, &pos, errp);
}

static void mi_init(Object *obj)
{
    qdev_prop_set_uint8(DEVICE(obj), "address", 0x10);
    object_property_add(obj, "position-x", "int", &int_type_info, mi_get_pos,
                        NULL, NULL, GINT_TO_POINTER(0));
    object_property_add(obj, "position-y", "int", &int_type_info, mi_get_pos,
                        NULL, NULL, GINT_TO_POINTER(1));
}

static void mi_realize(DeviceState *dev, Error **errp)
{
    MotorIicState *s = MOTOR_IIC(dev);

    s->ax[0].timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, mi_tick_x, s);
    s->ax[1].timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, mi_tick_y, s);
}

static void mi_reset_hold(Object *obj, ResetType type)
{
    MotorIicState *s = MOTOR_IIC(obj);

    memset(s->reg, 0, sizeof(s->reg));
    s->pointer = 0;
    s->first = true;
    for (int a = 0; a < 2; a++) {
        MiAxis *x = &s->ax[a];
        QEMUTimer *t = x->timer;

        timer_del(t);
        memset(x, 0, sizeof(*x));
        x->timer = t;
    }
}

static const Property mi_props[] = {
    DEFINE_PROP_UINT32("fclk", MotorIicState, fclk, 24000000),
};

static const VMStateDescription vmstate_mi_axis = {
    .name = "motor-iic-axis",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT16_ARRAY(word, MiAxis, MI_NWORDS),
        VMSTATE_UINT8(nwords, MiAxis),
        VMSTATE_UINT8(hi, MiAxis),
        VMSTATE_BOOL(ccw, MiAxis),
        VMSTATE_BOOL(run, MiAxis),
        VMSTATE_UINT32(left, MiAxis),
        VMSTATE_UINT32(done, MiAxis),
        VMSTATE_UINT16(angle, MiAxis),
        VMSTATE_INT64(pos, MiAxis),
        VMSTATE_TIMER_PTR(timer, MiAxis),
        VMSTATE_END_OF_LIST()
    },
};

static const VMStateDescription vmstate_mi = {
    .name = TYPE_MOTOR_IIC,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_I2C_SLAVE(parent_obj, MotorIicState),
        VMSTATE_UINT8_ARRAY(reg, MotorIicState, MI_NREGS),
        VMSTATE_UINT8(pointer, MotorIicState),
        VMSTATE_BOOL(first, MotorIicState),
        VMSTATE_STRUCT_ARRAY(ax, MotorIicState, 2, 1, vmstate_mi_axis,
                             MiAxis),
        VMSTATE_END_OF_LIST()
    },
};

static void mi_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    I2CSlaveClass *k = I2C_SLAVE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->realize = mi_realize;
    dc->vmsd = &vmstate_mi;
    dc->desc = "two-axis stepper driver of the vendor motor_iic.ko";
    device_class_set_props(dc, mi_props);
    set_bit(DEVICE_CATEGORY_MISC, dc->categories);
    rc->phases.hold = mi_reset_hold;
    k->event = mi_event;
    k->recv = mi_recv;
    k->send = mi_send;
}

static const TypeInfo mi_info = {
    .name = TYPE_MOTOR_IIC,
    .parent = TYPE_I2C_SLAVE,
    .instance_size = sizeof(MotorIicState),
    .instance_init = mi_init,
    .class_init = mi_class_init,
};

static void mi_register_types(void)
{
    type_register_static(&mi_info);
}

type_init(mi_register_types)
