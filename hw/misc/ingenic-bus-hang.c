/*
 * Ingenic SoCs: an access that never completes
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "hw/core/cpu.h"
#include "system/cpus.h"
#include "hw/misc/ingenic-bus-hang.h"

static NotifierList hang_notifiers =
    NOTIFIER_LIST_INITIALIZER(hang_notifiers);

void ingenic_bus_hang_add_notifier(Notifier *n)
{
    notifier_list_add(&hang_notifiers, n);
}

static void ingenic_stop_cpus(void)
{
    CPUState *cpu;

    CPU_FOREACH(cpu) {
        cpu->stop = true;
        qemu_cpu_kick(cpu);
    }
    cpu_stop_current();
    notifier_list_notify(&hang_notifiers, NULL);
}

void ingenic_bus_hang(const char *who, hwaddr addr, bool write)
{
    qemu_log_mask(LOG_GUEST_ERROR, "%s: %s of 0x%" HWADDR_PRIx
                  " hangs the bus; only a reset recovers\n",
                  who, write ? "write" : "read", addr);
    ingenic_stop_cpus();
}

void ingenic_soc_stall(const char *who, const char *why)
{
    qemu_log_mask(LOG_GUEST_ERROR, "%s: %s: the SoC stalls; only a reset "
                  "recovers\n", who, why);
    ingenic_stop_cpus();
}

bool ingenic_clock_over(const char *who, const char *block, uint64_t hz,
                        uint64_t max_hz, bool hang, bool *logged,
                        hwaddr addr, bool write)
{
    if (!hz || hz <= max_hz) {
        return false;
    }
    if (!*logged) {
        *logged = true;
        qemu_log_mask(LOG_GUEST_ERROR,
                      "%s: %s of 0x%" HWADDR_PRIx " with the %s clock at "
                      "%" PRIu64 " kHz, above the %" PRIu64 " kHz the part "
                      "takes%s\n", who, write ? "write" : "read", addr,
                      block, hz / 1000, max_hz / 1000,
                      hang ? "; hangs the bus" : "");
    }
    if (hang) {
        ingenic_bus_hang(who, addr, write);
    }
    return hang;
}
