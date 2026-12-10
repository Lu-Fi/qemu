/*
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * FCSR.ABS2008, NAN2008 and MAC2008 on the Ingenic XBurst1 cores (T31X
 * measured): all three are writable. Emulating the vendor 3.10 kernel, user
 * mode starts every process with all three set.
 */
#include <stdint.h>
#include <stdio.h>

#define BITS 0x001c0000

static uint32_t rw(uint32_t v)
{
    uint32_t r;

    asm volatile("ctc1 %1, $31\n\tcfc1 %0, $31" : "=r"(r) : "r"(v));
    return r;
}

int main(void)
{
    static const uint32_t v[] = { 0, 0x00040000, 0x00080000, 0x00100000, BITS };
    uint32_t fcsr, fir;
    int fails = 0;

    asm volatile("cfc1 %0, $31" : "=r"(fcsr));
    asm volatile("cfc1 %0, $0" : "=r"(fir));
    if ((fcsr & BITS) != BITS) {
        printf("FCSR %08x starts without all of bits 18-20\n", fcsr);
        fails++;
    }
    if (fir != 0x00b70000) {
        printf("FIR %08x\n", fir);
        fails++;
    }
    for (unsigned i = 0; i < sizeof(v) / sizeof(v[0]); i++) {
        uint32_t r = rw(v[i]);

        if ((r & BITS) != v[i]) {
            printf("wrote %08x, read %08x\n", v[i], r);
            fails++;
        }
    }
    return fails != 0;
}
