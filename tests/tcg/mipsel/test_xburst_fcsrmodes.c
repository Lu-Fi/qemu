/*
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * What FCSR.NAN2008, ABS2008 and MAC2008 change on XBurst1 (T21N and T31X
 * measured, run with -cpu XBurstR2): NAN2008 selects the 754-2008 default
 * NaN, NaN quieting and the 754-2008 float to integer results, ABS2008 makes
 * ABS.fmt/NEG.fmt bit operations, MAC2008 fuses COP1X MADD.
 */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#define NAN2008 0x00040000u
#define ABS2008 0x00080000u
#define MAC2008 0x00100000u
#define FLAG_V  0x00000040u

static uint32_t bits(float f)
{
    union { float f; uint32_t u; } v = { .f = f };
    return v.u;
}

static float fl(uint32_t u)
{
    union { float f; uint32_t u; } v = { .u = u };
    return v.f;
}

static void setfcsr(uint32_t v)
{
    asm volatile("ctc1 %0, $31" : : "r"(v));
}

static uint32_t getfcsr(void)
{
    uint32_t r;

    asm volatile("cfc1 %0, $31" : "=r"(r));
    return r;
}

static uint32_t add_s(uint32_t a, uint32_t b)
{
    float r, x = fl(a), y = fl(b);

    asm volatile("add.s %0, %1, %2" : "=f"(r) : "f"(x), "f"(y));
    return bits(r);
}

static uint32_t abs_s(uint32_t a)
{
    float r, x = fl(a);

    asm volatile("abs.s %0, %1" : "=f"(r) : "f"(x));
    return bits(r);
}

static uint32_t neg_s(uint32_t a)
{
    float r, x = fl(a);

    asm volatile("neg.s %0, %1" : "=f"(r) : "f"(x));
    return bits(r);
}

static uint32_t cvt_w_s(uint32_t a)
{
    float x = fl(a);
    float r;

    asm volatile("cvt.w.s %0, %1" : "=f"(r) : "f"(x));
    return bits(r);
}

static uint32_t madd_s(uint32_t a, uint32_t b, uint32_t c)
{
    float r, x = fl(a), y = fl(b), z = fl(c);

    asm volatile("madd.s %0, %1, %2, %3" : "=f"(r) : "f"(x), "f"(y), "f"(z));
    return bits(r);
}

static int fails;

static void check(const char *what, uint32_t mode, uint32_t got, uint32_t want)
{
    if (got != want) {
        printf("FCSR mode %05x: %s %08x, want %08x\n", mode >> 16,
               what, got, want);
        fails++;
    }
}

int main(void)
{
    for (uint32_t m = 0; m < 8; m++) {
        uint32_t mode = (m & 1 ? NAN2008 : 0) | (m & 2 ? ABS2008 : 0) |
                        (m & 4 ? MAC2008 : 0);
        bool nan = mode & NAN2008, abs = mode & ABS2008, mac = mode & MAC2008;
        uint32_t dnan = nan ? 0x7fc00000u : 0x7fbfffffu;

        setfcsr(mode);
        check("inf-inf", mode, add_s(0x7f800000, 0xff800000), dnan);
        /* 0x7fa00000: quiet in legacy mode, signalling in 2008 */
        check("sNaN+1", mode, add_s(0x7fa00000, 0x3f800000),
              nan ? 0x7fc00000u : 0x7fa00000u);

        setfcsr(mode);
        check("abs qNaN", mode, abs_s(0x7fc00000), abs ? 0x7fc00000u : dnan);
        check("V flag of abs", mode, getfcsr() & FLAG_V, abs ? 0 : FLAG_V);
        setfcsr(mode);
        check("neg qNaN", mode, neg_s(0x7fc00000), abs ? 0xffc00000u : dnan);
        check("V flag of neg", mode, getfcsr() & FLAG_V, abs ? 0 : FLAG_V);
        check("neg 1.0", mode, neg_s(0x3f800000), 0xbf800000u);

        setfcsr(mode);
        check("cvt.w -3e9", mode, cvt_w_s(0xcf32d05e),
              nan ? 0x80000000u : 0x7fffffffu);
        check("cvt.w 3e9", mode, cvt_w_s(0x4f32d05e), 0x7fffffffu);
        check("cvt.w NaN", mode, cvt_w_s(0x7fc00000), nan ? 0 : 0x7fffffffu);
        check("cvt.w 1.5", mode, cvt_w_s(0x3fc00000), 2);

        setfcsr(mode);
        check("madd", mode, madd_s(0xbf801000, 0x3f800800, 0x3f800800),
              mac ? 0x33800000u : 0);
    }
    return fails != 0;
}
