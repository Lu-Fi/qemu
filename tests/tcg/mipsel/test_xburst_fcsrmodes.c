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

static void check(const char *what, uint32_t mode, uint64_t got, uint64_t want)
{
    if (got != want) {
        printf("FCSR mode %05x: %s %llx, want %llx\n", mode >> 16,
               what, (unsigned long long)got, (unsigned long long)want);
        fails++;
    }
}


/*
 * NaN payload handling (T31X measured, FCSR written per case). Operands: A,
 * B and C carry the payloads 0x111, 0x222 and 0x333; S is a signalling NaN.
 * Two quiet NaNs give the first, a signalling one gives the default NaN
 * whichever operand it is, and the double conversions shift the payload.
 */
#define DEF_BIN(name, insn)                                             \
static uint64_t name(uint64_t a, uint64_t b)                            \
{                                                                       \
    uint64_t r;                                                         \
                                                                        \
    asm volatile("ldc1 $f2, 0(%1)\n\t ldc1 $f4, 0(%2)\n\t" insn         \
                 "\n\t sdc1 $f0, 0(%0)"                                  \
                 : : "r"(&r), "r"(&a), "r"(&b) : "$f0", "$f2", "$f4",   \
                   "memory");                                           \
    return r;                                                           \
}

DEF_BIN(add_d, "add.d $f0, $f2, $f4")
DEF_BIN(mul_d, "mul.d $f0, $f2, $f4")
DEF_BIN(div_d, "div.d $f0, $f2, $f4")
DEF_BIN(sqrt_d, "sqrt.d $f0, $f2")
DEF_BIN(cvt_d_s, "cvt.d.s $f0, $f2")

static uint64_t cvt_s_d(uint64_t a, uint64_t unused)
{
    uint32_t r;

    asm volatile("ldc1 $f2, 0(%1)\n\t cvt.s.d $f0, $f2\n\t swc1 $f0, 0(%0)"
                 : : "r"(&r), "r"(&a) : "$f0", "$f2", "memory");
    return r;
}

static uint64_t madd3_d(uint64_t fs, uint64_t ft, uint64_t fr)
{
    uint64_t r;

    asm volatile("ldc1 $f2, 0(%1)\n\t ldc1 $f4, 0(%2)\n\t ldc1 $f6, 0(%3)\n\t"
                 "madd.d $f0, $f6, $f2, $f4\n\t sdc1 $f0, 0(%0)"
                 : : "r"(&r), "r"(&fs), "r"(&ft), "r"(&fr)
                 : "$f0", "$f2", "$f4", "$f6", "memory");
    return r;
}

static uint64_t madd3_s(uint64_t fs, uint64_t ft, uint64_t fr)
{
    uint32_t r;
    uint32_t a = fs, b = ft, c = fr;

    asm volatile("lwc1 $f2, 0(%1)\n\t lwc1 $f4, 0(%2)\n\t lwc1 $f6, 0(%3)\n\t"
                 "madd.s $f0, $f6, $f2, $f4\n\t swc1 $f0, 0(%0)"
                 : : "r"(&r), "r"(&a), "r"(&b), "r"(&c)
                 : "$f0", "$f2", "$f4", "$f6", "memory");
    return r;
}

#define DEF_BIN_S(name, insn)                                           \
static uint64_t name(uint64_t a64, uint64_t b64)                        \
{                                                                       \
    uint32_t r, a = a64, b = b64;                                       \
                                                                        \
    asm volatile("lwc1 $f2, 0(%1)\n\t lwc1 $f4, 0(%2)\n\t" insn         \
                 "\n\t swc1 $f0, 0(%0)"                                  \
                 : : "r"(&r), "r"(&a), "r"(&b) : "$f0", "$f2", "$f4",   \
                   "memory");                                           \
    return r;                                                           \
}

DEF_BIN_S(add_s2, "add.s $f0, $f2, $f4")
DEF_BIN_S(mul_s2, "mul.s $f0, $f2, $f4")
DEF_BIN_S(div_s2, "div.s $f0, $f2, $f4")
DEF_BIN_S(sqrt_s2, "sqrt.s $f0, $f2")

typedef uint64_t (*binop)(uint64_t, uint64_t);

static void payload(bool nan2008)
{
    static const binop ops_s[] = { add_s2, mul_s2, div_s2 };
    static const binop ops_d[] = { add_d, mul_d, div_d };
    static const char *const names[] = { "add", "mul", "div" };
    uint32_t mode = nan2008 ? NAN2008 : 0;
    uint32_t qb = nan2008 ? 0x7fc00000u : 0x7fa00000u;
    uint32_t sb = nan2008 ? 0x7fa00000u : 0x7fc00000u;
    uint32_t dflt = nan2008 ? 0x7fc00000u : 0x7fbfffffu;
    uint64_t qd = nan2008 ? 0x7ff8000000000000ull : 0x7ff4000000000000ull;
    uint64_t sd = nan2008 ? 0x7ff4000000000000ull : 0x7ff8000000000000ull;
    uint64_t ddflt = nan2008 ? 0x7ff8000000000000ull : 0x7ff7ffffffffffffull;
    uint64_t one_d = 0x3ff0000000000000ull;

    for (int dbl = 0; dbl < 2; dbl++) {
        uint64_t A = dbl ? qd | 0x111 : qb | 0x111;
        uint64_t B = dbl ? qd | 0x222 : qb | 0x222;
        uint64_t C = dbl ? qd | 0x333 : qb | 0x333;
        uint64_t S = dbl ? sd | 0x111 : sb | 0x111;
        uint64_t D = dbl ? ddflt : dflt;
        uint64_t one = dbl ? one_d : 0x3f800000u;

        for (int i = 0; i < 3; i++) {
            binop f = dbl ? ops_d[i] : ops_s[i];
            char w[32];

            setfcsr(mode);
            snprintf(w, sizeof(w), "%s%s qq", names[i], dbl ? ".d" : ".s");
            check(w, mode, f(A, B), A);
            check(w, mode, f(B, A), B);
            check(w, mode, f(A, one), A);
            check(w, mode, f(one, B), B);
            snprintf(w, sizeof(w), "%s%s sq", names[i], dbl ? ".d" : ".s");
            check(w, mode, f(S, B), D);
            snprintf(w, sizeof(w), "%s%s qs", names[i], dbl ? ".d" : ".s");
            check(w, mode, f(A, S), D);
            snprintf(w, sizeof(w), "%s%s ss", names[i], dbl ? ".d" : ".s");
            check(w, mode, f(S, S), D);
        }
        setfcsr(mode);
        check("sqrt q", mode, dbl ? sqrt_d(A, 0) : sqrt_s2(A, 0), A);
        setfcsr(mode);
        if (dbl) {
            check("madd.d qq", mode, madd3_d(A, B, one), A);
            check("madd.d sq", mode, madd3_d(S, B, one), D);
            check("madd.d qs", mode, madd3_d(A, S, one), D);
            check("madd.d ss", mode, madd3_d(S, S, one), D);
            check("madd.d qq+c", mode, madd3_d(A, B, C), A);
        } else {
            check("madd.s qq", mode, madd3_s(A, B, one), A);
            check("madd.s sq", mode, madd3_s(S, B, one), D);
            check("madd.s qs", mode, madd3_s(A, S, one), D);
            check("madd.s ss", mode, madd3_s(S, S, one), D);
            check("madd.s qq+c", mode, madd3_s(A, B, C), A);
        }
    }
    setfcsr(mode);
    check("cvt.d.s q", mode, cvt_d_s(qb | 0x111, 0),
          nan2008 ? 0x7ff8002220000000ull : 0x7ff4002220000000ull);
    check("cvt.d.s s", mode, cvt_d_s(sb | 0x111, 0),
          nan2008 ? 0x7ff8000000000000ull : 0x7ff7ffffffffffffull);
    check("cvt.s.d q", mode, cvt_s_d(qd | 0x111, 0),
          nan2008 ? 0x7fc00000u : 0x7fa00000u);
    check("cvt.s.d s", mode, cvt_s_d(sd | 0x111, 0),
          nan2008 ? 0x7fc00000u : 0x7fbfffffu);
}

int main(void)
{
    payload(false);
    payload(true);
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
