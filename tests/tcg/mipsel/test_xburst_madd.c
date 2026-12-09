/*
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * COP1X MADD/MSUB/NMADD/NMSUB round once on XBurst1 while FCSR.MAC2008 is
 * set (measured on a T31X, run with -cpu XBurstR2) and twice, product then
 * sum, with it clear and on other MIPS FPUs. Build with -DFUSED=1 for a CPU
 * where MAC2008 is writable and selects the single rounding, and -DNO_PS
 * for a CPU without paired single.
 */
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static uint64_t op_a, op_b, op_c, op_r;

#define DEF(fn, ld, st, insn)                                           \
static void fn(void)                                                    \
{                                                                       \
    asm volatile(".set push\n\t.set noreorder\n\t"                      \
                 ld " $f2, 0(%0)\n\t"                                   \
                 ld " $f4, 0(%1)\n\t"                                   \
                 ld " $f6, 0(%2)\n\t"                                   \
                 insn "\n\t"                                            \
                 st " $f0, 0(%3)\n\t"                                   \
                 ".set pop"                                             \
                 : : "r"(&op_a), "r"(&op_b), "r"(&op_c), "r"(&op_r)     \
                 : "$f0", "$f1", "$f2", "$f3", "$f4", "$f5", "$f6",     \
                   "$f7", "memory");                                    \
}

DEF(madd_s, "lwc1", "swc1", "madd.s $f0, $f6, $f2, $f4")
DEF(msub_s, "lwc1", "swc1", "msub.s $f0, $f6, $f2, $f4")
DEF(nmadd_s, "lwc1", "swc1", "nmadd.s $f0, $f6, $f2, $f4")
DEF(nmsub_s, "lwc1", "swc1", "nmsub.s $f0, $f6, $f2, $f4")
DEF(madd_d, "ldc1", "sdc1", "madd.d $f0, $f6, $f2, $f4")
DEF(msub_d, "ldc1", "sdc1", "msub.d $f0, $f6, $f2, $f4")
DEF(nmadd_d, "ldc1", "sdc1", "nmadd.d $f0, $f6, $f2, $f4")
DEF(nmsub_d, "ldc1", "sdc1", "nmsub.d $f0, $f6, $f2, $f4")
#ifndef NO_PS
DEF(madd_ps, "ldc1", "sdc1", "madd.ps $f0, $f6, $f2, $f4")
DEF(msub_ps, "ldc1", "sdc1", "msub.ps $f0, $f6, $f2, $f4")
DEF(nmadd_ps, "ldc1", "sdc1", "nmadd.ps $f0, $f6, $f2, $f4")
DEF(nmsub_ps, "ldc1", "sdc1", "nmsub.ps $f0, $f6, $f2, $f4")
#endif

/* a = b = 1 + 2^-12: a * b = 1 + 2^-11 + 2^-24, the last term is rounded off */
#define A_S   0x3f800800u
#define C_S   0xbf801000u   /* -(1 + 2^-11) */
#define NC_S  0x3f801000u   /* 1 + 2^-11 */
#define Z_S   0x00000000u
#define NZ_S  0x80000000u
#define TINY_S 0x33800000u  /* 2^-24 */
#define NTINY_S 0xb3800000u
/* a = b = 1 + 2^-27: a * b = 1 + 2^-26 + 2^-54 */
#define A_D   0x3ff0000002000000ull
#define C_D   0xbff0000004000000ull
#define NC_D  0x3ff0000004000000ull
#define TINY_D 0x3c90000000000000ull  /* 2^-54 */
#define NTINY_D 0xbc90000000000000ull
#define Z_D   0ull
#define NZ_D  0x8000000000000000ull

#define PS(h, l) (((uint64_t)(h) << 32) | (l))

struct check {
    const char *name;
    void (*fn)(void);
    uint64_t a, b, c, fused, unfused;
};

static const struct check checks[] = {
    { "madd.s", madd_s, A_S, A_S, C_S, TINY_S, Z_S },
    { "msub.s", msub_s, A_S, A_S, NC_S, TINY_S, Z_S },
    { "nmadd.s", nmadd_s, A_S, A_S, C_S, NTINY_S, NZ_S },
    { "nmsub.s", nmsub_s, A_S, A_S, NC_S, NTINY_S, NZ_S },
    { "madd.d", madd_d, A_D, A_D, C_D, TINY_D, Z_D },
    { "msub.d", msub_d, A_D, A_D, NC_D, TINY_D, Z_D },
    { "nmadd.d", nmadd_d, A_D, A_D, C_D, NTINY_D, NZ_D },
    { "nmsub.d", nmsub_d, A_D, A_D, NC_D, NTINY_D, NZ_D },
#ifndef NO_PS
    { "madd.ps", madd_ps, PS(A_S, A_S), PS(A_S, A_S), PS(C_S, C_S),
      PS(TINY_S, TINY_S), PS(Z_S, Z_S) },
    { "msub.ps", msub_ps, PS(A_S, A_S), PS(A_S, A_S), PS(NC_S, NC_S),
      PS(TINY_S, TINY_S), PS(Z_S, Z_S) },
    { "nmadd.ps", nmadd_ps, PS(A_S, A_S), PS(A_S, A_S), PS(C_S, C_S),
      PS(NTINY_S, NTINY_S), PS(NZ_S, NZ_S) },
    { "nmsub.ps", nmsub_ps, PS(A_S, A_S), PS(A_S, A_S), PS(NC_S, NC_S),
      PS(NTINY_S, NTINY_S), PS(NZ_S, NZ_S) },
#endif
};

int main(void)
{
    int fails = 0;
    uint32_t fcsr0;

    /* User emulation starts processes as the vendor kernel does */
    asm volatile("cfc1 %0, $31" : "=r"(fcsr0));
#ifdef FUSED
    if (!(fcsr0 & (1u << 20))) {
        printf("FCSR %08x starts with MAC2008 clear\n", fcsr0);
        fails++;
    }
#else
    if (fcsr0 & (1u << 20)) {
        printf("FCSR %08x starts with MAC2008 set\n", fcsr0);
        fails++;
    }
#endif

    for (int mac = 0; mac < 2; mac++) {
        uint32_t fcsr;

        asm volatile("cfc1 %0, $31" : "=r"(fcsr));
        fcsr = (fcsr & ~(1u << 20)) | ((uint32_t)mac << 20);
        asm volatile("ctc1 %0, $31" : : "r"(fcsr));
        for (unsigned i = 0; i < sizeof(checks) / sizeof(checks[0]); i++) {
            const struct check *c = &checks[i];
            uint64_t r, want;

            op_a = c->a;
            op_b = c->b;
            op_c = c->c;
            op_r = 0;
            c->fn();
            r = strstr(c->name, ".s") ? (uint32_t)op_r : op_r;
#ifdef FUSED
            want = mac ? c->fused : c->unfused;
#else
            want = c->unfused;
#endif
            if (r != want) {
                printf("MAC2008=%d %s gave %llx, expected %llx\n", mac,
                       c->name, (unsigned long long)r,
                       (unsigned long long)want);
                fails++;
            }
        }
    }
    return fails ? 1 : 0;
}
