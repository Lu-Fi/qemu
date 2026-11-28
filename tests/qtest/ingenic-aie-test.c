/*
 * QTest testcase for the Ingenic AIE vector instructions the SDK 2.1.0
 * libraries add: andw, minub, ceqb, cltub, pceqzb, pcneb, ftruncsw, pfirst,
 * psif, bshli, bshri and gshufwb_2
 *
 * A guest program on a virt machine with the T32Pro's core runs one block
 * of pre-encoded words per case: it loads the case's three vectors and
 * three predicates, runs the instruction, and stores vp3, pr1 to pr3 and a0
 * back. The test compares what it gets with a C model of the instruction,
 * which is what the compiler's RTL says for andw, minub, ceqb, cltub,
 * pceqzb, pcneb and ftruncsw; pfirst, psif, bshli, bshri and gshufwb_2 are
 * what the vendor's kernels' use of them implies (see the helper's
 * comments), which these cases pin down.
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "libqtest.h"

#define CODE_PA     0x80000000
#define TABLE_PA    0x80100000
#define HDR_GO      0
#define HDR_DONE    4
#define HDR_SIZE    0x1000
#define REC_SIZE    0x100
#define DONE_MAGIC  0x600d

/* a case's record: what the guest loads and what it stores */
#define R_V1        0x00
#define R_V2        0x10
#define R_V3        0x20
#define R_P1        0x40
#define R_P2        0x42
#define R_P3        0x44
#define R_OV        0x60
#define R_OP1       0x70
#define R_OP2       0x72
#define R_OP3       0x74
#define R_OA0       0x78
/* the guest's s0 points here in the record, so the offsets reach */
#define S0_OFF      0x60

enum { S0 = 8, T0 = 5, S1 = 9, A0 = 10 };
enum { KIND_VEC, KIND_PRED, KIND_GPR };

typedef struct {
    const char *name;
    uint32_t insn;
    int kind;
    uint8_t v1[16], v2[16], v3[16];
    uint16_t p1, p2, p3;
    uint8_t want_v[16];
    uint16_t want_p1;
    uint32_t want_a0;
} Case;

#define OPC0        0x0b
#define OPC1        0x2b

/* vd, vs1, vs2 and pg in the usual places */
static uint32_t enc_vv(uint32_t top5, uint32_t f3, uint32_t opc, int vd,
                       int vs1, int vs2, int pg)
{
    return top5 << 27 | pg << 25 | vs2 << 20 | vs1 << 15 | f3 << 12 |
           vd << 7 | opc;
}

static uint32_t enc_vvn(uint32_t top7, int vd, int vs1, int vs2)
{
    return top7 << 25 | vs2 << 20 | vs1 << 15 | 5 << 12 | vd << 7 | OPC1;
}

static uint32_t lax(int vd, int idx)
{
    return 0x58 << 24 | (idx & 31) << 20 | S0 << 15 | 5 << 12 | vd << 7 | OPC0;
}

static uint32_t sax(int vd, int idx)
{
    return 0xd8 << 24 | vd << 20 | S0 << 15 | 5 << 12 | (idx & 31) << 7 | OPC0;
}

static uint32_t pld(int pd, int idx)
{
    return 0x29 << 25 | (idx & 31) << 20 | S0 << 15 | 5 << 12 | pd << 7 | OPC1;
}

static uint32_t psd(int pd, int idx)
{
    return 0x2a << 25 | pd << 20 | S0 << 15 | 5 << 12 | (idx & 31) << 7 | OPC1;
}

static uint32_t sw(int rs2, int base, int off)
{
    return (off >> 5 & 0x7f) << 25 | rs2 << 20 | base << 15 | 2 << 12 |
           (off & 31) << 7 | 0x23;
}

static uint32_t lui(int rd, uint32_t imm20)
{
    return imm20 << 12 | rd << 7 | 0x37;
}

static uint32_t addi(int rd, int rs1, int imm)
{
    return (imm & 0xfff) << 20 | rs1 << 15 | rd << 7 | 0x13;
}

static uint32_t lw(int rd, int base, int off)
{
    return (off & 0xfff) << 20 | base << 15 | 2 << 12 | rd << 7 | 0x03;
}

static uint32_t beq(int rs1, int rs2, int off)
{
    return (off >> 12 & 1) << 31 | (off >> 5 & 0x3f) << 25 | rs2 << 20 |
           rs1 << 15 | (off >> 1 & 15) << 8 | (off >> 11 & 1) << 7 | 0x63;
}

/* the new instructions: vd 3 is the result, vp1 and vp2 the operands */
static uint32_t i_andw(int pg)
{
    return enc_vv(0x0e, 5, OPC0, 3, 1, 2, pg);
}

static uint32_t i_minub(int pg)
{
    return enc_vv(0x08, 3, OPC1, 3, 1, 2, pg);
}

static uint32_t i_pcneb(int pg)
{
    return enc_vv(0x1b, 0, OPC1, 0, 1, 2, pg) | 1 << 7;
}

static uint32_t i_pceqzb(int pg)
{
    return enc_vv(0x1c, 4, OPC1, 0, 1, 1, pg) | 3 << 10 | 1 << 7;
}

static uint32_t i_ftruncsw(int pg)
{
    return enc_vv(0x0d, 5, OPC1, 3, 1, 0x16, pg);
}

static uint32_t i_pfirst(int ps, int pg)
{
    return enc_vv(0x0e, 5, OPC1, A0, ps, 0x1f, pg);
}

static uint32_t i_psif(int ps, int pg)
{
    return enc_vv(0x0e, 5, OPC1, 1, ps, 0x19, pg);
}

static uint32_t i_bsh(bool right, int imm, int pg)
{
    return enc_vv(right ? 0x1a : 0x18, 2, OPC0, 3, imm, 2, pg);
}

static uint32_t i_gshufwb_2(int imm, int pg)
{
    return enc_vv(0x1e | imm, 3, OPC0, 3, 1, 2, pg);
}

static Case cases[256];
static int ncases;

static Case *add(const char *name, uint32_t insn, int kind)
{
    Case *c = &cases[ncases++];

    g_assert(ncases <= ARRAY_SIZE(cases));
    c->name = name;
    c->insn = insn;
    c->kind = kind;
    return c;
}

static uint32_t rnd_state = 0x12345;

static uint32_t rnd(void)
{
    rnd_state = rnd_state * 1664525 + 1013904223;
    return rnd_state >> 8;
}

/* the inputs: random bytes, with equal and zero bytes where a compare looks */
static void fill(Case *c, bool pattern)
{
    for (int i = 0; i < 16; i++) {
        c->v1[i] = rnd();
        c->v2[i] = (i & 3) == 1 ? c->v1[i] : rnd();
        c->v3[i] = rnd();
        if (pattern && i % 5 == 0) {
            c->v1[i] = 0;
        }
        if (pattern && i % 7 == 0) {
            c->v2[i] = c->v1[i] ? c->v1[i] + 1 : 0;
        }
    }
    c->p1 = rnd();
    c->p2 = rnd();
    c->p3 = rnd();
}

/* the byte elements the predicate pg (0: all) enables */
static uint16_t pred_of(const Case *c, int pg)
{
    return pg == 0 ? 0xffff : pg == 1 ? c->p1 : pg == 2 ? c->p2 : c->p3;
}

static void merge_bytes(Case *c, const uint8_t *r, int esz, int pg)
{
    uint16_t pm = pred_of(c, pg);

    memcpy(c->want_v, c->v3, 16);
    for (int i = 0; i < 16 >> esz; i++) {
        if (pm >> i & 1) {
            memcpy(c->want_v + (i << esz), r + (i << esz), 1 << esz);
        }
    }
}

static void gen_vec_cases(void)
{
    static const int pgs[] = { 0, 2 };
    uint8_t r[16];
    Case *c;

    for (int k = 0; k < ARRAY_SIZE(pgs); k++) {
        int pg = pgs[k];

        c = add(pg ? "andw pg" : "andw", i_andw(pg), KIND_VEC);
        fill(c, false);
        for (int i = 0; i < 16; i++) {
            r[i] = c->v1[i] & c->v2[i];
        }
        merge_bytes(c, r, 2, pg);

        c = add(pg ? "minub pg" : "minub", i_minub(pg), KIND_VEC);
        fill(c, false);
        for (int i = 0; i < 16; i++) {
            r[i] = MIN(c->v1[i], c->v2[i]);
        }
        merge_bytes(c, r, 0, pg);
    }

    /* the compares set bytes to 0xff or 0, never merge */
    c = add("ceqb", enc_vvn(0x10, 3, 1, 2), KIND_VEC);
    fill(c, true);
    for (int i = 0; i < 16; i++) {
        c->want_v[i] = c->v1[i] == c->v2[i] ? 0xff : 0;
    }
    c = add("cltub", enc_vvn(0x0c, 3, 1, 2), KIND_VEC);
    fill(c, true);
    c->v1[3] = 0x80;
    c->v2[3] = 0x7f;
    c->v1[4] = 0x7f;
    c->v2[4] = 0x80;
    c->v1[6] = 0xff;
    c->v2[6] = 0xff;
    for (int i = 0; i < 16; i++) {
        c->want_v[i] = c->v1[i] < c->v2[i] ? 0xff : 0;
    }
}

static void put_f(uint8_t *v, int i, float f)
{
    uint32_t u;

    memcpy(&u, &f, 4);
    stl_le_p(v + 4 * i, u);
}

static void gen_ftrunc(void)
{
    static const float in[][4] = {
        { 1.9f, -1.9f, -0.5f, 123456.75f },
        { 2147483520.0f, -2147483648.0f, 0.99999994f, -0.0f },
        { 2147483648.0f, 1e20f, -1e20f, 0.0f },
    };
    uint8_t r[16];
    Case *c;

    for (int k = 0; k < ARRAY_SIZE(in); k++) {
        c = add("ftruncsw", i_ftruncsw(0), KIND_VEC);
        fill(c, false);
        for (int i = 0; i < 4; i++) {
            double d = in[k][i];
            int64_t t;

            put_f(c->v1, i, in[k][i]);
            /* saturating: GCC's fix, softfloat's and RISC-V's conversion */
            t = d >= 2147483648.0 ? INT32_MAX : d <= -2147483648.0 ?
                INT32_MIN : (int64_t)d;
            stl_le_p(c->want_v + 4 * i, (int32_t)t);
        }
    }
    /* NaN gives INT32_MAX and -inf INT32_MIN; word 1 is left out by pg */
    c = add("ftruncsw nan pg", i_ftruncsw(2), KIND_VEC);
    fill(c, false);
    c->p2 = 0x0d;
    put_f(c->v1, 0, 3.5f);
    stl_le_p(c->v1 + 4, 0x7fc00000);
    stl_le_p(c->v1 + 8, 0xff800000);
    put_f(c->v1, 3, 9.0f);
    memcpy(r, c->v3, 16);
    stl_le_p(r, 3);
    stl_le_p(r + 8, 0x80000000);
    stl_le_p(r + 12, 9);
    memcpy(c->want_v, r, 16);
    c = add("ftruncsw nan", i_ftruncsw(0), KIND_VEC);
    fill(c, false);
    stl_le_p(c->v1, 0x7fc00000);
    stl_le_p(c->v1 + 4, 0x7f800000);
    stl_le_p(c->v1 + 8, 0xff800000);
    stl_le_p(c->v1 + 12, 0);
    stl_le_p(c->want_v, 0x7fffffff);
    stl_le_p(c->want_v + 4, 0x7fffffff);
    stl_le_p(c->want_v + 8, 0x80000000);
    stl_le_p(c->want_v + 12, 0);
}

static void gen_shift(void)
{
    static const int imms[] = { 0, 1, 2, 3, 7, 14, 15, 16 };
    Case *c;

    for (int k = 0; k < ARRAY_SIZE(imms); k++) {
        for (int right = 0; right < 2; right++) {
            int n = imms[k];

            c = add(right ? "bshri" : "bshli", i_bsh(right, n, 0), KIND_VEC);
            fill(c, false);
            for (int i = 0; i < 16; i++) {
                int j = right ? i + n : i - n;

                c->want_v[i] = j >= 0 && j < 16 ? c->v2[j] : 0;
            }
        }
    }
    c = add("bshli pg", i_bsh(false, 3, 2), KIND_VEC);
    fill(c, false);
    {
        uint8_t r[16];

        for (int i = 0; i < 16; i++) {
            r[i] = i >= 3 ? c->v2[i - 3] : 0;
        }
        merge_bytes(c, r, 0, 2);
    }
}

static void gen_gshuf(void)
{
    static const int offs[][4] = {
        { 13, 0, 6, 15 }, { 1, 2, 3, 4 }, { 15, 15, 8, 7 },
    };
    uint8_t r[16];
    Case *c;

    for (int k = 0; k < ARRAY_SIZE(offs); k++) {
        c = add(k ? "gshufwb_2 plain" : "gshufwb_2 vendor", i_gshufwb_2(0, 0),
                KIND_VEC);
        fill(c, false);
        for (int i = 0; i < 4; i++) {
            int v = offs[k][i];
            /*
             * the vendor's tables: word v >> 2 in bits 1:0, byte v & 3 in
             * bits 9:8, and 0xe0 in the low byte; k > 0 leaves it out
             */
            uint32_t idx = (v >> 2) | (v & 3) << 8 | (k ? 0 : 0xe0);

            stl_le_p(c->v1 + 4 * i, idx);
            stl_le_p(c->want_v + 4 * i, c->v2[v]);
        }
    }
    /* predicated: the words the predicate leaves out keep vd */
    c = add("gshufwb_2 pg", i_gshufwb_2(0, 2), KIND_VEC);
    fill(c, false);
    for (int i = 0; i < 4; i++) {
        int v = 11 - 3 * i;

        stl_le_p(c->v1 + 4 * i, (v >> 2) | (v & 3) << 8 | 0xe0);
        stl_le_p(r + 4 * i, c->v2[v]);
    }
    merge_bytes(c, r, 2, 2);
}

static void gen_pred(void)
{
    static const uint16_t pv[] = { 0x0000, 0x0001, 0x8000, 0x0c00, 0xffff,
                                   0x0120 };
    Case *c;

    for (int pg = 0; pg < 3; pg += 2) {
        /* pceqzb and pcneb: the old pr1 bits stay where pg leaves out */
        c = add(pg ? "pceqzb pg" : "pceqzb", i_pceqzb(pg), KIND_PRED);
        fill(c, true);
        c->want_p1 = c->p1 & ~pred_of(c, pg);
        for (int i = 0; i < 16; i++) {
            if ((pred_of(c, pg) >> i & 1) && c->v1[i] == 0) {
                c->want_p1 |= 1 << i;
            }
        }
        c = add(pg ? "pcneb pg" : "pcneb", i_pcneb(pg), KIND_PRED);
        fill(c, true);
        c->want_p1 = c->p1 & ~pred_of(c, pg);
        for (int i = 0; i < 16; i++) {
            if ((pred_of(c, pg) >> i & 1) && c->v1[i] != c->v2[i]) {
                c->want_p1 |= 1 << i;
            }
        }
    }

    /* first and set-including-first, from pr3, and under pr2 */
    for (int k = 0; k < ARRAY_SIZE(pv); k++) {
        for (int pg = 0; pg < 3; pg += 2) {
            uint16_t src, act;
            Case *p;

            p = add(pg ? "pfirst pg" : "pfirst", i_pfirst(3, pg), KIND_GPR);
            fill(p, false);
            p->p3 = pv[k];
            p->p2 = k == 5 ? 0xfff0 : 0x0ff0;
            act = pred_of(p, pg);
            src = p->p3 & act;
            p->want_a0 = src ? ctz32(src) : -1;

            c = add(pg ? "psif pg" : "psif", i_psif(3, pg), KIND_PRED);
            fill(c, false);
            c->p3 = pv[k];
            c->p2 = k == 5 ? 0xfff0 : 0x0ff0;
            act = pred_of(c, pg);
            src = c->p3 & act;
            src = src ? (2u << ctz32(src)) - 1 : 0xffff;
            c->want_p1 = (c->p1 & ~act) | (src & act);
        }
    }
}

static void gen_cases(void)
{
    ncases = 0;
    gen_vec_cases();
    gen_ftrunc();
    gen_shift();
    gen_gshuf();
    gen_pred();
}

static uint8_t *image(size_t *size)
{
    uint32_t *code = g_new0(uint32_t, 64 + ncases * 24);
    unsigned k = 0;
    uint8_t *img;

#define I(x) (code[k++] = (x))
    /* wait for the table, then s0 at the first record's reach */
    I(lui(S1, TABLE_PA >> 12));
    I(lw(T0, S1, HDR_GO));
    I(beq(T0, 0, -4));
    I(lui(S0, (TABLE_PA + HDR_SIZE) >> 12));
    I(addi(S0, S0, S0_OFF));
    for (int i = 0; i < ncases; i++) {
        /* loads at S0 - 0x60: vectors at imm -6 to -4, predicates at -16 */
        I(lax(1, -6));
        I(lax(2, -5));
        I(lax(3, -4));
        I(pld(1, -16));
        I(pld(2, -15));
        I(pld(3, -14));
        I(cases[i].insn);
        I(sax(3, 0));
        I(psd(1, 8));
        I(psd(2, 9));
        I(psd(3, 10));
        I(sw(A0, S0, R_OA0 - S0_OFF));
        I(addi(S0, S0, REC_SIZE));
    }
    I(lui(T0, DONE_MAGIC >> 12));
    I(addi(T0, T0, DONE_MAGIC & 0xfff));
    I(sw(T0, S1, HDR_DONE));
    I(beq(0, 0, 0));
#undef I
    *size = 4 * k;
    img = g_malloc(*size);
    for (unsigned i = 0; i < k; i++) {
        stl_le_p(img + 4 * i, code[i]);
    }
    g_free(code);
    return img;
}

static void fill_record(uint8_t *r, const Case *c)
{
    memcpy(r + R_V1, c->v1, 16);
    memcpy(r + R_V2, c->v2, 16);
    memcpy(r + R_V3, c->v3, 16);
    stw_le_p(r + R_P1, c->p1);
    stw_le_p(r + R_P2, c->p2);
    stw_le_p(r + R_P3, c->p3);
    /* the instruction's result a0 starts unlike the answer */
    stl_le_p(r + R_OA0, 0x5a5a5a5a);
}

static void hexv(char *s, const uint8_t *v)
{
    for (int i = 0; i < 16; i++) {
        sprintf(s + 2 * i, "%02x", v[i]);
    }
}

static void test_aie(void)
{
    g_autofree char *bin_dir = g_path_get_dirname(getenv("QTEST_QEMU_BINARY"));
    g_autofree char *rv = g_build_filename(bin_dir, "qemu-system-riscv32",
                                           NULL);
    g_autofree char *path = NULL;
    g_autofree uint8_t *tab = NULL;
    g_autofree uint8_t *code = NULL;
    QTestState *qts;
    size_t size, tsize;
    int fd, bad = 0;

    if (!g_file_test(rv, G_FILE_TEST_IS_EXECUTABLE)) {
        g_test_skip("no qemu-system-riscv32");
        return;
    }
    gen_cases();
    code = image(&size);
    fd = g_file_open_tmp("ingenic-aie-prog-XXXXXX", &path, NULL);
    g_assert(write(fd, code, size) == size);
    close(fd);

    tsize = HDR_SIZE + ncases * REC_SIZE;
    tab = g_malloc0(tsize);
    for (int i = 0; i < ncases; i++) {
        fill_record(tab + HDR_SIZE + i * REC_SIZE, &cases[i]);
    }

    g_setenv("QTEST_QEMU_BINARY_RV", rv, true);
    qts = qtest_init_ext("QTEST_QEMU_BINARY_RV",
                         g_strdup_printf("-machine virt -cpu ingenic-t32pro "
                                         "-m 128M -bios none -kernel %s "
                                         "-accel tcg", path), NULL, true);
    qtest_memwrite(qts, TABLE_PA, tab, tsize);
    qtest_writel(qts, TABLE_PA + HDR_GO, 1);
    for (int t = 0; t < 3000 &&
         qtest_readl(qts, TABLE_PA + HDR_DONE) != DONE_MAGIC; t++) {
        g_usleep(10 * 1000);
    }
    g_assert_cmphex(qtest_readl(qts, TABLE_PA + HDR_DONE), ==, DONE_MAGIC);
    qtest_memread(qts, TABLE_PA, tab, tsize);

    for (int i = 0; i < ncases; i++) {
        const Case *c = &cases[i];
        const uint8_t *r = tab + HDR_SIZE + i * REC_SIZE;
        char got[40], want[40];

        switch (c->kind) {
        case KIND_VEC:
            if (memcmp(r + R_OV, c->want_v, 16)) {
                hexv(got, r + R_OV);
                hexv(want, c->want_v);
                g_test_message("%s: got %s, want %s", c->name, got, want);
                bad++;
            }
            break;
        case KIND_PRED:
            if (lduw_le_p(r + R_OP1) != c->want_p1) {
                g_test_message("%s: got 0x%04x, want 0x%04x", c->name,
                               lduw_le_p(r + R_OP1), c->want_p1);
                bad++;
            }
            break;
        default:
            if (ldl_le_p(r + R_OA0) != c->want_a0) {
                g_test_message("%s: got 0x%08x, want 0x%08x", c->name,
                               ldl_le_p(r + R_OA0), c->want_a0);
                bad++;
            }
            break;
        }
    }
    g_assert_cmpint(bad, ==, 0);
    qtest_quit(qts);
    unlink(path);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    qtest_add_func("ingenic-aie/new-instructions", test_aie);
    return g_test_run();
}
