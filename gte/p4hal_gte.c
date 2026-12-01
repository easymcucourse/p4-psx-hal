/* SPDX-License-Identifier: MPL-2.0
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 *
 * Copyright (c) 2026 atkio and p4-psx-hal contributors.
 */
/*
 * Register-level software GTE (geometry transformation engine, COP2).
 *
 * Written from the public nocash PSX-SPX "Geometry Transformation Engine"
 * chapters: register file, read/write side effects, FLAG bits, the 22
 * documented commands and the UNR division algorithm.  It models the
 * coprocessor itself, not any SDK function built on top of it.
 */
#include "p4hal.h"
#include "p4hal_port.h"

#include <string.h>

/* ---- register file ----------------------------------------------------- */

typedef struct {
    /* data */
    int16_t vx[3], vy[3], vz[3];
    uint8_t rgbc[4];
    uint16_t otz;
    int16_t ir[4];               /* IR0..IR3 */
    int16_t sx[3], sy[3];        /* SXY FIFO */
    uint16_t sz[4];              /* SZ0..SZ3 */
    uint32_t rgb[3];             /* colour FIFO RGB0..RGB2 */
    uint32_t res1;
    int32_t mac[4];              /* MAC0..MAC3 */
    int32_t lzcs, lzcr;
    /* control */
    int16_t m[3][3][3];          /* 0 = RT, 1 = LLM, 2 = LCM */
    int32_t tr[3], bk[3], fc[3];
    int32_t ofx, ofy;
    uint16_t h;
    int16_t dqa;
    int32_t dqb;
    int16_t zsf3, zsf4;
    uint32_t flag;
} Gte;

static P4HAL_DRAM Gte g;

/* UNR table (PSX-SPX): unr[i] = max(0, (0x40000 / (i + 0x100) + 1) / 2 - 0x101) */
static P4HAL_DRAM uint8_t s_unr[0x101];
static bool s_unr_ready = false;

static void unr_init(void) {
    for (int i = 0; i <= 0x100; i++) {
        int v = (0x40000 / (i + 0x100) + 1) / 2 - 0x101;
        s_unr[i] = (uint8_t)(v < 0 ? 0 : v);
    }
    s_unr_ready = true;
}

void p4hal_gte_reset(void) {
    memset(&g, 0, sizeof(g));
    if (!s_unr_ready) unr_init();
}

/* ---- flag helpers ------------------------------------------------------ */

#define F_MAC_POS(i) (1u << (31 - (i)))   /* i = 1..3 -> bits 30..28 */
#define F_MAC_NEG(i) (1u << (28 - (i)))   /* i = 1..3 -> bits 27..25 */
#define F_IR(i)      (1u << (25 - (i)))   /* i = 1..3 -> bits 24..22 */
#define F_COL(i)     (1u << (22 - (i)))   /* i = 1..3 -> bits 21..19 */
#define F_SZ_OTZ     (1u << 18)
#define F_DIV        (1u << 17)
#define F_MAC0_POS   (1u << 16)
#define F_MAC0_NEG   (1u << 15)
#define F_SX2        (1u << 14)
#define F_SY2        (1u << 13)
#define F_IR0        (1u << 12)

static inline int64_t sext44(int64_t v) {
    return (int64_t)((uint64_t)v << 20) >> 20;
}

/* 44-bit overflow check of an intermediate MAC1..3 sum. */
static inline int64_t chk44(int i, int64_t v) {
    if (v > 0x7FFFFFFFFFFLL) g.flag |= F_MAC_POS(i);
    else if (v < -0x80000000000LL) g.flag |= F_MAC_NEG(i);
    return sext44(v);
}

static inline int32_t set_mac(int i, int64_t v, int shift) {
    v = chk44(i, v);
    g.mac[i] = (int32_t)(v >> shift);
    return g.mac[i];
}

static inline int32_t set_mac0(int64_t v) {
    if (v > 0x7FFFFFFFLL) g.flag |= F_MAC0_POS;
    else if (v < -0x80000000LL) g.flag |= F_MAC0_NEG;
    g.mac[0] = (int32_t)v;
    return g.mac[0];
}

static inline int16_t sat_ir(int i, int32_t v, int lm) {
    int32_t lo = lm ? 0 : -0x8000;
    if (v < lo) { g.flag |= F_IR(i); return (int16_t)lo; }
    if (v > 0x7FFF) { g.flag |= F_IR(i); return 0x7FFF; }
    return (int16_t)v;
}

static inline void set_ir_from_mac(int lm) {
    g.ir[1] = sat_ir(1, g.mac[1], lm);
    g.ir[2] = sat_ir(2, g.mac[2], lm);
    g.ir[3] = sat_ir(3, g.mac[3], lm);
}

static inline uint8_t sat_col(int i, int32_t v) {
    if (v < 0) { g.flag |= F_COL(i); return 0; }
    if (v > 0xFF) { g.flag |= F_COL(i); return 0xFF; }
    return (uint8_t)v;
}

static inline void push_color(void) {
    uint8_t r = sat_col(1, g.mac[1] >> 4);
    uint8_t gg = sat_col(2, g.mac[2] >> 4);
    uint8_t b = sat_col(3, g.mac[3] >> 4);
    g.rgb[0] = g.rgb[1];
    g.rgb[1] = g.rgb[2];
    g.rgb[2] = (uint32_t)r | ((uint32_t)gg << 8) | ((uint32_t)b << 16) |
               ((uint32_t)g.rgbc[3] << 24);
}

static inline void push_sz(int32_t v) {
    if (v < 0) { g.flag |= F_SZ_OTZ; v = 0; }
    else if (v > 0xFFFF) { g.flag |= F_SZ_OTZ; v = 0xFFFF; }
    g.sz[0] = g.sz[1];
    g.sz[1] = g.sz[2];
    g.sz[2] = g.sz[3];
    g.sz[3] = (uint16_t)v;
}

static inline void push_sxy(int32_t x, int32_t y) {
    if (x < -0x400) { g.flag |= F_SX2; x = -0x400; }
    else if (x > 0x3FF) { g.flag |= F_SX2; x = 0x3FF; }
    if (y < -0x400) { g.flag |= F_SY2; y = -0x400; }
    else if (y > 0x3FF) { g.flag |= F_SY2; y = 0x3FF; }
    g.sx[0] = g.sx[1]; g.sy[0] = g.sy[1];
    g.sx[1] = g.sx[2]; g.sy[1] = g.sy[2];
    g.sx[2] = (int16_t)x; g.sy[2] = (int16_t)y;
}

static inline int clz16(uint16_t v) {
    int n = 0;
    if (v == 0) return 16;
    while (!(v & 0x8000)) { v <<= 1; n++; }
    return n;
}

/* Perspective division H / SZ3 with the hardware's Newton-Raphson UNR. */
static uint32_t P4HAL_IRAM gte_divide(void) {
    uint32_t h = g.h, sz3 = g.sz[3];
    if (h < sz3 * 2) {
        int z = clz16((uint16_t)sz3);
        uint32_t n = h << z;
        uint32_t d = sz3 << z;
        uint32_t u = (uint32_t)s_unr[(d - 0x7FC0) >> 7] + 0x101;
        d = (0x2000080 - d * u) >> 8;
        d = (0x0000080 + d * u) >> 8;
        uint64_t q = ((uint64_t)n * d + 0x8000) >> 16;
        return q > 0x1FFFF ? 0x1FFFF : (uint32_t)q;
    }
    g.flag |= F_DIV;
    return 0x1FFFF;
}

/* ---- register access ---------------------------------------------------- */

static inline uint32_t pack16(int16_t lo, int16_t hi) {
    return (uint32_t)(uint16_t)lo | ((uint32_t)(uint16_t)hi << 16);
}

static inline uint32_t irgb_read(void) {
    int r = g.ir[1] >> 7, gg = g.ir[2] >> 7, b = g.ir[3] >> 7;
    if (r < 0) r = 0; else if (r > 0x1F) r = 0x1F;
    if (gg < 0) gg = 0; else if (gg > 0x1F) gg = 0x1F;
    if (b < 0) b = 0; else if (b > 0x1F) b = 0x1F;
    return (uint32_t)r | ((uint32_t)gg << 5) | ((uint32_t)b << 10);
}

uint32_t P4HAL_IRAM p4hal_gte_mfc2(unsigned reg) {
    switch (reg & 31) {
    case 0: return pack16(g.vx[0], g.vy[0]);
    case 1: return (uint32_t)(int32_t)g.vz[0];
    case 2: return pack16(g.vx[1], g.vy[1]);
    case 3: return (uint32_t)(int32_t)g.vz[1];
    case 4: return pack16(g.vx[2], g.vy[2]);
    case 5: return (uint32_t)(int32_t)g.vz[2];
    case 6: return (uint32_t)g.rgbc[0] | ((uint32_t)g.rgbc[1] << 8) |
                   ((uint32_t)g.rgbc[2] << 16) | ((uint32_t)g.rgbc[3] << 24);
    case 7: return g.otz;
    case 8: case 9: case 10: case 11: return (uint32_t)(int32_t)g.ir[reg - 8];
    case 12: case 13: case 14: return pack16(g.sx[reg - 12], g.sy[reg - 12]);
    case 15: return pack16(g.sx[2], g.sy[2]);
    case 16: case 17: case 18: case 19: return g.sz[reg - 16];
    case 20: case 21: case 22: return g.rgb[reg - 20];
    case 23: return g.res1;
    case 24: case 25: case 26: case 27: return (uint32_t)g.mac[reg - 24];
    case 28: case 29: return irgb_read();
    case 30: return (uint32_t)g.lzcs;
    default: return (uint32_t)g.lzcr;
    }
}

void P4HAL_IRAM p4hal_gte_mtc2(unsigned reg, uint32_t v) {
    switch (reg & 31) {
    case 0: g.vx[0] = (int16_t)v; g.vy[0] = (int16_t)(v >> 16); break;
    case 1: g.vz[0] = (int16_t)v; break;
    case 2: g.vx[1] = (int16_t)v; g.vy[1] = (int16_t)(v >> 16); break;
    case 3: g.vz[1] = (int16_t)v; break;
    case 4: g.vx[2] = (int16_t)v; g.vy[2] = (int16_t)(v >> 16); break;
    case 5: g.vz[2] = (int16_t)v; break;
    case 6:
        g.rgbc[0] = (uint8_t)v; g.rgbc[1] = (uint8_t)(v >> 8);
        g.rgbc[2] = (uint8_t)(v >> 16); g.rgbc[3] = (uint8_t)(v >> 24);
        break;
    case 7: g.otz = (uint16_t)v; break;
    case 8: case 9: case 10: case 11: g.ir[reg - 8] = (int16_t)v; break;
    case 12: case 13: case 14:
        g.sx[reg - 12] = (int16_t)v; g.sy[reg - 12] = (int16_t)(v >> 16);
        break;
    case 15:
        g.sx[0] = g.sx[1]; g.sy[0] = g.sy[1];
        g.sx[1] = g.sx[2]; g.sy[1] = g.sy[2];
        g.sx[2] = (int16_t)v; g.sy[2] = (int16_t)(v >> 16);
        break;
    case 16: case 17: case 18: case 19: g.sz[reg - 16] = (uint16_t)v; break;
    case 20: case 21: case 22: g.rgb[reg - 20] = v; break;
    case 23: g.res1 = v; break;
    case 24: case 25: case 26: case 27: g.mac[reg - 24] = (int32_t)v; break;
    case 28:
        g.ir[1] = (int16_t)((v & 0x1F) << 7);
        g.ir[2] = (int16_t)(((v >> 5) & 0x1F) << 7);
        g.ir[3] = (int16_t)(((v >> 10) & 0x1F) << 7);
        break;
    case 29: break; /* ORGB read-only */
    case 30: {
        g.lzcs = (int32_t)v;
        uint32_t x = (v & 0x80000000u) ? ~v : v;
        int n = 0;
        while (n < 32 && !(x & 0x80000000u)) { x <<= 1; n++; }
        g.lzcr = n;
        break;
    }
    default: break; /* LZCR read-only */
    }
}

uint32_t P4HAL_IRAM p4hal_gte_cfc2(unsigned reg) {
    reg &= 31;
    if (reg < 24 && (reg % 8) < 5) {
        /* matrix registers 0..4, 8..12, 16..20 */
        int16_t(*m)[3] = g.m[reg / 8];
        int i = (int)(reg % 8) * 2;
        if (i == 8) return (uint32_t)(int32_t)m[2][2];
        return pack16(m[i / 3][i % 3], m[(i + 1) / 3][(i + 1) % 3]);
    }
    switch (reg) {
    case 5: case 6: case 7: return (uint32_t)g.tr[reg - 5];
    case 13: case 14: case 15: return (uint32_t)g.bk[reg - 13];
    case 21: case 22: case 23: return (uint32_t)g.fc[reg - 21];
    case 24: return (uint32_t)g.ofx;
    case 25: return (uint32_t)g.ofy;
    case 26: return (uint32_t)(int32_t)(int16_t)g.h; /* reads sign-extended */
    case 27: return (uint32_t)(int32_t)g.dqa;
    case 28: return (uint32_t)g.dqb;
    case 29: return (uint32_t)(int32_t)g.zsf3;
    case 30: return (uint32_t)(int32_t)g.zsf4;
    default: return g.flag;
    }
}

void P4HAL_IRAM p4hal_gte_ctc2(unsigned reg, uint32_t v) {
    reg &= 31;
    if (reg < 24 && (reg % 8) < 5) {
        int16_t(*m)[3] = g.m[reg / 8];
        int i = (int)(reg % 8) * 2;
        if (i == 8) {
            m[2][2] = (int16_t)v;
        } else {
            m[i / 3][i % 3] = (int16_t)v;
            m[(i + 1) / 3][(i + 1) % 3] = (int16_t)(v >> 16);
        }
        return;
    }
    switch (reg) {
    case 5: case 6: case 7: g.tr[reg - 5] = (int32_t)v; break;
    case 13: case 14: case 15: g.bk[reg - 13] = (int32_t)v; break;
    case 21: case 22: case 23: g.fc[reg - 21] = (int32_t)v; break;
    case 24: g.ofx = (int32_t)v; break;
    case 25: g.ofy = (int32_t)v; break;
    case 26: g.h = (uint16_t)v; break;
    case 27: g.dqa = (int16_t)v; break;
    case 28: g.dqb = (int32_t)v; break;
    case 29: g.zsf3 = (int16_t)v; break;
    case 30: g.zsf4 = (int16_t)v; break;
    default: {
        uint32_t f = v & 0x7FFFF000u;
        if (f & 0x7F87E000u) f |= 0x80000000u;
        g.flag = f;
        break;
    }
    }
}

void p4hal_gte_save(uint32_t regs[64]) {
    for (unsigned i = 0; i < 32; i++) regs[i] = p4hal_gte_mfc2(i);
    for (unsigned i = 0; i < 32; i++) regs[32 + i] = p4hal_gte_cfc2(i);
}

void p4hal_gte_load(const uint32_t regs[64]) {
    if (!s_unr_ready) unr_init();
    for (unsigned i = 0; i < 32; i++) {
        if (i == 15 || i == 28 || i == 29 || i == 30 || i == 31) continue;
        p4hal_gte_mtc2(i, regs[i]);
    }
    p4hal_gte_mtc2(30, regs[30]); /* restores LZCR as a side effect */
    for (unsigned i = 0; i < 32; i++) p4hal_gte_ctc2(i, regs[32 + i]);
}

/* ---- commands ----------------------------------------------------------- */

static void P4HAL_IRAM rtp(int i, int sf, int lm, bool last) {
    int shift = sf ? 12 : 0;
    const int16_t(*rt)[3] = g.m[0];
    int64_t vx = g.vx[i], vy = g.vy[i], vz = g.vz[i];

    int32_t m1 = set_mac(1, chk44(1, chk44(1, chk44(1, (int64_t)g.tr[0] * 0x1000 +
                                                   rt[0][0] * vx) +
                                          rt[0][1] * vy) +
                                 rt[0][2] * vz), shift);
    int32_t m2 = set_mac(2, chk44(2, chk44(2, chk44(2, (int64_t)g.tr[1] * 0x1000 +
                                                   rt[1][0] * vx) +
                                          rt[1][1] * vy) +
                                 rt[1][2] * vz), shift);
    int64_t z3 = chk44(3, chk44(3, chk44(3, (int64_t)g.tr[2] * 0x1000 +
                                         rt[2][0] * vx) +
                                rt[2][1] * vy) +
                       rt[2][2] * vz);
    int32_t m3 = set_mac(3, z3, shift);

    g.ir[1] = sat_ir(1, m1, lm);
    g.ir[2] = sat_ir(2, m2, lm);
    /* IR3 quirk: saturates on MAC3 but flags on (unshifted sum >> 12). */
    {
        int32_t lo = lm ? 0 : -0x8000;
        g.ir[3] = (int16_t)(m3 < lo ? lo : (m3 > 0x7FFF ? 0x7FFF : m3));
        int32_t f = (int32_t)(z3 >> 12);
        if (f < -0x8000 || f > 0x7FFF) g.flag |= F_IR(3);
    }

    push_sz((int32_t)(z3 >> 12));
    uint32_t div = gte_divide();

    /* Screen XY: flags and saturation use the untruncated products. */
    int64_t sx = (int64_t)div * g.ir[1] + g.ofx;
    set_mac0(sx);
    int64_t sy = (int64_t)div * g.ir[2] + g.ofy;
    set_mac0(sy);
    push_sxy((int32_t)(sx >> 16), (int32_t)(sy >> 16));

    if (last) {
        int64_t d = (int64_t)div * g.dqa + g.dqb;
        set_mac0(d);
        int32_t ir0 = (int32_t)(d >> 12);
        if (ir0 < 0) { g.flag |= F_IR0; ir0 = 0; }
        else if (ir0 > 0x1000) { g.flag |= F_IR0; ir0 = 0x1000; }
        g.ir[0] = (int16_t)ir0;
    }
}

/* MAC = M * V + T * 0x1000, M/V/T selected by MVMVA fields or fixed. */
static void P4HAL_IRAM mat_vec(const int16_t m[3][3], int64_t v0, int64_t v1,
                               int64_t v2, const int32_t* t, int shift, int lm) {
    for (int r = 0; r < 3; r++) {
        int64_t acc = t ? (int64_t)t[r] * 0x1000 : 0;
        acc = chk44(r + 1, acc + m[r][0] * v0);
        acc = chk44(r + 1, acc + m[r][1] * v1);
        acc = chk44(r + 1, acc + m[r][2] * v2);
        set_mac(r + 1, acc, shift);
    }
    set_ir_from_mac(lm);
}

/* [MAC] = MAC + (FC - MAC) * IR0, on unshifted MAC values. */
static void P4HAL_IRAM interpolate(int64_t mac1, int64_t mac2, int64_t mac3,
                                   int shift, int lm) {
    int64_t in[3] = {mac1, mac2, mac3};
    int16_t t[3];
    for (int i = 0; i < 3; i++) {
        int64_t d = chk44(i + 1, ((int64_t)g.fc[i] << 12) - in[i]);
        t[i] = sat_ir(i + 1, (int32_t)(d >> shift), 0);
    }
    for (int i = 0; i < 3; i++) {
        int64_t r = chk44(i + 1, (int64_t)t[i] * g.ir[0] + in[i]);
        set_mac(i + 1, r, shift);
    }
    set_ir_from_mac(lm);
}

static void P4HAL_IRAM color_from_ir_and_rgb(int shift, int lm, bool depth) {
    int64_t m1 = ((int64_t)g.rgbc[0] * g.ir[1]) << 4;
    int64_t m2 = ((int64_t)g.rgbc[1] * g.ir[2]) << 4;
    int64_t m3 = ((int64_t)g.rgbc[2] * g.ir[3]) << 4;
    if (depth) {
        interpolate(m1, m2, m3, shift, lm);
    } else {
        set_mac(1, m1, shift);
        set_mac(2, m2, shift);
        set_mac(3, m3, shift);
        set_ir_from_mac(lm);
    }
    push_color();
}

/* Normal colour: kind 0 = NCS, 1 = NCCS, 2 = NCDS. */
static void P4HAL_IRAM normal_color(int i, int kind, int shift, int lm) {
    mat_vec((const int16_t(*)[3])g.m[1], g.vx[i], g.vy[i], g.vz[i], NULL, shift, lm);
    mat_vec((const int16_t(*)[3])g.m[2], g.ir[1], g.ir[2], g.ir[3], g.bk, shift, lm);
    if (kind == 0) {
        push_color();
    } else {
        color_from_ir_and_rgb(shift, lm, kind == 2);
    }
}

void P4HAL_IRAM p4hal_gte_cmd(uint32_t cmd) {
    int op = (int)(cmd & 0x3F);
    int sf = (cmd >> 19) & 1;
    int shift = sf ? 12 : 0;
    int lm = (cmd >> 10) & 1;
    if (!s_unr_ready) unr_init();
    g.flag = 0;

    switch (op) {
    case 0x01: /* RTPS */
        rtp(0, sf, lm, true);
        break;
    case 0x30: /* RTPT */
        rtp(0, sf, lm, false);
        rtp(1, sf, lm, false);
        rtp(2, sf, lm, true);
        break;
    case 0x06: { /* NCLIP */
        int64_t v = (int64_t)g.sx[0] * g.sy[1] + (int64_t)g.sx[1] * g.sy[2] +
                    (int64_t)g.sx[2] * g.sy[0] - (int64_t)g.sx[0] * g.sy[2] -
                    (int64_t)g.sx[1] * g.sy[0] - (int64_t)g.sx[2] * g.sy[1];
        set_mac0(v);
        break;
    }
    case 0x0C: { /* OP: cross product of IR with RT diagonal */
        int64_t d1 = g.m[0][0][0], d2 = g.m[0][1][1], d3 = g.m[0][2][2];
        set_mac(1, (int64_t)g.ir[3] * d2 - (int64_t)g.ir[2] * d3, shift);
        set_mac(2, (int64_t)g.ir[1] * d3 - (int64_t)g.ir[3] * d1, shift);
        set_mac(3, (int64_t)g.ir[2] * d1 - (int64_t)g.ir[1] * d2, shift);
        set_ir_from_mac(lm);
        break;
    }
    case 0x10: /* DPCS */
        interpolate((int64_t)g.rgbc[0] << 16, (int64_t)g.rgbc[1] << 16,
                    (int64_t)g.rgbc[2] << 16, shift, lm);
        push_color();
        break;
    case 0x2A: /* DPCT: three times with RGB0 (the FIFO advances) */
        for (int k = 0; k < 3; k++) {
            uint32_t c = g.rgb[0];
            interpolate((int64_t)(c & 0xFF) << 16, (int64_t)((c >> 8) & 0xFF) << 16,
                        (int64_t)((c >> 16) & 0xFF) << 16, shift, lm);
            push_color();
        }
        break;
    case 0x11: /* INTPL */
        interpolate((int64_t)g.ir[1] << 12, (int64_t)g.ir[2] << 12,
                    (int64_t)g.ir[3] << 12, shift, lm);
        push_color();
        break;
    case 0x29: /* DCPL */
        color_from_ir_and_rgb(shift, lm, true);
        break;
    case 0x12: { /* MVMVA */
        int mx = (cmd >> 17) & 3, vsel = (cmd >> 15) & 3, tx = (cmd >> 13) & 3;
        int64_t v0, v1, v2;
        if (vsel == 3) { v0 = g.ir[1]; v1 = g.ir[2]; v2 = g.ir[3]; }
        else { v0 = g.vx[vsel]; v1 = g.vy[vsel]; v2 = g.vz[vsel]; }
        int16_t garbage[3][3];
        const int16_t(*m)[3];
        if (mx == 3) {
            int16_t r = (int16_t)(g.rgbc[0] << 4);
            garbage[0][0] = (int16_t)-r; garbage[0][1] = r; garbage[0][2] = g.ir[0];
            garbage[1][0] = garbage[1][1] = garbage[1][2] = g.m[0][0][2];
            garbage[2][0] = garbage[2][1] = garbage[2][2] = g.m[0][1][1];
            m = (const int16_t(*)[3])garbage;
        } else {
            m = (const int16_t(*)[3])g.m[mx];
        }
        const int32_t* t = tx == 0 ? g.tr : tx == 1 ? g.bk : tx == 2 ? g.fc : NULL;
        if (tx == 2) {
            /* Far-colour translation bug: flags come from FC + M*1 column,
             * the result only contains the M*2 + M*3 columns. */
            for (int r = 0; r < 3; r++) {
                int64_t a = chk44(r + 1, (int64_t)t[r] * 0x1000 + m[r][0] * v0);
                (void)sat_ir(r + 1, (int32_t)(a >> shift), 0);
                int64_t acc = chk44(r + 1, m[r][1] * v1);
                acc = chk44(r + 1, acc + m[r][2] * v2);
                set_mac(r + 1, acc, shift);
            }
            set_ir_from_mac(lm);
        } else {
            mat_vec(m, v0, v1, v2, t, shift, lm);
        }
        break;
    }
    case 0x13: normal_color(0, 2, shift, lm); break;            /* NCDS */
    case 0x16: for (int k = 0; k < 3; k++) normal_color(k, 2, shift, lm); break; /* NCDT */
    case 0x1B: normal_color(0, 1, shift, lm); break;            /* NCCS */
    case 0x3F: for (int k = 0; k < 3; k++) normal_color(k, 1, shift, lm); break; /* NCCT */
    case 0x1E: normal_color(0, 0, shift, lm); break;            /* NCS */
    case 0x20: for (int k = 0; k < 3; k++) normal_color(k, 0, shift, lm); break; /* NCT */
    case 0x14: /* CDP */
        mat_vec((const int16_t(*)[3])g.m[2], g.ir[1], g.ir[2], g.ir[3], g.bk, shift, lm);
        color_from_ir_and_rgb(shift, lm, true);
        break;
    case 0x1C: /* CC */
        mat_vec((const int16_t(*)[3])g.m[2], g.ir[1], g.ir[2], g.ir[3], g.bk, shift, lm);
        color_from_ir_and_rgb(shift, lm, false);
        break;
    case 0x28: /* SQR */
        set_mac(1, (int64_t)g.ir[1] * g.ir[1], shift);
        set_mac(2, (int64_t)g.ir[2] * g.ir[2], shift);
        set_mac(3, (int64_t)g.ir[3] * g.ir[3], shift);
        set_ir_from_mac(lm);
        break;
    case 0x2D: { /* AVSZ3 */
        int64_t v = (int64_t)g.zsf3 * ((int64_t)g.sz[1] + g.sz[2] + g.sz[3]);
        set_mac0(v);
        int64_t o = v >> 12;
        if (o < 0) { g.flag |= F_SZ_OTZ; o = 0; }
        else if (o > 0xFFFF) { g.flag |= F_SZ_OTZ; o = 0xFFFF; }
        g.otz = (uint16_t)o;
        break;
    }
    case 0x2E: { /* AVSZ4 */
        int64_t v = (int64_t)g.zsf4 *
                    ((int64_t)g.sz[0] + g.sz[1] + g.sz[2] + g.sz[3]);
        set_mac0(v);
        int64_t o = v >> 12;
        if (o < 0) { g.flag |= F_SZ_OTZ; o = 0; }
        else if (o > 0xFFFF) { g.flag |= F_SZ_OTZ; o = 0xFFFF; }
        g.otz = (uint16_t)o;
        break;
    }
    case 0x3D: /* GPF */
        set_mac(1, (int64_t)g.ir[0] * g.ir[1], shift);
        set_mac(2, (int64_t)g.ir[0] * g.ir[2], shift);
        set_mac(3, (int64_t)g.ir[0] * g.ir[3], shift);
        set_ir_from_mac(lm);
        push_color();
        break;
    case 0x3E: /* GPL */
        set_mac(1, ((int64_t)g.mac[1] << shift) + (int64_t)g.ir[0] * g.ir[1], shift);
        set_mac(2, ((int64_t)g.mac[2] << shift) + (int64_t)g.ir[0] * g.ir[2], shift);
        set_mac(3, ((int64_t)g.mac[3] << shift) + (int64_t)g.ir[0] * g.ir[3], shift);
        set_ir_from_mac(lm);
        push_color();
        break;
    default:
        break; /* undocumented opcodes: no effect */
    }

    if (g.flag & 0x7F87E000u) g.flag |= 0x80000000u;
}
