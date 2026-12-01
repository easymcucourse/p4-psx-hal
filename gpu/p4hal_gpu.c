/* SPDX-License-Identifier: MPL-2.0
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 *
 * Copyright (c) 2026 atkio and p4-psx-hal contributors.
 * Portions (polygon/line/rectangle packet decoding and the edge-function
 * rasteriser it fed) derive from PSY-Z `src/platform/soft_raster.inc.c`,
 * Copyright (c) the PSY-Z contributors, MPL-2.0.
 */
/*
 * ESP32-P4 software GPU: consumes raw GP0/GP1 command words.
 *
 *  - 1 MiB 1024x512 RGB5551 VRAM in PSRAM (128-byte aligned for L2 + 2D-DMA)
 *  - optional 150 KiB internal-SRAM hot framebuffer with 2D-DMA writeback
 *  - dual-core work-stealing stripe rasterisation (Core 1 below audio prio)
 *  - 2D-DMA 4bpp texture band cache, PIE SIMD fill/blend/Gouraud/scanout
 *
 * Command semantics follow the public nocash PSX-SPX GPU documentation.
 * Nothing here uses any console SDK header or structure.
 */
#include "p4hal.h"
#include "p4hal_port.h"
#include "p4hal_dma2d.h"
#include "p4hal_pie.h"

#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#if defined(ESP_PLATFORM)
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
static const char* TAG = "p4hal_gpu";
#define GPU_LOGI(...) ESP_LOGI(TAG, __VA_ARGS__)
#else
#define GPU_LOGI(...) ((void)0)
#endif

/* ---- Kconfig defaults -------------------------------------------------- */

#if P4HAL_TARGET_P4 && defined(CONFIG_P4HAL_PIE_SIMD)
#define P4HAL_USE_PIE 1
#else
#define P4HAL_USE_PIE 0
#endif

#if P4HAL_TARGET_P4 && defined(CONFIG_P4HAL_DUAL_CORE_RASTER)
#define P4HAL_USE_DUAL_CORE 1
#else
#define P4HAL_USE_DUAL_CORE 0
#endif

#ifdef CONFIG_P4HAL_STRIPE_ROWS
#define P4HAL_STRIPE_ROWS CONFIG_P4HAL_STRIPE_ROWS
#else
#define P4HAL_STRIPE_ROWS 12
#endif

#ifdef CONFIG_P4HAL_RASTER_WORKER_PRIO
#define P4HAL_WORKER_PRIO CONFIG_P4HAL_RASTER_WORKER_PRIO
#else
#define P4HAL_WORKER_PRIO 5
#endif

#if P4HAL_TARGET_P4 && defined(CONFIG_P4HAL_SRAM_HOT_FB)
#define P4HAL_USE_HOT_FB 1
#else
#define P4HAL_USE_HOT_FB 0
#endif

#ifdef CONFIG_P4HAL_FAST_MOD5_LUT
#define P4HAL_USE_MOD5_LUT 1
#else
#define P4HAL_USE_MOD5_LUT 0
#endif

#define VRAM_W P4HAL_VRAM_W
#define VRAM_H P4HAL_VRAM_H

#define HOT_FB_MAX_W 320
#define HOT_FB_MAX_H 240
#define HOT_FB_BYTES (HOT_FB_MAX_W * HOT_FB_MAX_H * sizeof(uint16_t)) /* 150 KiB */

/* GP0 command bits (PSX-SPX "GPU Render Polygon/Line/Rectangle Commands") */
#define SEMITRANSP   0x02
#define TEXTURED     0x04
#define EXTRA_VERTEX 0x08
#define GOURAUD      0x10
#define TRIANGLE     0x20

/* 1 MiB VRAM, 128-byte aligned for L2 cache lines & 2D-DMA */
EXT_RAM_BSS_ATTR __attribute__((aligned(128))) static uint16_t
    s_vram_store[VRAM_H * VRAM_W];

static uint16_t* s_vram = s_vram_store;
static unsigned short cur_tpage = 0;
static bool s_gpu_inited = false;

static void gpu_init(void);


typedef struct {
    int x0, y0, x1, y1; /* draw area, inclusive */
    int ox, oy;         /* draw offset */
} SoftState;

static SoftState st = {0, 0, VRAM_W - 1, VRAM_H - 1, 0, 0};

typedef struct {
    int x, y;
} SoftPos;
static SoftPos display_area_px = {0, 0};
static SoftPos display_size_px = {320, 240};
static int display_enabled = 1;

/* ---- Internal HP SRAM Hot-Framebuffer state ---------------------------- */

static uint16_t* s_hot_fb = NULL;
static int s_hot_x0 = 0;
static int s_hot_y0 = 0;
static int s_hot_w = 0;
static int s_hot_h = 0;
static bool s_hot_valid = false;
static bool s_hot_dirty = false;

/* Active render target pointers for the current Draw_FlushBuffer batch */
static uint16_t* s_rt_base = NULL;
static int s_rt_x0 = 0;
static int s_rt_y0 = 0;
static int s_rt_stride = VRAM_W;

/* ---- Branchless saturation & optional 5-bit modulation LUT ------------- */

DRAM_ATTR static const uint8_t sat5[64] = {
    0,  1,  2,  3,  4,  5,  6,  7,  8,  9,  10, 11, 12, 13, 14, 15,
    16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30, 31,
    31, 31, 31, 31, 31, 31, 31, 31, 31, 31, 31, 31, 31, 31, 31, 31,
    31, 31, 31, 31, 31, 31, 31, 31, 31, 31, 31, 31, 31, 31, 31, 31,
};

#if P4HAL_USE_MOD5_LUT
/* Optional 1 KiB 5-bit modulation LUT: mod5_lut[tex5][col5] */
DRAM_ATTR static uint8_t s_mod5_lut[32][32];
static bool s_mod5_lut_ready = false;

static void init_mod5_lut(void) {
    if (s_mod5_lut_ready) return;
    for (int t = 0; t < 32; t++) {
        for (int c = 0; c < 32; c++) {
            int v = (t * (c << 3)) >> 7;
            s_mod5_lut[t][c] = (uint8_t)(v > 31 ? 31 : v);
        }
    }
    s_mod5_lut_ready = true;
}
#endif

/* ---- Per-core private internal DRAM CLUT caches (zero locks) ----------- */

#define CLUT4_WAYS 16
#define CLUT8_WAYS 4

typedef struct {
    uint16_t raw[16];
    uint8_t r[16];
    uint8_t g[16];
    uint8_t b[16];
    uint16_t stp[16];
} UnpackedClut4;

DRAM_ATTR static UnpackedClut4 s_clut4[2][CLUT4_WAYS];
DRAM_ATTR static uint16_t s_clut4_key[2][CLUT4_WAYS];
DRAM_ATTR static uint8_t s_clut4_next[2];

DRAM_ATTR static uint16_t s_clut8[2][CLUT8_WAYS][256];
DRAM_ATTR static uint16_t s_clut8_key[2][CLUT8_WAYS];
DRAM_ATTR static uint8_t s_clut8_next[2];

static void clut_cache_flush_all(void) {
    for (int c = 0; c < 2; c++) {
        for (int i = 0; i < CLUT4_WAYS; i++) s_clut4_key[c][i] = 0xFFFF;
        for (int i = 0; i < CLUT8_WAYS; i++) s_clut8_key[c][i] = 0xFFFF;
        s_clut4_next[c] = 0;
        s_clut8_next[c] = 0;
    }
}

static inline const UnpackedClut4* IRAM_ATTR
clut4_get(int cid, uint16_t id, const uint16_t* src) {
    uint16_t* keys = s_clut4_key[cid];
    for (int i = 0; i < CLUT4_WAYS; i++) {
        if (keys[i] == id) {
            return &s_clut4[cid][i];
        }
    }
    int slot = s_clut4_next[cid]++ & (CLUT4_WAYS - 1);
    UnpackedClut4* dst = &s_clut4[cid][slot];
    for (int i = 0; i < 16; i++) {
        uint16_t tx = src[i];
        dst->raw[i] = tx;
        dst->r[i] = (uint8_t)(tx & 0x1F);
        dst->g[i] = (uint8_t)((tx >> 5) & 0x1F);
        dst->b[i] = (uint8_t)((tx >> 10) & 0x1F);
        dst->stp[i] = (uint16_t)(tx & 0x8000);
    }
    keys[slot] = id;
    return dst;
}

static inline const uint16_t* IRAM_ATTR
clut8_get(int cid, uint16_t id, const uint16_t* src) {
    uint16_t* keys = s_clut8_key[cid];
    for (int i = 0; i < CLUT8_WAYS; i++) {
        if (keys[i] == id) {
            return s_clut8[cid][i];
        }
    }
    int slot = s_clut8_next[cid]++ & (CLUT8_WAYS - 1);
    memcpy(s_clut8[cid][slot], src, 256 * sizeof(uint16_t));
    keys[slot] = id;
    return s_clut8[cid][slot];
}

/* ---- Command batching & dynamic work-stealing stripe state ------------- */

#define MAX_RENDER_CMDS  2048
#define MAX_RAST_STRIPES 64

enum { RCMD_TRI = 0, RCMD_SPRITE, RCMD_TILE, RCMD_LINE };

#define RFLAG_TEXTURED    0x01
#define RFLAG_SEMI        0x02
#define RFLAG_GOURAUD     0x04
#define RFLAG_UNPACKED_8B 0x08 /* cmd->page points to 256x64 u8 unpacked band */
#define RFLAG_NEUTRAL_COL 0x10 /* flat r==g==b==0x80 */
#define RFLAG_TEXWIN      0x20 /* GP0(E2h) texture window is not identity */

typedef struct {
    int16_t x, y;
    uint8_t u, v;
    uint8_t r, g, b;
    uint8_t _pad;
} SV16;

typedef struct {
    SV16 v[3];
    int16_t miny, maxy; /* Clipped screen Y span [miny..maxy] inclusive */
    uint32_t inv32;     /* Precomputed round(2^32/area) when 1<area<0x100000 */
    const void* page;   /* Pinned HP SRAM band or PSRAM VRAM page */
    const uint16_t* clut_src;
    uint16_t clut_id;
    uint8_t type;
    uint8_t flags;
    uint8_t bpp_abr;    /* low2=bpp, bits[3:2]=abr */
    uint8_t band_sh;    /* low4=stride_shift (6/8/10), bits[7:4]=v_base>>6 */
    uint8_t tw_and_u, tw_or_u, tw_and_v, tw_or_v; /* GP0(E2h) window */
} RenderCmd;

/* Current GP0(E2h) texture window, pre-baked into AND/OR masks. */
static uint8_t s_tw_and_u = 0xFF, s_tw_or_u = 0, s_tw_and_v = 0xFF, s_tw_or_v = 0;

static inline void cmd_set_texwin(RenderCmd* cmd) {
    cmd->tw_and_u = s_tw_and_u; cmd->tw_or_u = s_tw_or_u;
    cmd->tw_and_v = s_tw_and_v; cmd->tw_or_v = s_tw_or_v;
    if (s_tw_and_u != 0xFF || s_tw_or_u || s_tw_and_v != 0xFF || s_tw_or_v) {
        cmd->flags |= RFLAG_TEXWIN;
    }
}

EXT_RAM_BSS_ATTR static RenderCmd s_cmds[MAX_RENDER_CMDS];
static int s_cmd_count = 0;
static int s_clip_x0, s_clip_y0, s_clip_x1, s_clip_y1;

typedef struct {
    int16_t sy0, sy1;
} StripeBand;

DRAM_ATTR static StripeBand s_stripes[MAX_RAST_STRIPES];
DRAM_ATTR static int s_num_stripes;
DRAM_ATTR static volatile int s_next_stripe;
DRAM_ATTR static volatile int s_worker_done;
#if P4HAL_USE_DUAL_CORE
static TaskHandle_t s_worker_task = NULL;
#endif

static void flush_render_batch(void);

/* ---- Pixel helpers ----------------------------------------------------- */

static inline uint16_t blend5551(uint16_t back, int fr5, int fg5, int fb5,
                                 int abr) {
    int br = back & 0x1F;
    int bg = (back >> 5) & 0x1F;
    int bb = (back >> 10) & 0x1F;
    int r, g, b;
    switch (abr) {
    case 0:
        r = (br + fr5) >> 1;
        g = (bg + fg5) >> 1;
        b = (bb + fb5) >> 1;
        break;
    case 1:
        r = br + fr5;
        g = bg + fg5;
        b = bb + fb5;
        break;
    case 2:
        r = br - fr5;
        g = bg - fg5;
        b = bb - fb5;
        break;
    default:
        r = br + (fr5 >> 2);
        g = bg + (fg5 >> 2);
        b = bb + (fb5 >> 2);
        break;
    }
    if (r < 0) r = 0; else if (r > 31) r = 31;
    if (g < 0) g = 0; else if (g > 31) g = 31;
    if (b < 0) b = 0; else if (b > 31) b = 31;
    return (uint16_t)(r | (g << 5) | (b << 10));
}

static inline int mod5_fast(int tex5, int col8) {
#if P4HAL_USE_MOD5_LUT
    return (int)s_mod5_lut[tex5][(col8 >> 3) & 31];
#else
    int v = (tex5 * col8) >> 7;
    return (unsigned)v < 64u ? (int)sat5[v] : (v < 0 ? 0 : 31);
#endif
}

static inline uint16_t* rt_row_ptr(int y) {
    return s_rt_base + (size_t)(y - s_rt_y0) * (size_t)s_rt_stride - s_rt_x0;
}

static inline void put_texel(uint16_t* dst, uint16_t texel, int r8, int g8,
                             int b8, int semi, int abr) {
    if (texel == 0) return;
    if (r8 == 0x80 && g8 == 0x80 && b8 == 0x80) {
        if (semi && (texel & 0x8000)) {
            *dst = blend5551(*dst, texel & 0x1F, (texel >> 5) & 0x1F,
                             (texel >> 10) & 0x1F, abr);
        } else {
            *dst = texel;
        }
        return;
    }
    int r = mod5_fast(texel & 0x1F, r8);
    int g = mod5_fast((texel >> 5) & 0x1F, g8);
    int b = mod5_fast((texel >> 10) & 0x1F, b8);
    if (semi && (texel & 0x8000)) {
        *dst = blend5551(*dst, r, g, b, abr);
    } else {
        *dst = (uint16_t)(r | (g << 5) | (b << 10) | (texel & 0x8000));
    }
}

static inline void put_flat(uint16_t* dst, int r8, int g8, int b8, int semi,
                            int abr) {
    int r = r8 >> 3, g = g8 >> 3, b = b8 >> 3;
    if (semi) {
        *dst = blend5551(*dst, r, g, b, abr);
    } else {
        *dst = (uint16_t)(r | (g << 5) | (b << 10));
    }
}

/* ---- PIE-assisted span fill / blend / Gouraud helpers ------------------ */

static inline void IRAM_ATTR fill_span_u16(uint16_t* dst, uint16_t c, int n) {
    if (n <= 0) return;
#if P4HAL_USE_PIE
    if (n >= 16) {
        while (((uintptr_t)dst & 15u) && n > 0) {
            *dst++ = c;
            n--;
        }
        int blocks8 = n >> 3;
        if (blocks8 > 0) {
            p4hal_pie_fill_u16_aligned(dst, c, blocks8);
            dst += blocks8 << 3;
            n &= 7;
        }
    }
#endif
    if (((uintptr_t)dst & 2u) && n > 0) {
        *dst++ = c;
        n--;
    }
    uint32_t cc = (uint32_t)c | ((uint32_t)c << 16);
    uint32_t* q = (uint32_t*)dst;
    for (int k = n >> 1; k > 0; k--) {
        *q++ = cc;
    }
    if (n & 1) {
        *(uint16_t*)q = c;
    }
}

static inline void IRAM_ATTR blend_span_flat(uint16_t* dst, int r5, int g5,
                                             int b5, int abr, int n) {
    if (n <= 0) return;
#if P4HAL_USE_PIE
    if (n >= 16) {
        while (((uintptr_t)dst & 15u) && n > 0) {
            *dst = blend5551(*dst, r5, g5, b5, abr);
            dst++;
            n--;
        }
        int blocks8 = n >> 3;
        if (blocks8 > 0) {
            p4hal_pie_blend_flat_aligned(dst, r5, g5, b5, abr, blocks8);
            dst += blocks8 << 3;
            n &= 7;
        }
    }
#endif
    for (int k = 0; k < n; k++) {
        dst[k] = blend5551(dst[k], r5, g5, b5, abr);
    }
}

/* ---- Per-stripe primitive rasterizers (IRAM) --------------------------- */

static void IRAM_ATTR raster_tile_stripe(const RenderCmd* cmd, int sy0,
                                         int sy1) {
    int ya = cmd->miny > sy0 ? cmd->miny : sy0;
    int yb = cmd->maxy < sy1 ? cmd->maxy : sy1;
    if (ya > yb) return;

    int xa = cmd->v[0].x;
    int xb = cmd->v[1].x;
    int n = xb - xa + 1;
    if (n <= 0) return;

    int semi = (cmd->flags & RFLAG_SEMI) != 0;
    int r5 = cmd->v[0].r >> 3;
    int g5 = cmd->v[0].g >> 3;
    int b5 = cmd->v[0].b >> 3;
    if (!semi) {
        uint16_t c = (uint16_t)(r5 | (g5 << 5) | (b5 << 10));
        for (int y = ya; y <= yb; y++) {
            fill_span_u16(rt_row_ptr(y) + xa, c, n);
        }
    } else {
        int abr = (cmd->bpp_abr >> 2) & 3;
        for (int y = ya; y <= yb; y++) {
            blend_span_flat(rt_row_ptr(y) + xa, r5, g5, b5, abr, n);
        }
    }
}

static void IRAM_ATTR raster_sprite_stripe(const RenderCmd* cmd, int cid,
                                           int sy0, int sy1) {
    int ya = cmd->miny > sy0 ? cmd->miny : sy0;
    int yb = cmd->maxy < sy1 ? cmd->maxy : sy1;
    if (ya > yb) return;

    int x0 = cmd->v[0].x;
    int y0 = cmd->v[0].y;
    int w = cmd->v[1].x;
    int i0 = 0, i1 = w - 1;
    if (x0 + i0 < s_clip_x0) i0 = s_clip_x0 - x0;
    if (x0 + i1 > s_clip_x1) i1 = s_clip_x1 - x0;
    if (i0 > i1) return;

    int bpp = cmd->bpp_abr & 3;
    int abr = (cmd->bpp_abr >> 2) & 3;
    int semi = (cmd->flags & RFLAG_SEMI) != 0;
    int r8 = cmd->v[0].r, g8 = cmd->v[0].g, b8 = cmd->v[0].b;
    int u0 = cmd->v[0].u, v0 = cmd->v[0].v;
    int stride_shift = cmd->band_sh & 0xF;
    int v_base = ((cmd->band_sh >> 4) & 0xF) << 6;
    int unpacked8 = (cmd->flags & RFLAG_UNPACKED_8B) != 0;

    if (bpp == 0) {
        const UnpackedClut4* clut = clut4_get(cid, cmd->clut_id, cmd->clut_src);
        for (int y = ya; y <= yb; y++) {
            uint16_t* row = rt_row_ptr(y);
            int tv = (v0 + (y - y0)) & 0xFF;
            tv = (tv & cmd->tw_and_v) | cmd->tw_or_v;
            if (unpacked8) {
                int lv = (tv - v_base) & 63;
                const uint8_t* trow =
                    (const uint8_t*)cmd->page + ((size_t)lv << 8);
                for (int i = i0; i <= i1; i++) {
                    uint8_t idx = trow[(((u0 + i) & cmd->tw_and_u) | cmd->tw_or_u) & 0xFF];
                    put_texel(&row[x0 + i], clut->raw[idx], r8, g8, b8, semi,
                              abr);
                }
            } else {
                int lv = tv - v_base;
                if (stride_shift == 6) lv &= 63;
                const uint16_t* trow =
                    (const uint16_t*)cmd->page + ((size_t)lv << stride_shift);
                for (int i = i0; i <= i1; i++) {
                    int u = (((u0 + i) & cmd->tw_and_u) | cmd->tw_or_u) & 0xFF;
                    uint16_t hw = trow[u >> 2];
                    uint16_t tx = clut->raw[(hw >> ((u & 3) << 2)) & 0xF];
                    put_texel(&row[x0 + i], tx, r8, g8, b8, semi, abr);
                }
            }
        }
    } else if (bpp == 1) {
        const uint16_t* clut = clut8_get(cid, cmd->clut_id, cmd->clut_src);
        const uint16_t* page = (const uint16_t*)cmd->page;
        for (int y = ya; y <= yb; y++) {
            uint16_t* row = rt_row_ptr(y);
            int tv = (((v0 + (y - y0)) & cmd->tw_and_v) | cmd->tw_or_v) & 0xFF;
            const uint16_t* trow = page + ((size_t)tv << 10);
            for (int i = i0; i <= i1; i++) {
                int u = (((u0 + i) & cmd->tw_and_u) | cmd->tw_or_u) & 0xFF;
                uint16_t hw = trow[u >> 1];
                uint16_t tx = clut[(hw >> ((u & 1) << 3)) & 0xFF];
                put_texel(&row[x0 + i], tx, r8, g8, b8, semi, abr);
            }
        }
    } else {
        const uint16_t* page = (const uint16_t*)cmd->page;
        for (int y = ya; y <= yb; y++) {
            uint16_t* row = rt_row_ptr(y);
            int tv = (((v0 + (y - y0)) & cmd->tw_and_v) | cmd->tw_or_v) & 0xFF;
            const uint16_t* trow = page + ((size_t)tv << 10);
            for (int i = i0; i <= i1; i++) {
                int u = (((u0 + i) & cmd->tw_and_u) | cmd->tw_or_u) & 0xFF;
                put_texel(&row[x0 + i], trow[u], r8, g8, b8, semi,
                          abr);
            }
        }
    }
}

static void IRAM_ATTR raster_line_stripe(const RenderCmd* cmd, int sy0,
                                         int sy1) {
    int x0 = cmd->v[0].x, y0 = cmd->v[0].y;
    int x1 = cmd->v[1].x, y1 = cmd->v[1].y;
    int dx = abs(x1 - x0), sx = x0 < x1 ? 1 : -1;
    int dy = -abs(y1 - y0), sy = y0 < y1 ? 1 : -1;
    int err = dx + dy;
    int steps = dx > -dy ? dx : -dy;
    if (steps == 0) steps = 1;
    int semi = (cmd->flags & RFLAG_SEMI) != 0;
    int abr = (cmd->bpp_abr >> 2) & 3;
    int r0 = cmd->v[0].r, g0 = cmd->v[0].g, b0 = cmd->v[0].b;
    int dr = (int)cmd->v[1].r - r0;
    int dg = (int)cmd->v[1].g - g0;
    int db = (int)cmd->v[1].b - b0;

    for (int i = 0;; i++) {
        if (y0 >= sy0 && y0 <= sy1 && x0 >= s_clip_x0 && x0 <= s_clip_x1) {
            int r = r0 + dr * i / steps;
            int g = g0 + dg * i / steps;
            int b = b0 + db * i / steps;
            put_flat(rt_row_ptr(y0) + x0, r, g, b, semi, abr);
        }
        if (x0 == x1 && y0 == y1) break;
        int e2 = 2 * err;
        if (e2 >= dy) { err += dy; x0 += sx; }
        if (e2 <= dx) { err += dx; y0 += sy; }
    }
}

static void IRAM_ATTR raster_tri_stripe(const RenderCmd* cmd, int cid, int sy0,
                                        int sy1) {
    int ya = cmd->miny > sy0 ? cmd->miny : sy0;
    int yb = cmd->maxy < sy1 ? cmd->maxy : sy1;
    if (ya > yb) return;

    const SV16* a = &cmd->v[0];
    const SV16* b = &cmd->v[1];
    const SV16* c = &cmd->v[2];
    int ax = a->x, ay = a->y;
    int bx = b->x, by = b->y;
    int cx = c->x, cy = c->y;
    int area = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
    if (area <= 0) return;

    int minx = ax < bx ? (ax < cx ? ax : cx) : (bx < cx ? bx : cx);
    int maxx = ax > bx ? (ax > cx ? ax : cx) : (bx > cx ? bx : cx);
    if (minx < s_clip_x0) minx = s_clip_x0;
    if (maxx > s_clip_x1) maxx = s_clip_x1;
    if (minx > maxx) return;

    int miny_full = cmd->miny;
    int dy_skip = ya - miny_full;

    int A0 = by - cy, B0 = cx - bx, C0 = bx * cy - by * cx;
    int A1 = cy - ay, B1 = ax - cx, C1 = cx * ay - cy * ax;
    int A2 = ay - by, B2 = bx - ax, C2 = ax * by - ay * bx;
    int bias0 = (A0 > 0 || (A0 == 0 && B0 > 0)) ? 0 : -1;
    int bias1 = (A1 > 0 || (A1 == 0 && B1 > 0)) ? 0 : -1;
    int bias2 = (A2 > 0 || (A2 == 0 && B2 > 0)) ? 0 : -1;

    /* Compute initial edge functions at miny_full for bit-exact multi-stripe
     * continuity, then step forward by dy_skip rows. */
    int w0_full = A0 * minx + B0 * miny_full + C0 + bias0;
    int w1_full = A1 * minx + B1 * miny_full + C1 + bias1;
    int w2_full = A2 * minx + B2 * miny_full + C2 + bias2;
    int e0r = w0_full - bias0;
    int e1r = w1_full - bias1;
    int e2r = w2_full - bias2;

    int w0row = w0_full + B0 * dy_skip;
    int w1row = w1_full + B1 * dy_skip;
    int w2row = w2_full + B2 * dy_skip;

    typedef long long s64;
    typedef int32_t fx;
    uint32_t inv32 = cmd->inv32;

#define DIV_SHIFT16(num)                                                       \
    (inv32 ? (fx)(((s64)(num) * (s64)inv32) >> 16)                             \
           : (fx)((((s64)(num)) << 16) / (s64)area))
#define GRAD_SETUP(p0, p1, p2, dx_out, dy_out, row_out)                        \
    do {                                                                       \
        s64 _nx = (s64)A0 * (p0) + (s64)A1 * (p1) + (s64)A2 * (p2);            \
        s64 _ny = (s64)B0 * (p0) + (s64)B1 * (p1) + (s64)B2 * (p2);            \
        s64 _nr = (s64)e0r * (p0) + (s64)e1r * (p1) + (s64)e2r * (p2);         \
        (dx_out) = DIV_SHIFT16(_nx);                                           \
        (dy_out) = DIV_SHIFT16(_ny);                                           \
        (row_out) = DIV_SHIFT16(_nr) + (dy_out) * dy_skip;                     \
    } while (0)

    int textured = (cmd->flags & RFLAG_TEXTURED) != 0;
    int semi = (cmd->flags & RFLAG_SEMI) != 0;
    int gouraud = (cmd->flags & RFLAG_GOURAUD) != 0;
    int bpp = cmd->bpp_abr & 3;
    int abr = (cmd->bpp_abr >> 2) & 3;

    fx rrow = 0, grow = 0, brow = 0, urow = 0, vrow = 0;
    fx rdx = 0, rdy = 0, gdx = 0, gdy = 0, bdx = 0, bdy = 0;
    fx udx = 0, udy = 0, vdx = 0, vdy = 0;
    if (gouraud) {
        GRAD_SETUP(a->r, b->r, c->r, rdx, rdy, rrow);
        GRAD_SETUP(a->g, b->g, c->g, gdx, gdy, grow);
        GRAD_SETUP(a->b, b->b, c->b, bdx, bdy, brow);
    }
    if (textured) {
        GRAD_SETUP(a->u, b->u, c->u, udx, udy, urow);
        GRAD_SETUP(a->v, b->v, c->v, vdx, vdy, vrow);
    }
#undef GRAD_SETUP
#undef DIV_SHIFT16

#define COMPUTE_SPAN()                                                         \
    int xl = minx, xr = maxx;                                                  \
    {                                                                          \
        int we[3] = {w0row, w1row, w2row};                                     \
        int Ae[3] = {A0, A1, A2};                                              \
        int empty = 0;                                                         \
        for (int e = 0; e < 3; e++) {                                          \
            int w = we[e], A = Ae[e];                                          \
            if (A == 0) {                                                      \
                if (w < 0) { empty = 1; break; }                               \
            } else if (A > 0) {                                                \
                if (w < 0) {                                                   \
                    int x = minx + (-w + A - 1) / A;                           \
                    if (x > xl) xl = x;                                        \
                }                                                              \
            } else {                                                           \
                if (w < 0) { empty = 1; break; }                               \
                int x = minx + w / (-A);                                       \
                if (x < xr) xr = x;                                            \
            }                                                                  \
        }                                                                      \
        if (empty || xl > xr) continue;                                        \
    }

    /* ---- Fast path 1: Opaque untextured triangles (PIE for n >= 32) ---- */
    if (!textured && !semi) {
        if (!gouraud) {
            uint16_t c16 = (uint16_t)((a->r >> 3) | ((a->g >> 3) << 5) |
                                      ((a->b >> 3) << 10));
            for (int y = ya; y <= yb;
                 y++, w0row += B0, w1row += B1, w2row += B2) {
                COMPUTE_SPAN();
                fill_span_u16(rt_row_ptr(y) + xl, c16, xr - xl + 1);
            }
        } else {
            for (int y = ya; y <= yb; y++, w0row += B0, w1row += B1,
                     w2row += B2, rrow += rdy, grow += gdy, brow += bdy) {
                COMPUTE_SPAN();
                int dx0 = xl - minx;
                fx ri = rrow + (fx)dx0 * rdx;
                fx gi = grow + (fx)dx0 * gdx;
                fx bi = brow + (fx)dx0 * bdx;
                uint16_t* p = rt_row_ptr(y) + xl;
                int n = xr - xl + 1;
#if P4HAL_USE_PIE
                if (n >= 32) {
                    while (((uintptr_t)p & 15u) && n > 0) {
                        *p++ = (uint16_t)((((unsigned)ri >> 19) & 0x1F) |
                                          ((((unsigned)gi >> 19) & 0x1F) << 5) |
                                          ((((unsigned)bi >> 19) & 0x1F) << 10));
                        ri += rdx; gi += gdx; bi += bdx;
                        n--;
                    }
                    int blocks8 = n >> 3;
                    if (blocks8 > 0) {
                        p4hal_pie_gouraud_span_aligned(p, ri, gi, bi, rdx, gdx,
                                                      bdx, blocks8);
                        int step = blocks8 << 3;
                        p += step;
                        ri += rdx * step;
                        gi += gdx * step;
                        bi += bdx * step;
                        n &= 7;
                    }
                }
#endif
                for (int k = 0; k < n; k++) {
                    p[k] = (uint16_t)((((unsigned)ri >> 19) & 0x1F) |
                                      ((((unsigned)gi >> 19) & 0x1F) << 5) |
                                      ((((unsigned)bi >> 19) & 0x1F) << 10));
                    ri += rdx; gi += gdx; bi += bdx;
                }
            }
        }
        return;
    }

    /* ---- Fast path 2: Semi-transparent flat untextured (PIE blend) ----- */
    if (!textured && semi && !gouraud) {
        int r5 = a->r >> 3, g5 = a->g >> 3, b5 = a->b >> 3;
        for (int y = ya; y <= yb;
             y++, w0row += B0, w1row += B1, w2row += B2) {
            COMPUTE_SPAN();
            blend_span_flat(rt_row_ptr(y) + xl, r5, g5, b5, abr, xr - xl + 1);
        }
        return;
    }

    /* ---- Fast path 3: Opaque 4bpp textured (L3_clean: 1 px/iter) ------- */
    if (textured && !semi && bpp == 0 && !(cmd->flags & RFLAG_TEXWIN)) {
        const UnpackedClut4* clut = clut4_get(cid, cmd->clut_id, cmd->clut_src);
        const uint16_t* clut_raw = clut->raw;
        const uint8_t* cr = clut->r;
        const uint8_t* cg = clut->g;
        const uint8_t* cb = clut->b;
        const uint16_t* cstp = clut->stp;
        int unpacked8 = (cmd->flags & RFLAG_UNPACKED_8B) != 0;
        int stride_shift = cmd->band_sh & 0xF;
        int v_base = ((cmd->band_sh >> 4) & 0xF) << 6;
        int neutral = (cmd->flags & RFLAG_NEUTRAL_COL) != 0;

        if (unpacked8) {
            /* 8bpp pre-unpacked SRAM band: single `lbu` per texel! */
            const uint8_t* page8 = (const uint8_t*)cmd->page;
            for (int y = ya; y <= yb; y++, w0row += B0, w1row += B1,
                     w2row += B2, rrow += rdy, grow += gdy, brow += bdy,
                     urow += udy, vrow += vdy) {
                COMPUTE_SPAN();
                int dx0 = xl - minx;
                fx ui = urow + (fx)dx0 * udx;
                fx vi = vrow + (fx)dx0 * vdx;
                uint16_t* dst = rt_row_ptr(y) + xl;
                int n = xr - xl + 1;
                if (gouraud) {
                    fx ri = rrow + (fx)dx0 * rdx;
                    fx gi = grow + (fx)dx0 * gdx;
                    fx bi = brow + (fx)dx0 * bdx;
                    for (int k = 0; k < n; k++) {
                        int u = (ui >> 16) & 0xFF;
                        int lv = (((vi >> 16) & 0xFF) - v_base) & 63;
                        uint8_t idx = page8[(lv << 8) + u];
                        if (clut_raw[idx]) {
                            int r8 = ri >> 16;
                            int g8 = gi >> 16;
                            int b8 = bi >> 16;
                            if (r8 < 0) r8 = 0; else if (r8 > 255) r8 = 255;
                            if (g8 < 0) g8 = 0; else if (g8 > 255) g8 = 255;
                            if (b8 < 0) b8 = 0; else if (b8 > 255) b8 = 255;
                            int r = mod5_fast(cr[idx], r8);
                            int g = mod5_fast(cg[idx], g8);
                            int b = mod5_fast(cb[idx], b8);
                            dst[k] = (uint16_t)(r | (g << 5) | (b << 10) |
                                                cstp[idx]);
                        }
                        ri += rdx; gi += gdx; bi += bdx;
                        ui += udx; vi += vdx;
                    }
                } else if (neutral) {
                    for (int k = 0; k < n; k++) {
                        int u = (ui >> 16) & 0xFF;
                        int lv = (((vi >> 16) & 0xFF) - v_base) & 63;
                        uint16_t tx = clut_raw[page8[(lv << 8) + u]];
                        if (tx) dst[k] = tx;
                        ui += udx; vi += vdx;
                    }
                } else {
                    int r8 = a->r, g8 = a->g, b8 = a->b;
                    for (int k = 0; k < n; k++) {
                        int u = (ui >> 16) & 0xFF;
                        int lv = (((vi >> 16) & 0xFF) - v_base) & 63;
                        uint8_t idx = page8[(lv << 8) + u];
                        if (clut_raw[idx]) {
                            int r = mod5_fast(cr[idx], r8);
                            int g = mod5_fast(cg[idx], g8);
                            int b = mod5_fast(cb[idx], b8);
                            dst[k] = (uint16_t)(r | (g << 5) | (b << 10) |
                                                cstp[idx]);
                        }
                        ui += udx; vi += vdx;
                    }
                }
            }
        } else {
            /* Packed 4bpp (either 64-hw SRAM band or 1024-hw PSRAM page) */
            const uint16_t* page16 = (const uint16_t*)cmd->page;
            for (int y = ya; y <= yb; y++, w0row += B0, w1row += B1,
                     w2row += B2, rrow += rdy, grow += gdy, brow += bdy,
                     urow += udy, vrow += vdy) {
                COMPUTE_SPAN();
                int dx0 = xl - minx;
                fx ui = urow + (fx)dx0 * udx;
                fx vi = vrow + (fx)dx0 * vdx;
                uint16_t* dst = rt_row_ptr(y) + xl;
                int n = xr - xl + 1;
                if (gouraud) {
                    fx ri = rrow + (fx)dx0 * rdx;
                    fx gi = grow + (fx)dx0 * gdx;
                    fx bi = brow + (fx)dx0 * bdx;
                    for (int k = 0; k < n; k++) {
                        int u = (ui >> 16) & 0xFF;
                        int v = (vi >> 16) & 0xFF;
                        int lv = v - v_base;
                        if (stride_shift == 6) lv &= 63;
                        uint16_t hw = page16[(lv << stride_shift) + (u >> 2)];
                        int idx = (hw >> ((u & 3) << 2)) & 0xF;
                        if (clut_raw[idx]) {
                            int r8 = ri >> 16;
                            int g8 = gi >> 16;
                            int b8 = bi >> 16;
                            if (r8 < 0) r8 = 0; else if (r8 > 255) r8 = 255;
                            if (g8 < 0) g8 = 0; else if (g8 > 255) g8 = 255;
                            if (b8 < 0) b8 = 0; else if (b8 > 255) b8 = 255;
                            int r = mod5_fast(cr[idx], r8);
                            int g = mod5_fast(cg[idx], g8);
                            int b = mod5_fast(cb[idx], b8);
                            dst[k] = (uint16_t)(r | (g << 5) | (b << 10) |
                                                cstp[idx]);
                        }
                        ri += rdx; gi += gdx; bi += bdx;
                        ui += udx; vi += vdx;
                    }
                } else if (neutral) {
                    for (int k = 0; k < n; k++) {
                        int u = (ui >> 16) & 0xFF;
                        int v = (vi >> 16) & 0xFF;
                        int lv = v - v_base;
                        if (stride_shift == 6) lv &= 63;
                        uint16_t hw = page16[(lv << stride_shift) + (u >> 2)];
                        uint16_t tx = clut_raw[(hw >> ((u & 3) << 2)) & 0xF];
                        if (tx) dst[k] = tx;
                        ui += udx; vi += vdx;
                    }
                } else {
                    int r8 = a->r, g8 = a->g, b8 = a->b;
                    for (int k = 0; k < n; k++) {
                        int u = (ui >> 16) & 0xFF;
                        int v = (vi >> 16) & 0xFF;
                        int lv = v - v_base;
                        if (stride_shift == 6) lv &= 63;
                        uint16_t hw = page16[(lv << stride_shift) + (u >> 2)];
                        int idx = (hw >> ((u & 3) << 2)) & 0xF;
                        if (clut_raw[idx]) {
                            int r = mod5_fast(cr[idx], r8);
                            int g = mod5_fast(cg[idx], g8);
                            int b = mod5_fast(cb[idx], b8);
                            dst[k] = (uint16_t)(r | (g << 5) | (b << 10) |
                                                cstp[idx]);
                        }
                        ui += udx; vi += vdx;
                    }
                }
            }
        }
        return;
    }

    /* ---- Generic path (semi-transparent textured, 8bpp/15bpp, semi-G) -- */
    const UnpackedClut4* clut4 =
        (textured && bpp == 0) ? clut4_get(cid, cmd->clut_id, cmd->clut_src)
                               : NULL;
    const uint16_t* clut8 =
        (textured && bpp == 1) ? clut8_get(cid, cmd->clut_id, cmd->clut_src)
                               : NULL;
    int unpacked8 = (cmd->flags & RFLAG_UNPACKED_8B) != 0;
    int stride_shift = cmd->band_sh & 0xF;
    int v_base = ((cmd->band_sh >> 4) & 0xF) << 6;

    for (int y = ya; y <= yb; y++, w0row += B0, w1row += B1, w2row += B2,
             rrow += rdy, grow += gdy, brow += bdy, urow += udy, vrow += vdy) {
        COMPUTE_SPAN();
        int dx0 = xl - minx;
        fx ri = rrow + (fx)dx0 * rdx;
        fx gi = grow + (fx)dx0 * gdx;
        fx bi = brow + (fx)dx0 * bdx;
        fx ui = urow + (fx)dx0 * udx;
        fx vi = vrow + (fx)dx0 * vdx;
        uint16_t* row = rt_row_ptr(y);
        for (int x = xl; x <= xr; x++, ri += rdx, gi += gdx, bi += bdx,
                 ui += udx, vi += vdx) {
            int r8 = a->r, g8 = a->g, b8 = a->b;
            if (gouraud) {
                r8 = (int)(ri >> 16);
                g8 = (int)(gi >> 16);
                b8 = (int)(bi >> 16);
                if (r8 < 0) r8 = 0; else if (r8 > 255) r8 = 255;
                if (g8 < 0) g8 = 0; else if (g8 > 255) g8 = 255;
                if (b8 < 0) b8 = 0; else if (b8 > 255) b8 = 255;
            }
            if (textured) {
                int u = (((ui >> 16) & cmd->tw_and_u) | cmd->tw_or_u) & 0xFF;
                int v = (((vi >> 16) & cmd->tw_and_v) | cmd->tw_or_v) & 0xFF;
                uint16_t tx;
                if (bpp == 0) {
                    if (unpacked8) {
                        int lv = (v - v_base) & 63;
                        tx = clut4->raw[((const uint8_t*)cmd->page)[(lv << 8) + u]];
                    } else {
                        int lv = v - v_base;
                        if (stride_shift == 6) lv &= 63;
                        uint16_t hw =
                            ((const uint16_t*)cmd->page)[(lv << stride_shift) +
                                                         (u >> 2)];
                        tx = clut4->raw[(hw >> ((u & 3) << 2)) & 0xF];
                    }
                } else if (bpp == 1) {
                    uint16_t hw =
                        ((const uint16_t*)cmd->page)[(v << 10) + (u >> 1)];
                    tx = clut8[(hw >> ((u & 1) << 3)) & 0xFF];
                } else {
                    tx = ((const uint16_t*)cmd->page)[(v << 10) + u];
                }
                put_texel(&row[x], tx, r8, g8, b8, semi, abr);
            } else {
                put_flat(&row[x], r8, g8, b8, semi, abr);
            }
        }
    }
#undef COMPUTE_SPAN
}

/* ---- Work-stealing stripe drain & Core 1 worker ------------------------ */

static void IRAM_ATTR drain_stripes(int cid) {
    int n_cmds = s_cmd_count;
    int n_stripes = s_num_stripes;
    while (1) {
        int s = __atomic_fetch_add(&s_next_stripe, 1, __ATOMIC_ACQ_REL);
        if (s >= n_stripes) break;
        int sy0 = s_stripes[s].sy0;
        int sy1 = s_stripes[s].sy1;
        for (int i = 0; i < n_cmds; i++) {
            const RenderCmd* cmd = &s_cmds[i];
            if (cmd->maxy < sy0 || cmd->miny > sy1) continue;
            switch (cmd->type) {
            case RCMD_TRI:
                raster_tri_stripe(cmd, cid, sy0, sy1);
                break;
            case RCMD_TILE:
                raster_tile_stripe(cmd, sy0, sy1);
                break;
            case RCMD_SPRITE:
                raster_sprite_stripe(cmd, cid, sy0, sy1);
                break;
            case RCMD_LINE:
                raster_line_stripe(cmd, sy0, sy1);
                break;
            }
        }
    }
}

#if P4HAL_USE_DUAL_CORE
static void IRAM_ATTR raster_worker_task(void* arg) {
    (void)arg;
    while (1) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        drain_stripes(1);
        __atomic_store_n(&s_worker_done, 1, __ATOMIC_RELEASE);
    }
}
#endif

/* ---- SRAM Hot-Framebuffer management ----------------------------------- */

static void hot_fb_writeback(void) {
    if (!s_hot_fb || !s_hot_valid || !s_hot_dirty) {
        return;
    }
    if (!p4hal_dma2d_sram_to_vram(s_hot_fb, s_hot_w, s_hot_h, s_vram,
                                    s_hot_x0, s_hot_y0)) {
        for (int y = 0; y < s_hot_h; y++) {
            memcpy(s_vram + (size_t)(s_hot_y0 + y) * VRAM_W + s_hot_x0,
                   s_hot_fb + (size_t)y * (size_t)s_hot_w,
                   (size_t)s_hot_w * sizeof(uint16_t));
        }
    }
    s_hot_dirty = false;
}

static bool hot_fb_overlaps_rect(int x, int y, int w, int h) {
    if (!s_hot_valid || w <= 0 || h <= 0) return false;
    return (x < s_hot_x0 + s_hot_w) && (x + w > s_hot_x0) &&
           (y < s_hot_y0 + s_hot_h) && (y + h > s_hot_y0);
}

static void prepare_render_target(void) {
#if P4HAL_USE_HOT_FB
    int cw = s_clip_x1 - s_clip_x0 + 1;
    int ch = s_clip_y1 - s_clip_y0 + 1;
    if (s_hot_fb && cw > 0 && ch > 0 && cw <= HOT_FB_MAX_W &&
        ch <= HOT_FB_MAX_H && s_clip_x0 >= 0 && s_clip_y0 >= 0 &&
        s_clip_x1 < VRAM_W && s_clip_y1 < VRAM_H) {
        /* Align hot-FB width to multiple of 8 pixels for PIE 128-bit scanout */
        int aligned_w = (cw + 7) & ~7;
        if (s_clip_x0 + aligned_w > VRAM_W) aligned_w = cw;
        if (aligned_w > HOT_FB_MAX_W) aligned_w = HOT_FB_MAX_W;

        bool same_region = s_hot_valid && (s_hot_x0 == s_clip_x0) &&
                           (s_hot_y0 == s_clip_y0) && (s_hot_w == aligned_w) &&
                           (s_hot_h == ch);
        if (!same_region) {
            hot_fb_writeback();
            s_hot_x0 = s_clip_x0;
            s_hot_y0 = s_clip_y0;
            s_hot_w = aligned_w;
            s_hot_h = ch;
            s_hot_valid = true;

            /* Skip VRAM->SRAM load if first command overwrites the whole FB */
            bool full_overwrite = false;
            if (s_cmd_count > 0 && s_cmds[0].type == RCMD_TILE &&
                !(s_cmds[0].flags & RFLAG_SEMI) &&
                s_cmds[0].v[0].x <= s_clip_x0 &&
                s_cmds[0].v[1].x >= s_clip_x1 &&
                s_cmds[0].miny <= s_clip_y0 && s_cmds[0].maxy >= s_clip_y1) {
                full_overwrite = true;
            }
            if (!full_overwrite) {
                if (!p4hal_dma2d_vram_to_sram(s_vram, s_hot_x0, s_hot_y0,
                                                s_hot_fb, s_hot_w, s_hot_h)) {
                    for (int y = 0; y < s_hot_h; y++) {
                        memcpy(s_hot_fb + (size_t)y * (size_t)s_hot_w,
                               s_vram + (size_t)(s_hot_y0 + y) * VRAM_W +
                                   s_hot_x0,
                               (size_t)s_hot_w * sizeof(uint16_t));
                    }
                }
            }
        }
        s_rt_base = s_hot_fb;
        s_rt_x0 = s_hot_x0;
        s_rt_y0 = s_hot_y0;
        s_rt_stride = s_hot_w;
        s_hot_dirty = true;
        return;
    }
#endif
    /* Direct PSRAM VRAM target */
    hot_fb_writeback();
    s_rt_base = s_vram;
    s_rt_x0 = 0;
    s_rt_y0 = 0;
    s_rt_stride = VRAM_W;
}

static void flush_render_batch(void) {
    if (s_cmd_count <= 0) return;

    prepare_render_target();

    /* Partition active clip height into dynamic horizontal stripes */
    int h = s_clip_y1 - s_clip_y0 + 1;
    if (h <= 0) {
        s_cmd_count = 0;
        p4hal_tcache_unpin_all();
        return;
    }

    int stripe_h = P4HAL_STRIPE_ROWS;
    if (stripe_h < 4) stripe_h = 4;
    int n_stripes = (h + stripe_h - 1) / stripe_h;
    if (n_stripes > MAX_RAST_STRIPES) {
        n_stripes = MAX_RAST_STRIPES;
        stripe_h = (h + n_stripes - 1) / n_stripes;
    }
    int y = s_clip_y0;
    s_num_stripes = 0;
    while (y <= s_clip_y1 && s_num_stripes < MAX_RAST_STRIPES) {
        int y_end = y + stripe_h - 1;
        if (y_end > s_clip_y1) y_end = s_clip_y1;
        s_stripes[s_num_stripes].sy0 = (int16_t)y;
        s_stripes[s_num_stripes].sy1 = (int16_t)y_end;
        s_num_stripes++;
        y = y_end + 1;
    }

    __atomic_store_n(&s_next_stripe, 0, __ATOMIC_RELEASE);

#if P4HAL_USE_DUAL_CORE
    if (s_worker_task && s_num_stripes > 1 && s_cmd_count >= 4) {
        __atomic_store_n(&s_worker_done, 0, __ATOMIC_RELEASE);
        xTaskNotifyGive(s_worker_task);
        drain_stripes(0);
        while (!__atomic_load_n(&s_worker_done, __ATOMIC_ACQUIRE)) {
            /* Short spin until Core 1 finishes its last 12-row stripe */
        }
    } else
#endif
    {
        drain_stripes(0);
    }

    s_cmd_count = 0;
    p4hal_tcache_unpin_all();
}

/* ---- Primitive command recording --------------------------------------- */

static void resolve_tex_for_cmd(RenderCmd* cmd, uint16_t tpage, uint16_t clut,
                                int min_v, int max_v) {
    int bpp = (tpage >> 7) & 3;
    int abr = (tpage >> 5) & 3;
    int px = (tpage & 0xF) * 64;
    int py = ((tpage >> 4) & 1) * 256;

    cmd->bpp_abr = (uint8_t)((bpp & 3) | ((abr & 3) << 2));
    cmd->clut_id = clut;
    cmd->clut_src =
        s_vram + (size_t)((clut >> 6) & 0x1FF) * VRAM_W + (clut & 0x3F) * 16;

    /* Try pinning a single 64-row 4bpp band in internal HP SRAM via 2D-DMA */
    if (bpp == 0 && !(cmd->flags & RFLAG_TEXWIN) && ((min_v >> 6) == (max_v >> 6))) {
        int band = (min_v >> 6) & 3;
        P4halTexBand tb;
        if (p4hal_tcache_pin_4bpp_band(s_vram, tpage & 0x1F, band, &tb)) {
            cmd->page = tb.data;
            if (tb.is_unpacked_8bpp) {
                cmd->flags |= RFLAG_UNPACKED_8B;
                cmd->band_sh = (uint8_t)(8 | ((band & 3) << 4));
            } else {
                cmd->band_sh = (uint8_t)(6 | ((band & 3) << 4));
            }
            return;
        }
    }

    /* Fallback: direct PSRAM VRAM texture page */
    cmd->page = s_vram + (size_t)py * VRAM_W + px;
    cmd->band_sh = 10; /* stride_shift = 10 (1024 halfwords), v_base = 0 */
}

static void record_tri(const SV16* a, const SV16* b, const SV16* c,
                       int textured, uint16_t tpage, uint16_t clut, int semi,
                       int gouraud) {
    int ax = a->x + st.ox, ay = a->y + st.oy;
    int bx = b->x + st.ox, by = b->y + st.oy;
    int cx = c->x + st.ox, cy = c->y + st.oy;

    int area = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
    if (area == 0) return;

    SV16 va = *a, vb = *b, vc = *c;
    va.x = (int16_t)ax; va.y = (int16_t)ay;
    vb.x = (int16_t)bx; vb.y = (int16_t)by;
    vc.x = (int16_t)cx; vc.y = (int16_t)cy;
    if (area < 0) {
        SV16 tmp = vb; vb = vc; vc = tmp;
        area = -area;
    }

    int minx = va.x < vb.x ? (va.x < vc.x ? va.x : vc.x)
                           : (vb.x < vc.x ? vb.x : vc.x);
    int maxx = va.x > vb.x ? (va.x > vc.x ? va.x : vc.x)
                           : (vb.x > vc.x ? vb.x : vc.x);
    int miny = va.y < vb.y ? (va.y < vc.y ? va.y : vc.y)
                           : (vb.y < vc.y ? vb.y : vc.y);
    int maxy = va.y > vb.y ? (va.y > vc.y ? va.y : vc.y)
                           : (vb.y > vc.y ? vb.y : vc.y);

    /* PSX GPU drops polygons wider than 1023 or taller than 511 */
    if ((maxx - minx) > 1023 || (maxy - miny) > 511) return;

    if (minx < st.x0) minx = st.x0;
    if (maxx > st.x1) maxx = st.x1;
    if (miny < st.y0) miny = st.y0;
    if (maxy > st.y1) maxy = st.y1;
    if (minx > maxx || miny > maxy) return;

    if (s_cmd_count >= MAX_RENDER_CMDS) {
        flush_render_batch();
    }
    if (s_cmd_count == 0) {
        s_clip_x0 = st.x0; s_clip_y0 = st.y0;
        s_clip_x1 = st.x1; s_clip_y1 = st.y1;
    }

    RenderCmd* cmd = &s_cmds[s_cmd_count++];
    cmd->type = RCMD_TRI;
    cmd->v[0] = va;
    cmd->v[1] = vb;
    cmd->v[2] = vc;
    cmd->miny = (int16_t)miny;
    cmd->maxy = (int16_t)maxy;
    cmd->inv32 = (area > 1 && area < 0x100000)
                     ? (uint32_t)(((1ULL << 32) + ((uint32_t)area >> 1)) /
                                  (uint32_t)area)
                     : 0u;
    cmd->flags = (uint8_t)((textured ? RFLAG_TEXTURED : 0) |
                           (semi ? RFLAG_SEMI : 0) |
                           (gouraud ? RFLAG_GOURAUD : 0) |
                           (!gouraud && va.r == 0x80 && va.g == 0x80 &&
                                    va.b == 0x80
                                ? RFLAG_NEUTRAL_COL
                                : 0));
    cmd_set_texwin(cmd);

    if (textured) {
        int min_v = va.v < vb.v ? (va.v < vc.v ? va.v : vc.v)
                                : (vb.v < vc.v ? vb.v : vc.v);
        int max_v = va.v > vb.v ? (va.v > vc.v ? va.v : vc.v)
                                : (vb.v > vc.v ? vb.v : vc.v);
        resolve_tex_for_cmd(cmd, tpage, clut, min_v, max_v);
    } else {
        cmd->page = NULL;
        cmd->clut_src = NULL;
        cmd->clut_id = 0;
        cmd->bpp_abr = (uint8_t)(((tpage >> 5) & 3) << 2);
        cmd->band_sh = 0;
    }
}

/* ======================================================================== */
/* Initialisation & scanout                                                 */
/* ======================================================================== */

static void gpu_init(void) {
    if (s_gpu_inited) return;
    s_gpu_inited = true;

    s_vram = s_vram_store;
    clut_cache_flush_all();
#if P4HAL_USE_MOD5_LUT
    init_mod5_lut();
#endif

#if P4HAL_USE_HOT_FB
    /* Allocate the contiguous 150 KiB SRAM hot-FB before the texture cache
     * slices internal SRAM into 8-16 KiB bands. */
    size_t free_int =
        heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (free_int >= HOT_FB_BYTES + (96 * 1024)) {
        s_hot_fb = heap_caps_aligned_calloc(
            128, 1, HOT_FB_BYTES,
            MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA | MALLOC_CAP_8BIT);
    }
    GPU_LOGI("SRAM hot-FB: %s (%u KiB)",
             s_hot_fb ? "enabled" : "disabled (PSRAM fallback)",
             (unsigned)(HOT_FB_BYTES / 1024));
#endif

    p4hal_dma2d_init();

#if P4HAL_USE_DUAL_CORE
    if (!s_worker_task) {
        BaseType_t ok = xTaskCreatePinnedToCore(
            raster_worker_task, "p4hal_rast1", 4096, NULL, P4HAL_WORKER_PRIO,
            &s_worker_task, 1);
        GPU_LOGI("dual-core stripe worker (core 1, prio %d, %d rows): %s",
                 P4HAL_WORKER_PRIO, P4HAL_STRIPE_ROWS,
                 ok == pdPASS ? "ready" : "FAILED");
    }
#endif
}

uint16_t* p4hal_gpu_vram(void) {
    gpu_init();
    flush_render_batch();
    hot_fb_writeback();
    return s_vram;
}

void p4hal_gpu_flush(void) {
    gpu_init();
    flush_render_batch();
}

void p4hal_gpu_scanout_rgb565(uint16_t* dst_rgb565, int x, int y, int w,
                              int h) {
    if (!dst_rgb565 || w <= 0 || h <= 0) return;
    gpu_init();

    const uint16_t* src_base = s_vram;
    int src_stride = VRAM_W;
    int sx = x, sy = y;

    if (s_hot_fb && s_hot_valid && x >= s_hot_x0 && y >= s_hot_y0 &&
        x + w <= s_hot_x0 + s_hot_w && y + h <= s_hot_y0 + s_hot_h) {
        src_base = s_hot_fb; /* zero-PSRAM-read scanout from the hot-FB */
        src_stride = s_hot_w;
        sx = x - s_hot_x0;
        sy = y - s_hot_y0;
    } else if (s_hot_dirty) {
        hot_fb_writeback();
    }

    for (int row = 0; row < h; row++) {
        const uint16_t* sp =
            src_base + (size_t)((sy + row) & (VRAM_H - 1)) * (size_t)src_stride + sx;
        uint16_t* dp = dst_rgb565 + (size_t)row * (size_t)w;
        int n = w;
#if P4HAL_USE_PIE
        if ((((uintptr_t)sp | (uintptr_t)dp) & 15u) == 0u && n >= 8) {
            int blocks8 = n >> 3;
            p4hal_pie_bgr555_to_rgb565_aligned(sp, dp, blocks8);
            int done = blocks8 << 3;
            sp += done;
            dp += done;
            n &= 7;
        }
#endif
        for (int i = 0; i < n; i++) {
            uint16_t p = sp[i];
            uint16_t r = (uint16_t)((p & 0x001Fu) << 11);
            uint16_t g5 = (uint16_t)((p & 0x03E0u) << 1);
            uint16_t g0 = (uint16_t)((p & 0x0200u) >> 4);
            uint16_t b = (uint16_t)((p & 0x7C00u) >> 10);
            dp[i] = (uint16_t)(r | g5 | g0 | b);
        }
    }
}

/* ======================================================================== */
/* VRAM transfer commands                                                   */
/* ======================================================================== */

static void vram_fill(int x, int y, int w, int h, uint32_t rgb) {
    gpu_init();
    if (w <= 0 || h <= 0) return;

    flush_render_batch();
    clut_cache_flush_all();
    p4hal_tcache_invalidate_rect(x, y, w, h);

    if (w > VRAM_W) w = VRAM_W;
    if (h > VRAM_H) h = VRAM_H;
    uint8_t r = (uint8_t)rgb, g = (uint8_t)(rgb >> 8), b = (uint8_t)(rgb >> 16);
    uint16_t c = (uint16_t)((r >> 3) | ((g >> 3) << 5) | ((b >> 3) << 10));

    if (s_hot_fb && s_hot_valid && x >= s_hot_x0 && y >= s_hot_y0 &&
        x + w <= s_hot_x0 + s_hot_w && y + h <= s_hot_y0 + s_hot_h) {
        int lx = x - s_hot_x0, ly = y - s_hot_y0;
        for (int yy = 0; yy < h; yy++) {
            fill_span_u16(s_hot_fb + (size_t)(ly + yy) * (size_t)s_hot_w + lx,
                          c, w);
        }
        s_hot_dirty = true;
        return;
    }

    if (hot_fb_overlaps_rect(x, y, w, h)) {
        hot_fb_writeback();
        s_hot_valid = false;
    }

    if (x >= 0 && y >= 0 && x + w <= VRAM_W && y + h <= VRAM_H) {
        for (int yy = 0; yy < h; yy++) {
            fill_span_u16(s_vram + (size_t)(y + yy) * VRAM_W + x, c, w);
        }
    } else {
        for (int yy = 0; yy < h; yy++) {
            uint16_t* row = s_vram + ((y + yy) & (VRAM_H - 1)) * VRAM_W;
            for (int xx = 0; xx < w; xx++) row[(x + xx) & (VRAM_W - 1)] = c;
        }
    }
}

static void vram_copy(int sx, int sy, int dx, int dy, int w, int h) {
    gpu_init();
    if (w <= 0 || h <= 0) return;

    flush_render_batch();
    clut_cache_flush_all();

    if (hot_fb_overlaps_rect(sx, sy, w, h) || hot_fb_overlaps_rect(dx, dy, w, h)) {
        hot_fb_writeback();
        s_hot_valid = false;
    }
    p4hal_tcache_invalidate_rect(dx, dy, w, h);

    bool inside = sx + w <= VRAM_W && dx + w <= VRAM_W && sy + h <= VRAM_H &&
                  dy + h <= VRAM_H;
    if (inside && p4hal_dma2d_move_image(s_vram, sx, sy, dx, dy, w, h)) {
        return;
    }
    if (inside) {
        if (dy <= sy) {
            for (int r = 0; r < h; r++) {
                memmove(s_vram + (size_t)(dy + r) * VRAM_W + dx,
                        s_vram + (size_t)(sy + r) * VRAM_W + sx,
                        (size_t)w * sizeof(uint16_t));
            }
        } else {
            for (int r = h - 1; r >= 0; r--) {
                memmove(s_vram + (size_t)(dy + r) * VRAM_W + dx,
                        s_vram + (size_t)(sy + r) * VRAM_W + sx,
                        (size_t)w * sizeof(uint16_t));
            }
        }
    } else {
        /* Wrapping copy: pixel by pixel, hardware order (row major). */
        for (int r = 0; r < h; r++) {
            for (int c = 0; c < w; c++) {
                uint16_t p = s_vram[((sy + r) & (VRAM_H - 1)) * VRAM_W +
                                    ((sx + c) & (VRAM_W - 1))];
                s_vram[((dy + r) & (VRAM_H - 1)) * VRAM_W +
                       ((dx + c) & (VRAM_W - 1))] = p;
            }
        }
    }
    p4hal_tcache_sync_vram_rows(s_vram, dy & (VRAM_H - 1),
                                h > VRAM_H - (dy & (VRAM_H - 1))
                                    ? VRAM_H - (dy & (VRAM_H - 1))
                                    : h);
}

/* CPU->VRAM transfer state (GP0 A0h): pixels arrive two per word. */
typedef struct {
    bool active;
    int x, y, w, h;
    int cx, cy;           /* next pixel, relative to (x, y) */
    bool direct;          /* rectangle fits: rows are contiguous in VRAM */
} XferIn;
static XferIn s_xin;

/* VRAM->CPU transfer state (GP0 C0h). */
typedef struct {
    bool active;
    int x, y, w, h;
    int cx, cy;
} XferOut;
static XferOut s_xout;
static uint32_t s_gpuread_latch = 0;

static void xfer_in_begin(int x, int y, int w, int h) {
    gpu_init();
    flush_render_batch();
    clut_cache_flush_all();
    p4hal_tcache_invalidate_rect(x, y, w, h);
    if (hot_fb_overlaps_rect(x, y, w, h)) {
        hot_fb_writeback();
        s_hot_valid = false;
    }
    s_xin.active = true;
    s_xin.x = x; s_xin.y = y; s_xin.w = w; s_xin.h = h;
    s_xin.cx = 0; s_xin.cy = 0;
    s_xin.direct = x + w <= VRAM_W && y + h <= VRAM_H;
}

static inline void xfer_in_pixel(uint16_t p) {
    if (!s_xin.active) return;
    int vx = (s_xin.x + s_xin.cx) & (VRAM_W - 1);
    int vy = (s_xin.y + s_xin.cy) & (VRAM_H - 1);
    s_vram[vy * VRAM_W + vx] = p;
    if (++s_xin.cx >= s_xin.w) {
        s_xin.cx = 0;
        if (++s_xin.cy >= s_xin.h) {
            s_xin.active = false;
            p4hal_tcache_sync_vram_rows(s_vram, s_xin.y & (VRAM_H - 1),
                                        s_xin.h > VRAM_H - (s_xin.y & (VRAM_H - 1))
                                            ? VRAM_H - (s_xin.y & (VRAM_H - 1))
                                            : s_xin.h);
        }
    }
}

/* Bulk path for whole-row payloads: returns words consumed. */
static size_t xfer_in_bulk(const uint32_t* words, size_t n) {
    size_t used = 0;
    /* Fast path: pixel-aligned at row start, even width, fitting rectangle. */
    if (s_xin.direct && s_xin.cx == 0 && (s_xin.w & 1) == 0) {
        size_t row_words = (size_t)s_xin.w >> 1;
        int rows_left = s_xin.h - s_xin.cy;
        size_t full_rows = n / row_words;
        if ((int)full_rows > rows_left) full_rows = (size_t)rows_left;
        if (full_rows > 0) {
            const uint16_t* src = (const uint16_t*)words;
            int y0 = s_xin.y + s_xin.cy;
            if (!(s_xin.cy == 0 && (int)full_rows == s_xin.h &&
                  row_words * full_rows >= 512 &&
                  p4hal_dma2d_load_image(s_vram, s_xin.x, y0, s_xin.w,
                                         (int)full_rows, src))) {
                for (size_t r = 0; r < full_rows; r++) {
                    memcpy(s_vram + (size_t)(y0 + (int)r) * VRAM_W + s_xin.x,
                           src + r * (size_t)s_xin.w,
                           (size_t)s_xin.w * sizeof(uint16_t));
                }
                p4hal_tcache_sync_vram_rows(s_vram, y0, (int)full_rows);
            }
            used = full_rows * row_words;
            s_xin.cy += (int)full_rows;
            if (s_xin.cy >= s_xin.h) s_xin.active = false;
        }
    }
    while (used < n && s_xin.active) {
        uint32_t w = words[used++];
        xfer_in_pixel((uint16_t)w);
        xfer_in_pixel((uint16_t)(w >> 16));
    }
    return used;
}

static uint16_t xfer_out_pixel(void) {
    if (!s_xout.active) return 0;
    int vx = (s_xout.x + s_xout.cx) & (VRAM_W - 1);
    int vy = (s_xout.y + s_xout.cy) & (VRAM_H - 1);
    uint16_t p = s_vram[vy * VRAM_W + vx];
    if (++s_xout.cx >= s_xout.w) {
        s_xout.cx = 0;
        if (++s_xout.cy >= s_xout.h) s_xout.active = false;
    }
    return p;
}

uint32_t p4hal_gpu_read(void) {
    if (s_xout.active) {
        uint32_t lo = xfer_out_pixel();
        uint32_t hi = xfer_out_pixel();
        s_gpuread_latch = lo | (hi << 16);
    }
    return s_gpuread_latch;
}

/* ======================================================================== */
/* Primitive decoding (one complete GP0 command)                            */
/* ======================================================================== */

static inline int16_t s11(uint32_t v) {
    return (int16_t)((((int)v & 0x7FF) ^ 1024) - 1024);
}

static inline void batch_begin_cmd(void) {
    if (s_cmd_count >= MAX_RENDER_CMDS) flush_render_batch();
    if (s_cmd_count == 0) {
        s_clip_x0 = st.x0; s_clip_y0 = st.y0;
        s_clip_x1 = st.x1; s_clip_y1 = st.y1;
    }
}

static void draw_polygon(const uint32_t* p) {
    uint32_t code = p[0] >> 24;
    bool textured = (code & TEXTURED) != 0;
    bool gouraud = (code & GOURAUD) != 0;
    bool semi = (code & SEMITRANSP) != 0;
    bool modulate = !((code & 1) && textured); /* bit0 = raw texture */
    int n = (code & EXTRA_VERTEX) ? 4 : 3;
    uint16_t tpage = cur_tpage, clut = 0;
    SV16 v[4];

    uint8_t r0 = (uint8_t)p[0], g0 = (uint8_t)(p[0] >> 8), b0 = (uint8_t)(p[0] >> 16);
    const uint32_t* q = p + 1;
    for (int i = 0; i < n; i++) {
        v[i].r = r0; v[i].g = g0; v[i].b = b0;
        if (i > 0 && gouraud) {
            v[i].r = (uint8_t)q[0];
            v[i].g = (uint8_t)(q[0] >> 8);
            v[i].b = (uint8_t)(q[0] >> 16);
            q++;
        }
        v[i].x = s11(q[0]);
        v[i].y = s11(q[0] >> 16);
        q++;
        if (textured) {
            v[i].u = (uint8_t)q[0];
            v[i].v = (uint8_t)(q[0] >> 8);
            if (i == 0) clut = (uint16_t)(q[0] >> 16);
            else if (i == 1) tpage = (uint16_t)(q[0] >> 16);
            q++;
        } else {
            v[i].u = v[i].v = 0;
        }
        v[i]._pad = 0;
    }
    if (textured) {
        /* Polygon texpage attribute updates GPUSTAT texpage bits (and the
         * E1h draw mode) like the hardware does. */
        cur_tpage = (uint16_t)((cur_tpage & ~0x09FFu) | (tpage & 0x09FFu));
    } else {
        tpage = cur_tpage;
    }
    if (!modulate) {
        for (int i = 0; i < n; i++) v[i].r = v[i].g = v[i].b = 0x80;
    }
    record_tri(&v[0], &v[1], &v[2], textured, tpage, clut, semi, gouraud);
    if (n == 4) {
        record_tri(&v[1], &v[3], &v[2], textured, tpage, clut, semi, gouraud);
    }
}

static void draw_line_segment(const SV16* a, const SV16* b, bool semi) {
    int ya = a->y < b->y ? a->y : b->y;
    int yb = a->y > b->y ? a->y : b->y;
    if (ya < st.y0) ya = st.y0;
    if (yb > st.y1) yb = st.y1;
    if (ya > yb) return;
    if (abs(a->x - b->x) > 1023 || abs(a->y - b->y) > 511) return;
    batch_begin_cmd();
    RenderCmd* cmd = &s_cmds[s_cmd_count++];
    memset(cmd, 0, sizeof(*cmd));
    cmd->type = RCMD_LINE;
    cmd->v[0] = *a;
    cmd->v[1] = *b;
    cmd->miny = (int16_t)ya;
    cmd->maxy = (int16_t)yb;
    cmd->flags = (uint8_t)(semi ? RFLAG_SEMI : 0);
    cmd->bpp_abr = (uint8_t)(((cur_tpage >> 5) & 3) << 2);
}

/* Poly-line state: vertices may arrive across several FIFO flushes. */
static struct {
    bool active;
    bool gouraud, semi;
    bool have_prev;
    bool expect_color;     /* gouraud: next word is a colour */
    SV16 prev;
    uint8_t r, g, b;       /* colour for the next vertex */
} s_pl;

static void draw_line(const uint32_t* p) {
    uint32_t code = p[0] >> 24;
    bool gouraud = (code & GOURAUD) != 0;
    bool semi = (code & SEMITRANSP) != 0;
    SV16 a = {0}, b = {0};
    a.r = (uint8_t)p[0]; a.g = (uint8_t)(p[0] >> 8); a.b = (uint8_t)(p[0] >> 16);
    a.x = (int16_t)(s11(p[1]) + st.ox);
    a.y = (int16_t)(s11(p[1] >> 16) + st.oy);
    const uint32_t* q = p + 2;
    if (gouraud) {
        b.r = (uint8_t)q[0]; b.g = (uint8_t)(q[0] >> 8); b.b = (uint8_t)(q[0] >> 16);
        q++;
    } else {
        b.r = a.r; b.g = a.g; b.b = a.b;
    }
    b.x = (int16_t)(s11(q[0]) + st.ox);
    b.y = (int16_t)(s11(q[0] >> 16) + st.oy);
    draw_line_segment(&a, &b, semi);
}

static void draw_rect(const uint32_t* p) {
    uint32_t code = p[0] >> 24;
    bool textured = (code & TEXTURED) != 0;
    bool semi = (code & SEMITRANSP) != 0;
    bool modulate = !((code & 1) && textured);
    SV16 v0 = {0};
    uint16_t clut = 0;
    v0.r = (uint8_t)p[0]; v0.g = (uint8_t)(p[0] >> 8); v0.b = (uint8_t)(p[0] >> 16);
    if (!modulate) v0.r = v0.g = v0.b = 0x80;
    v0.x = s11(p[1]);
    v0.y = s11(p[1] >> 16);
    const uint32_t* q = p + 2;
    if (textured) {
        v0.u = (uint8_t)q[0];
        v0.v = (uint8_t)(q[0] >> 8);
        clut = (uint16_t)(q[0] >> 16);
        q++;
    }
    int w, h;
    switch ((code >> 3) & 3) {
    case 0: w = (int)(q[0] & 0x3FF); h = (int)((q[0] >> 16) & 0x1FF); break;
    case 1: w = h = 1; break;
    case 2: w = h = 8; break;
    default: w = h = 16; break;
    }
    if (w <= 0 || h <= 0) return;

    int x0 = v0.x + st.ox;
    int y0 = v0.y + st.oy;
    int xa = x0 < st.x0 ? st.x0 : x0;
    int xb = x0 + w - 1 > st.x1 ? st.x1 : x0 + w - 1;
    int ya = y0 < st.y0 ? st.y0 : y0;
    int yb = y0 + h - 1 > st.y1 ? st.y1 : y0 + h - 1;
    if (xa > xb || ya > yb) return;

    batch_begin_cmd();
    RenderCmd* cmd = &s_cmds[s_cmd_count++];
    memset(cmd, 0, sizeof(*cmd));
    cmd->miny = (int16_t)ya;
    cmd->maxy = (int16_t)yb;
    if (textured) {
        cmd->type = RCMD_SPRITE;
        cmd->v[0] = v0;
        cmd->v[0].x = (int16_t)x0;
        cmd->v[0].y = (int16_t)y0;
        cmd->v[1].x = (int16_t)w;
        cmd->v[1].y = (int16_t)h;
        cmd->flags = (uint8_t)(RFLAG_TEXTURED | (semi ? RFLAG_SEMI : 0));
        cmd_set_texwin(cmd);
        int min_v = (v0.v + (ya - y0)) & 0xFF;
        int max_v = (v0.v + (yb - y0)) & 0xFF;
        if (max_v < min_v) { min_v = 0; max_v = 255; }
        resolve_tex_for_cmd(cmd, cur_tpage, clut, min_v, max_v);
    } else {
        cmd->type = RCMD_TILE;
        cmd->v[0] = v0;
        cmd->v[0].x = (int16_t)xa;
        cmd->v[1].x = (int16_t)xb;
        cmd->flags = (uint8_t)(semi ? RFLAG_SEMI : 0);
        cmd->bpp_abr = (uint8_t)(((cur_tpage >> 5) & 3) << 2);
    }
}

/* ======================================================================== */
/* GP0 command FIFO                                                         */
/* ======================================================================== */

static uint32_t s_draw_mode_e1 = 0;   /* last E1h word (for GPUSTAT) */
static uint32_t s_e2 = 0, s_e3 = 0, s_e4 = 0, s_e5 = 0, s_e6 = 0;
static uint32_t s_fifo[16];
static int s_fifo_len = 0;
static int s_fifo_need = 0;

/* Total words of a GP0 command given its first word (0 = poly-line). */
static int gp0_command_words(uint32_t w0) {
    uint32_t c = w0 >> 24;
    switch (c >> 5) {
    case 1: { /* 20h..3Fh polygon */
        int n = (c & EXTRA_VERTEX) ? 4 : 3;
        int per = 1 + ((c & TEXTURED) ? 1 : 0);
        int words = 1 + n * per;
        if (c & GOURAUD) words += n - 1;
        return words;
    }
    case 2: /* 40h..5Fh line */
        if (c & 0x08) return 0; /* poly-line, terminated by 5xxx5xxxh */
        return (c & GOURAUD) ? 4 : 3;
    case 3: { /* 60h..7Fh rectangle */
        int words = 2 + ((c & TEXTURED) ? 1 : 0);
        if (((c >> 3) & 3) == 0) words++;
        return words;
    }
    case 4: return 4; /* 80h VRAM->VRAM */
    case 5: return 3; /* A0h CPU->VRAM header */
    case 6: return 3; /* C0h VRAM->CPU header */
    default:
        if (c == 0x02) return 3; /* fill */
        return 1;
    }
}

size_t p4hal_gpu_gp0_packet_words(const uint32_t* words, size_t avail) {
    if (avail == 0) return 1;
    uint32_t w0 = words[0];
    uint32_t c = w0 >> 24;
    size_t need;
    if ((c >> 5) == 2 && (c & 0x08)) {
        /* poly-line: v0 then ([colour] vertex)* until 5xxx5xxxh */
        bool gouraud = (c & GOURAUD) != 0;
        size_t i = 2;              /* command + first vertex */
        bool expect_color = gouraud;
        while (i < avail) {
            uint32_t w = words[i];
            if ((w & 0xF000F000u) == 0x50005000u && (i > 2 || !gouraud || expect_color))
                return i + 1;
            i++;
            if (gouraud) expect_color = !expect_color;
        }
        return avail;
    }
    need = (size_t)gp0_command_words(w0);
    if ((c >> 5) == 5 && avail >= 3) {
        uint32_t w = ((words[2] & 0xFFFF) - 1) & 0x3FF;
        uint32_t h = (((words[2] >> 16) & 0xFFFF) - 1) & 0x1FF;
        need += ((w + 1) * (h + 1) + 1) / 2;
    }
    return need > avail ? avail : need;
}

static void gp0_env(uint32_t w) {
    switch (w >> 24) {
    case 0xE1:
        s_draw_mode_e1 = w & 0x3FFF;
        cur_tpage = (uint16_t)(w & 0x9FF);
        break;
    case 0xE2: {
        s_e2 = w & 0xFFFFF;
        unsigned mx = w & 0x1F, my = (w >> 5) & 0x1F;
        unsigned ox = (w >> 10) & 0x1F, oy = (w >> 15) & 0x1F;
        s_tw_and_u = (uint8_t)~(mx * 8);
        s_tw_or_u = (uint8_t)((ox & mx) * 8);
        s_tw_and_v = (uint8_t)~(my * 8);
        s_tw_or_v = (uint8_t)((oy & my) * 8);
        break;
    }
    case 0xE3: {
        s_e3 = w & 0xFFFFF;
        int x = (int)(w & 0x3FF), y = (int)((w >> 10) & 0x1FF);
        if (st.x0 != x || st.y0 != y) { flush_render_batch(); st.x0 = x; st.y0 = y; }
        break;
    }
    case 0xE4: {
        s_e4 = w & 0xFFFFF;
        int x = (int)(w & 0x3FF), y = (int)((w >> 10) & 0x1FF);
        if (st.x1 != x || st.y1 != y) { flush_render_batch(); st.x1 = x; st.y1 = y; }
        break;
    }
    case 0xE5:
        s_e5 = w & 0x3FFFFF;
        st.ox = s11(w);
        st.oy = s11(w >> 11);
        break;
    case 0xE6:
        /* Mask bit set/check: stored for GPUSTAT; not applied when drawing. */
        s_e6 = w & 3;
        break;
    default:
        break;
    }
}

static void gp0_execute(const uint32_t* p) {
    uint32_t c = p[0] >> 24;
    switch (c >> 5) {
    case 1: draw_polygon(p); return;
    case 2: draw_line(p); return;
    case 3: draw_rect(p); return;
    case 4: {
        int sx = (int)(p[1] & 0x3FF), sy = (int)((p[1] >> 16) & 0x1FF);
        int dx = (int)(p[2] & 0x3FF), dy = (int)((p[2] >> 16) & 0x1FF);
        int w = (int)(((p[3] & 0xFFFF) - 1) & 0x3FF) + 1;
        int h = (int)((((p[3] >> 16) & 0xFFFF) - 1) & 0x1FF) + 1;
        vram_copy(sx, sy, dx, dy, w, h);
        return;
    }
    case 5: {
        int x = (int)(p[1] & 0x3FF), y = (int)((p[1] >> 16) & 0x1FF);
        int w = (int)(((p[2] & 0xFFFF) - 1) & 0x3FF) + 1;
        int h = (int)((((p[2] >> 16) & 0xFFFF) - 1) & 0x1FF) + 1;
        xfer_in_begin(x, y, w, h);
        return;
    }
    case 6: {
        gpu_init();
        flush_render_batch();
        hot_fb_writeback();
        s_xout.active = true;
        s_xout.x = (int)(p[1] & 0x3FF);
        s_xout.y = (int)((p[1] >> 16) & 0x1FF);
        s_xout.w = (int)(((p[2] & 0xFFFF) - 1) & 0x3FF) + 1;
        s_xout.h = (int)((((p[2] >> 16) & 0xFFFF) - 1) & 0x1FF) + 1;
        s_xout.cx = s_xout.cy = 0;
        return;
    }
    case 7: gp0_env(p[0]); return;
    default:
        if (c == 0x02) {
            /* Fill: x rounded down to 16, w rounded up to 16 (PSX-SPX). */
            int x = (int)(p[1] & 0x3F0), y = (int)((p[1] >> 16) & 0x1FF);
            int w = (int)(((p[2] & 0x3FF) + 0xF) & ~0xF);
            int h = (int)((p[2] >> 16) & 0x1FF);
            vram_fill(x, y, w, h, p[0] & 0xFFFFFF);
        } else if (c == 0x01) {
            clut_cache_flush_all();
        }
        return;
    }
}

static void polyline_word(uint32_t w) {
    if ((w & 0xF000F000u) == 0x50005000u && s_pl.have_prev && !s_pl.expect_color) {
        s_pl.active = false;
        return;
    }
    if (s_pl.gouraud && s_pl.expect_color) {
        if ((w & 0xF000F000u) == 0x50005000u) { s_pl.active = false; return; }
        s_pl.r = (uint8_t)w; s_pl.g = (uint8_t)(w >> 8); s_pl.b = (uint8_t)(w >> 16);
        s_pl.expect_color = false;
        return;
    }
    SV16 v = {0};
    v.r = s_pl.r; v.g = s_pl.g; v.b = s_pl.b;
    v.x = (int16_t)(s11(w) + st.ox);
    v.y = (int16_t)(s11(w >> 16) + st.oy);
    if (s_pl.have_prev) draw_line_segment(&s_pl.prev, &v, s_pl.semi);
    s_pl.prev = v;
    s_pl.have_prev = true;
    s_pl.expect_color = s_pl.gouraud;
}

void p4hal_gpu_gp0_block(const uint32_t* words, size_t n) {
    gpu_init();
    size_t i = 0;
    while (i < n) {
        if (s_xin.active) {
            i += xfer_in_bulk(words + i, n - i);
            continue;
        }
        if (s_pl.active) {
            polyline_word(words[i++]);
            continue;
        }
        uint32_t w = words[i];
        if (s_fifo_len == 0) {
            int need = gp0_command_words(w);
            if (need == 0) {
                /* poly-line start */
                uint32_t c = w >> 24;
                memset(&s_pl, 0, sizeof(s_pl));
                s_pl.active = true;
                s_pl.gouraud = (c & GOURAUD) != 0;
                s_pl.semi = (c & SEMITRANSP) != 0;
                s_pl.r = (uint8_t)w; s_pl.g = (uint8_t)(w >> 8); s_pl.b = (uint8_t)(w >> 16);
                i++;
                continue;
            }
            /* Fast path: whole command is present in the input block. */
            if ((size_t)need <= n - i) {
                gp0_execute(words + i);
                i += (size_t)need;
                continue;
            }
            s_fifo_need = need;
        }
        s_fifo[s_fifo_len++] = words[i++];
        if (s_fifo_len >= s_fifo_need) {
            s_fifo_len = 0;
            gp0_execute(s_fifo);
        }
    }
}

void p4hal_gpu_gp0(uint32_t word) { p4hal_gpu_gp0_block(&word, 1); }

void p4hal_gpu_dma_block(const uint32_t* words, size_t n) {
    p4hal_gpu_gp0_block(words, n);
}

void p4hal_gpu_dma_chain(uint32_t head24, uintptr_t base) {
    gpu_init();
    uint32_t addr = head24 & 0xFFFFFF;
    /* Guard against cyclic chains: a full 2 MiB console RAM holds at most
     * 512 Ki nodes, use that as an upper bound. */
    for (uint32_t guard = 0; guard < (1u << 19); guard++) {
        if (addr == 0xFFFFFF) break;
        const uint32_t* node = (const uint32_t*)(base | (uintptr_t)(addr & ~3u));
        uint32_t hdr = node[0];
        uint32_t len = hdr >> 24;
        if (len) p4hal_gpu_gp0_block(node + 1, len);
        /* Only 0xFFFFFF ends the chain: unlike console RAM addresses, the
         * low 24 bits of a native pointer may legitimately have bit 23 set. */
        addr = hdr & 0xFFFFFF;
    }
}

/* ======================================================================== */
/* GP1 display control & GPUSTAT                                            */
/* ======================================================================== */

static int s_hrange_x1 = 0x260, s_hrange_x2 = 0x260 + 320 * 8;
static int s_vrange_y1 = 0x10, s_vrange_y2 = 0x10 + 240;
static uint32_t s_gp1_mode = 1;        /* GP1 08h: 320 wide, NTSC, 15 bit */
static bool s_rgb24 = false, s_pal = false;

static void recompute_display_size(void) {
    static const int hres[4] = {256, 320, 512, 640};
    int w = (s_gp1_mode & 0x40) ? 368 : hres[s_gp1_mode & 3];
    int h = s_vrange_y2 - s_vrange_y1;
    if (h <= 0 || h > 288) h = 240;
    if ((s_gp1_mode & 0x04) && (s_gp1_mode & 0x20)) h *= 2; /* 480i */
    display_size_px.x = w;
    display_size_px.y = h;
}

void p4hal_gpu_gp1(uint32_t word) {
    gpu_init();
    switch ((word >> 24) & 0x3F) {
    case 0x00: /* reset GPU */
        flush_render_batch();
        s_cmd_count = 0;
        st.x0 = 0; st.y0 = 0; st.x1 = 0; st.y1 = 0;
        st.ox = 0; st.oy = 0;
        cur_tpage = 0;
        s_draw_mode_e1 = 0;
        s_tw_and_u = s_tw_and_v = 0xFF; s_tw_or_u = s_tw_or_v = 0;
        s_e2 = s_e3 = s_e4 = s_e5 = s_e6 = 0;
        s_fifo_len = 0;
        s_xin.active = s_xout.active = false;
        s_pl.active = false;
        display_enabled = 0;
        s_gp1_mode = 0;
        display_area_px.x = display_area_px.y = 0;
        recompute_display_size();
        clut_cache_flush_all();
        p4hal_tcache_invalidate_all();
        break;
    case 0x01: /* reset command buffer */
        s_fifo_len = 0;
        s_xin.active = false;
        s_pl.active = false;
        break;
    case 0x03:
        display_enabled = (word & 1) ? 0 : 1;
        break;
    case 0x05:
        display_area_px.x = (int)(word & 0x3FE);
        display_area_px.y = (int)((word >> 10) & 0x1FF);
        break;
    case 0x06:
        s_hrange_x1 = (int)(word & 0xFFF);
        s_hrange_x2 = (int)((word >> 12) & 0xFFF);
        break;
    case 0x07:
        s_vrange_y1 = (int)(word & 0x3FF);
        s_vrange_y2 = (int)((word >> 10) & 0x3FF);
        recompute_display_size();
        break;
    case 0x08:
        s_gp1_mode = word & 0xFF;
        s_pal = (word & 0x08) != 0;
        s_rgb24 = (word & 0x10) != 0;
        recompute_display_size();
        break;
    case 0x10: /* get GPU info -> GPUREAD */
        switch (word & 7) {
        case 2: s_gpuread_latch = s_e2; break;
        case 3: s_gpuread_latch = s_e3; break;
        case 4: s_gpuread_latch = s_e4; break;
        case 5: s_gpuread_latch = s_e5; break;
        case 7: s_gpuread_latch = 2; break; /* GPU version */
        default: break;
        }
        break;
    default:
        break;
    }
}

uint32_t p4hal_gpu_status(void) {
    uint32_t s = 0;
    s |= s_draw_mode_e1 & 0x7FF;              /* bits 0..10 */
    s |= (uint32_t)(s_e6 & 3) << 11;          /* mask set/check */
    s |= 1u << 13;                            /* interlace field */
    s |= (s_draw_mode_e1 & 0x800) << 4;       /* texture disable (bit 15) */
    s |= (uint32_t)((s_gp1_mode >> 6) & 1) << 16;
    s |= (uint32_t)(s_gp1_mode & 3) << 17;
    s |= (uint32_t)((s_gp1_mode >> 2) & 1) << 19;
    s |= (uint32_t)((s_gp1_mode >> 3) & 1) << 20;
    s |= (uint32_t)((s_gp1_mode >> 4) & 1) << 21;
    s |= (uint32_t)((s_gp1_mode >> 5) & 1) << 22;
    s |= (uint32_t)(display_enabled ? 0 : 1) << 23;
    s |= 1u << 26;                            /* ready for command */
    s |= (uint32_t)(s_xout.active ? 1 : 0) << 27; /* ready to send VRAM */
    s |= 1u << 28;                            /* ready for DMA block */
    return s;
}

void p4hal_gpu_display_window(p4hal_display_window_t* out) {
    if (!out) return;
    out->x = display_area_px.x;
    out->y = display_area_px.y;
    out->w = display_size_px.x;
    out->h = display_size_px.y;
    out->enabled = display_enabled != 0;
    out->rgb24 = s_rgb24;
    out->pal = s_pal;
}

/* Present the current display window to the panel driver (io/). */
__attribute__((weak)) void p4hal_display_present_5551(const uint16_t* src,
                                                     int w, int h, int stride) {
    (void)src; (void)w; (void)h; (void)stride;
}

void p4hal_gpu_present(void) {
    gpu_init();
    flush_render_batch();
    hot_fb_writeback();
    p4hal_display_window_t win;
    p4hal_gpu_display_window(&win);
    int w = win.w > 640 ? 640 : win.w;
    int h = win.h > 480 ? 480 : win.h;
    if (win.x + w > VRAM_W) w = VRAM_W - win.x;
    if (win.y + h > VRAM_H) h = VRAM_H - win.y;
    p4hal_display_present_5551(s_vram + (size_t)win.y * VRAM_W + win.x, w, h,
                               VRAM_W);
}
