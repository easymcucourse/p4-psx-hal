/* SPDX-License-Identifier: MPL-2.0
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 *
 * Copyright (c) 2026 atkio and p4-psx-hal contributors.
 */
/*
 * Register-level software SPU.
 *
 * Implemented from the public nocash PSX-SPX "Sound Processing Unit"
 * chapters: the 512-byte register block at 1F801C00h, 4-bit ADPCM blocks,
 * the ADSR/sweep envelope generator, noise, pitch modulation, ENDX, the SPU
 * IRQ address and the CD audio input.  Reverb (EON / 1C0h..1FFh) is stored
 * but not rendered.
 *
 * The 4-tap Gaussian interpolation table is generated at start-up from a
 * closed-form windowed-sinc formula; it is not copied from any source.
 */
#include "p4hal.h"
#include "p4hal_port.h"

#include <math.h>
#include <string.h>

#if P4HAL_TARGET_P4 && defined(CONFIG_P4HAL_SPU_PIE_MIX)
#include "p4hal_pie.h"
#define SPU_USE_PIE 1
#else
#define SPU_USE_PIE 0
#endif

/* ---- register offsets (relative to 1F801C00h) ------------------------- */

enum {
    R_VOICE_VOL_L = 0x0, R_VOICE_VOL_R = 0x2, R_VOICE_PITCH = 0x4,
    R_VOICE_START = 0x6, R_VOICE_ADSR_LO = 0x8, R_VOICE_ADSR_HI = 0xA,
    R_VOICE_ENV = 0xC, R_VOICE_REPEAT = 0xE,

    R_MAIN_VOL_L = 0x180, R_MAIN_VOL_R = 0x182,
    R_KON_LO = 0x188, R_KON_HI = 0x18A, R_KOFF_LO = 0x18C, R_KOFF_HI = 0x18E,
    R_PMON_LO = 0x190, R_PMON_HI = 0x192, R_NON_LO = 0x194, R_NON_HI = 0x196,
    R_EON_LO = 0x198, R_EON_HI = 0x19A, R_ENDX_LO = 0x19C, R_ENDX_HI = 0x19E,
    R_IRQ_ADDR = 0x1A4, R_XFER_ADDR = 0x1A6, R_XFER_FIFO = 0x1A8,
    R_SPUCNT = 0x1AA, R_XFER_CTRL = 0x1AC, R_SPUSTAT = 0x1AE,
    R_CD_VOL_L = 0x1B0, R_CD_VOL_R = 0x1B2, R_EXT_VOL_L = 0x1B4,
    R_EXT_VOL_R = 0x1B6, R_CUR_VOL_L = 0x1B8, R_CUR_VOL_R = 0x1BA,
};

#define CNT_CD_ENABLE  (1u << 0)
#define CNT_IRQ_ENABLE (1u << 6)
#define CNT_UNMUTE     (1u << 14)
#define CNT_ENABLE     (1u << 15)

#define RAM_MASK (P4HAL_SPU_RAM_BYTES - 1u)

/* ---- state -------------------------------------------------------------- */

typedef enum { ENV_ATTACK, ENV_DECAY, ENV_SUSTAIN, ENV_RELEASE, ENV_OFF } EnvPhase;

typedef struct {
    int32_t level;      /* 0..7FFFh for ADSR, -8000h..7FFFh for sweeps */
    int32_t wait;       /* samples until the next envelope step */
} Envelope;

typedef struct {
    uint32_t addr;          /* current block address (bytes) */
    uint32_t repeat;        /* repeat address (bytes) */
    uint32_t counter;       /* pitch counter: 12.12 sample position */
    int16_t s[28 + 3];      /* 3 history samples + decoded block */
    int16_t hist1, hist2;   /* ADPCM predictor history */
    uint8_t block_flags;
    bool need_block;
    EnvPhase phase;
    Envelope adsr;
    Envelope sweep[2];
    int16_t last_out;       /* for pitch modulation of the next voice */
} Voice;

static struct {
    uint16_t reg[256];
    uint8_t* ram;
    Voice v[P4HAL_SPU_VOICES];
    uint32_t endx;
    uint32_t xfer_addr;     /* bytes */
    Envelope main_sweep[2];
    /* noise generator */
    int32_t noise_timer;
    int16_t noise_level;
    /* irq */
    p4hal_spu_irq_cb_t irq_cb;
    void* irq_user;
    bool irq_pending_cb;
} spu;

EXT_RAM_BSS_ATTR __attribute__((aligned(16))) static uint8_t
    s_spu_ram[P4HAL_SPU_RAM_BYTES];

/* 512-entry Gaussian table, each 4-tap phase sums to 8000h. */
static P4HAL_DRAM int16_t s_gauss[512];
static bool s_inited = false;

static void gauss_init(void) {
    double raw[512];
    const double pi = 3.14159265358979323846;
    for (int n = 0; n < 512; n++) {
        double k = n + 0.5;
        double s = sin(pi * k * 1.280 / 1024.0);
        double t = (cos(pi * k * 2.000 / 1023.0) - 1.0) * 0.50;
        double u = (cos(pi * k * 4.000 / 1023.0) - 1.0) * 0.08;
        raw[511 - n] = s * (t + u + 1.0) / k;
    }
    for (int p = 0; p < 128; p++) {
        int idx[4] = {p, p + 256, 511 - p, 255 - p};
        double sum = 0;
        for (int i = 0; i < 4; i++) sum += raw[idx[i]];
        int acc = 0;
        for (int i = 0; i < 3; i++) {
            int v = (int)lround(raw[idx[i]] * 32768.0 / sum);
            s_gauss[idx[i]] = (int16_t)v;
            acc += v;
        }
        s_gauss[idx[3]] = (int16_t)(32768 - acc); /* exact unity gain */
    }
}

/* ---- locking ------------------------------------------------------------ */

#if defined(ESP_PLATFORM)
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
static SemaphoreHandle_t s_lock;
void p4hal_spu_lock(void) {
    if (!s_lock) s_lock = xSemaphoreCreateRecursiveMutex();
    xSemaphoreTakeRecursive(s_lock, portMAX_DELAY);
}
void p4hal_spu_unlock(void) { xSemaphoreGiveRecursive(s_lock); }
#else
void p4hal_spu_lock(void) {}
void p4hal_spu_unlock(void) {}
#endif

/* ---- envelope generator ------------------------------------------------- */

/* `rate` is shift<<2 | step, as in the ADSR / sweep registers. */
static inline void P4HAL_IRAM env_tick(Envelope* e, int rate, bool decrease,
                                       bool exponential, int32_t lo, int32_t hi) {
    if (--e->wait > 0) return;
    int shift = rate >> 2;
    int stepv = rate & 3;
    int32_t step = decrease ? (-8 + stepv) : (7 - stepv);
    int ss = 11 - shift;
    if (ss > 0) step <<= ss;
    int32_t cycles = 1 << (shift > 11 ? shift - 11 : 0);
    if (exponential) {
        if (!decrease && e->level > 0x6000) cycles <<= 2;
        if (decrease) step = (int32_t)(((int64_t)step * e->level) >> 15);
    }
    e->wait = cycles;
    int32_t lvl = e->level + step;
    if (lvl < lo) lvl = lo;
    if (lvl > hi) lvl = hi;
    e->level = lvl;
}

static inline void P4HAL_IRAM voice_adsr_step(Voice* v, uint16_t lo, uint16_t hi) {
    switch (v->phase) {
    case ENV_ATTACK:
        env_tick(&v->adsr, (lo >> 8) & 0x7F, false, (lo & 0x8000) != 0, 0, 0x7FFF);
        if (v->adsr.level >= 0x7FFF) { v->phase = ENV_DECAY; v->adsr.wait = 0; }
        break;
    case ENV_DECAY: {
        env_tick(&v->adsr, ((lo >> 4) & 0xF) << 2, true, true, 0, 0x7FFF);
        int32_t sustain = (int32_t)((lo & 0xF) + 1) * 0x800;
        if (v->adsr.level <= sustain) { v->phase = ENV_SUSTAIN; v->adsr.wait = 0; }
        break;
    }
    case ENV_SUSTAIN:
        env_tick(&v->adsr, (hi >> 6) & 0x7F, (hi & 0x4000) != 0,
                 (hi & 0x8000) != 0, 0, 0x7FFF);
        break;
    case ENV_RELEASE:
        env_tick(&v->adsr, (hi & 0x1F) << 2, true, (hi & 0x20) != 0, 0, 0x7FFF);
        if (v->adsr.level <= 0) { v->adsr.level = 0; v->phase = ENV_OFF; }
        break;
    default:
        break;
    }
}

/* Volume register: fixed (bit15=0) or sweep (bit15=1). */
static inline int32_t P4HAL_IRAM volume_step(Envelope* e, uint16_t reg) {
    if (!(reg & 0x8000)) {
        e->level = (int16_t)(reg << 1);
        return e->level;
    }
    bool exp = (reg & 0x4000) != 0;
    bool dec = (reg & 0x2000) != 0;
    bool neg_phase = (reg & 0x1000) != 0;
    int32_t mag = e->level < 0 ? -e->level : e->level;
    Envelope tmp = {mag, e->wait};
    env_tick(&tmp, reg & 0x7F, dec, exp, 0, 0x7FFF);
    e->wait = tmp.wait;
    e->level = neg_phase ? -tmp.level : tmp.level;
    return e->level;
}

/* ---- ADPCM -------------------------------------------------------------- */

static inline void P4HAL_IRAM check_irq(uint32_t addr, uint32_t len) {
    uint16_t cnt = spu.reg[R_SPUCNT >> 1];
    if (!(cnt & CNT_IRQ_ENABLE)) return;
    uint32_t irq = ((uint32_t)spu.reg[R_IRQ_ADDR >> 1] << 3) & RAM_MASK;
    if (irq >= addr && irq < addr + len) {
        if (!(spu.reg[R_SPUSTAT >> 1] & 0x40)) {
            spu.reg[R_SPUSTAT >> 1] |= 0x40;
            spu.irq_pending_cb = true;
        }
    }
}

/* Filter coefficients (PSX-SPX "SPU ADPCM Samples"), in 1/64 units. */
static const int8_t k_pos[5] = {0, 60, 115, 98, 122};
static const int8_t k_neg[5] = {0, 0, -52, -55, -60};

static void P4HAL_IRAM decode_block(Voice* v) {
    const uint8_t* b = spu.ram + (v->addr & RAM_MASK);
    check_irq(v->addr & RAM_MASK, 16);
    int shift = b[0] & 0x0F;
    if (shift > 12) shift = 9;
    int filter = (b[0] >> 4) & 7;
    if (filter > 4) filter = 4;
    int f0 = k_pos[filter], f1 = k_neg[filter];
    v->block_flags = b[1];
    if (b[1] & 0x04) v->repeat = v->addr & RAM_MASK;

    /* keep the last three samples for the interpolator */
    v->s[0] = v->s[28];
    v->s[1] = v->s[29];
    v->s[2] = v->s[30];
    int32_t h1 = v->hist1, h2 = v->hist2;
    for (int i = 0; i < 28; i++) {
        int nib = (b[2 + (i >> 1)] >> ((i & 1) << 2)) & 0xF;
        int32_t t = (int32_t)(int16_t)(nib << 12) >> shift;
        int32_t s = t + ((h1 * f0 + h2 * f1 + 32) >> 6);
        if (s > 32767) s = 32767;
        if (s < -32768) s = -32768;
        v->s[3 + i] = (int16_t)s;
        h2 = h1;
        h1 = s;
    }
    v->hist1 = (int16_t)h1;
    v->hist2 = (int16_t)h2;
}

static void key_on(int i) {
    Voice* v = &spu.v[i];
    uint16_t* r = &spu.reg[(i * 16) >> 1];
    v->addr = ((uint32_t)r[R_VOICE_START >> 1] << 3) & RAM_MASK;
    v->repeat = ((uint32_t)r[R_VOICE_REPEAT >> 1] << 3) & RAM_MASK;
    v->counter = 0;
    v->hist1 = v->hist2 = 0;
    memset(v->s, 0, sizeof(v->s));
    v->need_block = true;
    v->phase = ENV_ATTACK;
    v->adsr.level = 0;
    v->adsr.wait = 0;
    spu.endx &= ~(1u << i);
}

static void key_off(int i) {
    Voice* v = &spu.v[i];
    if (v->phase != ENV_OFF) {
        v->phase = ENV_RELEASE;
        v->adsr.wait = 0;
    }
}

/* ---- noise -------------------------------------------------------------- */

static inline void P4HAL_IRAM noise_tick(void) {
    uint16_t cnt = spu.reg[R_SPUCNT >> 1];
    int step = 4 + ((cnt >> 8) & 3);
    int shift = (cnt >> 10) & 0xF;
    spu.noise_timer -= step;
    if (spu.noise_timer < 0) {
        uint16_t n = (uint16_t)spu.noise_level;
        int parity = ((n >> 15) ^ (n >> 12) ^ (n >> 11) ^ (n >> 10) ^ 1) & 1;
        spu.noise_level = (int16_t)((n << 1) | parity);
        spu.noise_timer += 0x20000 >> shift;
        if (spu.noise_timer < 0) spu.noise_timer += 0x20000 >> shift;
    }
}

/* ---- CD audio input ring ------------------------------------------------ */

#define CD_RING 8192 /* stereo frames, power of two */
static P4HAL_XRAM_BSS int16_t s_cd_ring[CD_RING * 2];
static volatile uint32_t s_cd_w, s_cd_r;
static uint32_t s_cd_frac;    /* 16.16 position for resampling */
static uint32_t s_cd_step = 0x10000;

int p4hal_spu_cd_free_frames(void) {
    return (int)(CD_RING - 1 - ((s_cd_w - s_cd_r) & (CD_RING - 1)));
}

void p4hal_spu_cd_flush(void) {
    s_cd_r = s_cd_w;
    s_cd_frac = 0;
}

int p4hal_spu_cd_push(const int16_t* stereo, int frames, int rate_hz) {
    if (rate_hz <= 0) return 0;
    s_cd_step = (uint32_t)(((uint64_t)rate_hz << 16) / P4HAL_SPU_RATE_HZ);
    int free = p4hal_spu_cd_free_frames();
    if (frames > free) frames = free;
    uint32_t w = s_cd_w;
    for (int i = 0; i < frames; i++) {
        s_cd_ring[(w & (CD_RING - 1)) * 2] = stereo[i * 2];
        s_cd_ring[(w & (CD_RING - 1)) * 2 + 1] = stereo[i * 2 + 1];
        w++;
    }
    __atomic_store_n(&s_cd_w, w, __ATOMIC_RELEASE);
    return frames;
}

static inline void P4HAL_IRAM cd_sample(int32_t* l, int32_t* r) {
    uint32_t w = __atomic_load_n(&s_cd_w, __ATOMIC_ACQUIRE);
    if (((w - s_cd_r) & (CD_RING - 1)) < 2) { *l = *r = 0; return; }
    uint32_t i0 = s_cd_r & (CD_RING - 1), i1 = (s_cd_r + 1) & (CD_RING - 1);
    int32_t f = (int32_t)(s_cd_frac & 0xFFFF);
    *l = s_cd_ring[i0 * 2] + (((s_cd_ring[i1 * 2] - s_cd_ring[i0 * 2]) * f) >> 16);
    *r = s_cd_ring[i0 * 2 + 1] +
         (((s_cd_ring[i1 * 2 + 1] - s_cd_ring[i0 * 2 + 1]) * f) >> 16);
    s_cd_frac += s_cd_step;
    s_cd_r += s_cd_frac >> 16;
    s_cd_frac &= 0xFFFF;
}

/* ---- public register interface ----------------------------------------- */

static void spu_init_once(void) {
    if (s_inited) return;
    s_inited = true;
    spu.ram = s_spu_ram;
    gauss_init();
}

void p4hal_spu_reset(void) {
    spu_init_once();
    p4hal_spu_lock();
    memset(spu.reg, 0, sizeof(spu.reg));
    memset(spu.v, 0, sizeof(spu.v));
    for (int i = 0; i < P4HAL_SPU_VOICES; i++) spu.v[i].phase = ENV_OFF;
    spu.endx = 0;
    spu.xfer_addr = 0;
    spu.noise_timer = 0;
    spu.noise_level = 1;
    memset(spu.main_sweep, 0, sizeof(spu.main_sweep));
    p4hal_spu_cd_flush();
    p4hal_spu_unlock();
}

uint8_t* p4hal_spu_ram(void) {
    spu_init_once();
    return spu.ram;
}

void p4hal_spu_set_irq_callback(p4hal_spu_irq_cb_t cb, void* user) {
    spu.irq_cb = cb;
    spu.irq_user = user;
}

void p4hal_spu_write(unsigned off, uint16_t val) {
    spu_init_once();
    off &= 0x1FE;
    p4hal_spu_lock();
    switch (off) {
    case R_KON_LO: case R_KON_HI: {
        int base = off == R_KON_LO ? 0 : 16;
        for (int b = 0; b < 16 && base + b < P4HAL_SPU_VOICES; b++)
            if (val & (1u << b)) key_on(base + b);
        break;
    }
    case R_KOFF_LO: case R_KOFF_HI: {
        int base = off == R_KOFF_LO ? 0 : 16;
        for (int b = 0; b < 16 && base + b < P4HAL_SPU_VOICES; b++)
            if (val & (1u << b)) key_off(base + b);
        break;
    }
    case R_ENDX_LO: case R_ENDX_HI: case R_SPUSTAT: case R_CUR_VOL_L: case R_CUR_VOL_R:
        p4hal_spu_unlock();
        return; /* read-only */
    case R_XFER_ADDR:
        spu.xfer_addr = ((uint32_t)val << 3) & RAM_MASK;
        break;
    case R_XFER_FIFO:
        check_irq(spu.xfer_addr, 2);
        spu.ram[spu.xfer_addr] = (uint8_t)val;
        spu.ram[(spu.xfer_addr + 1) & RAM_MASK] = (uint8_t)(val >> 8);
        spu.xfer_addr = (spu.xfer_addr + 2) & RAM_MASK;
        break;
    case R_SPUCNT:
        if (!(val & CNT_IRQ_ENABLE)) spu.reg[R_SPUSTAT >> 1] &= (uint16_t)~0x40;
        break;
    default:
        if (off < 0x180 && (off & 0xF) == R_VOICE_ENV) {
            spu.v[off >> 4].adsr.level = (int16_t)val;
        } else if (off < 0x180 && (off & 0xF) == R_VOICE_REPEAT) {
            spu.v[off >> 4].repeat = ((uint32_t)val << 3) & RAM_MASK;
        }
        break;
    }
    spu.reg[off >> 1] = val;
    p4hal_spu_unlock();
}

uint16_t p4hal_spu_read(unsigned off) {
    spu_init_once();
    off &= 0x1FE;
    switch (off) {
    case R_ENDX_LO: return (uint16_t)spu.endx;
    case R_ENDX_HI: return (uint16_t)(spu.endx >> 16);
    case R_XFER_ADDR: return (uint16_t)(spu.xfer_addr >> 3);
    case R_SPUSTAT:
        return (uint16_t)((spu.reg[R_SPUCNT >> 1] & 0x3F) |
                          (spu.reg[R_SPUSTAT >> 1] & 0x40));
    case R_CUR_VOL_L: return (uint16_t)spu.main_sweep[0].level;
    case R_CUR_VOL_R: return (uint16_t)spu.main_sweep[1].level;
    default:
        if (off < 0x180 && (off & 0xF) == R_VOICE_ENV)
            return (uint16_t)spu.v[off >> 4].adsr.level;
        if (off < 0x180 && (off & 0xF) == R_VOICE_REPEAT)
            return (uint16_t)(spu.v[off >> 4].repeat >> 3);
        return spu.reg[off >> 1];
    }
}

void p4hal_spu_dma_write(const void* src, size_t bytes) {
    spu_init_once();
    const uint8_t* s = (const uint8_t*)src;
    p4hal_spu_lock();
    check_irq(spu.xfer_addr, (uint32_t)bytes);
    while (bytes) {
        size_t chunk = P4HAL_SPU_RAM_BYTES - spu.xfer_addr;
        if (chunk > bytes) chunk = bytes;
        memcpy(spu.ram + spu.xfer_addr, s, chunk);
        spu.xfer_addr = (uint32_t)((spu.xfer_addr + chunk) & RAM_MASK);
        s += chunk;
        bytes -= chunk;
    }
    p4hal_spu_unlock();
}

void p4hal_spu_dma_read(void* dst, size_t bytes) {
    spu_init_once();
    uint8_t* d = (uint8_t*)dst;
    p4hal_spu_lock();
    while (bytes) {
        size_t chunk = P4HAL_SPU_RAM_BYTES - spu.xfer_addr;
        if (chunk > bytes) chunk = bytes;
        memcpy(d, spu.ram + spu.xfer_addr, chunk);
        spu.xfer_addr = (uint32_t)((spu.xfer_addr + chunk) & RAM_MASK);
        d += chunk;
        bytes -= chunk;
    }
    p4hal_spu_unlock();
}

/* ---- renderer ----------------------------------------------------------- */

static inline int16_t P4HAL_IRAM voice_sample(Voice* v, int idx, uint32_t step) {
    if (v->need_block) {
        decode_block(v);
        v->need_block = false;
    }
    uint32_t pos = v->counter >> 12;               /* 0..27 */
    uint32_t i = (v->counter >> 4) & 0xFF;
    int32_t out = ((int32_t)s_gauss[0x0FF - i] * v->s[pos] +
                   (int32_t)s_gauss[0x1FF - i] * v->s[pos + 1] +
                   (int32_t)s_gauss[0x100 + i] * v->s[pos + 2] +
                   (int32_t)s_gauss[0x000 + i] * v->s[pos + 3]) >> 15;

    v->counter += step;
    if ((v->counter >> 12) >= 28) {
        v->counter -= 28u << 12;
        uint8_t fl = v->block_flags;
        if (fl & 0x01) {                       /* loop end */
            spu.endx |= 1u << idx;
            v->addr = v->repeat;
            if (!(fl & 0x02)) {                /* no repeat: mute & release */
                v->phase = ENV_OFF;
                v->adsr.level = 0;
            }
        } else {
            v->addr = (v->addr + 16) & RAM_MASK;
        }
        v->need_block = true;
    }
    return (int16_t)out;
}

static void P4HAL_IRAM render_one(int16_t* out) {
    uint16_t cnt = spu.reg[R_SPUCNT >> 1];
    uint32_t pmon = (uint32_t)spu.reg[R_PMON_LO >> 1] |
                    ((uint32_t)spu.reg[R_PMON_HI >> 1] << 16);
    uint32_t non = (uint32_t)spu.reg[R_NON_LO >> 1] |
                   ((uint32_t)spu.reg[R_NON_HI >> 1] << 16);
    int32_t acc_l = 0, acc_r = 0;

    noise_tick();

    for (int i = 0; i < P4HAL_SPU_VOICES; i++) {
        Voice* v = &spu.v[i];
        const uint16_t* r = &spu.reg[(i * 16) >> 1];
        if (v->phase == ENV_OFF && v->adsr.level == 0) {
            v->last_out = 0;
            continue;
        }
        uint32_t step = r[R_VOICE_PITCH >> 1];
        if (i > 0 && (pmon & (1u << i))) {
            int32_t factor = (int32_t)spu.v[i - 1].last_out + 0x8000;
            step = (uint32_t)(((int64_t)(int16_t)step * factor) >> 15) & 0xFFFF;
        }
        if (step > 0x3FFF) step = 0x4000;

        int32_t smp = voice_sample(v, i, step);
        if (non & (1u << i)) smp = spu.noise_level;

        voice_adsr_step(v, r[R_VOICE_ADSR_LO >> 1], r[R_VOICE_ADSR_HI >> 1]);
        int32_t o = (smp * v->adsr.level) >> 15;
        v->last_out = (int16_t)o;

        int32_t vl = volume_step(&v->sweep[0], r[R_VOICE_VOL_L >> 1]);
        int32_t vr = volume_step(&v->sweep[1], r[R_VOICE_VOL_R >> 1]);
        acc_l += (o * vl) >> 15;
        acc_r += (o * vr) >> 15;
    }

    if (!(cnt & CNT_UNMUTE) || !(cnt & CNT_ENABLE)) acc_l = acc_r = 0;

    if (cnt & CNT_CD_ENABLE) {
        int32_t cl, cr;
        cd_sample(&cl, &cr);
        acc_l += (cl * (int16_t)spu.reg[R_CD_VOL_L >> 1]) >> 15;
        acc_r += (cr * (int16_t)spu.reg[R_CD_VOL_R >> 1]) >> 15;
    } else {
        /* keep the ring draining at the right rate while CD audio is off */
        int32_t cl, cr;
        cd_sample(&cl, &cr);
    }

    int32_t ml = volume_step(&spu.main_sweep[0], spu.reg[R_MAIN_VOL_L >> 1]);
    int32_t mr = volume_step(&spu.main_sweep[1], spu.reg[R_MAIN_VOL_R >> 1]);
    acc_l = (acc_l * ml) >> 15;
    acc_r = (acc_r * mr) >> 15;
    if (acc_l > 32767) acc_l = 32767; else if (acc_l < -32768) acc_l = -32768;
    if (acc_r > 32767) acc_r = 32767; else if (acc_r < -32768) acc_r = -32768;
    out[0] = (int16_t)acc_l;
    out[1] = (int16_t)acc_r;
}

void P4HAL_IRAM p4hal_spu_render(int16_t* stereo, int frames) {
    spu_init_once();
    p4hal_spu_lock();
    for (int f = 0; f < frames; f++) render_one(stereo + f * 2);
    bool fire = spu.irq_pending_cb;
    spu.irq_pending_cb = false;
    p4hal_spu_unlock();
    if (fire && spu.irq_cb) spu.irq_cb(spu.irq_user);
}
