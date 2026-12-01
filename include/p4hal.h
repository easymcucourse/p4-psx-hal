/* SPDX-License-Identifier: MPL-2.0
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 *
 * Copyright (c) 2026 atkio and p4-psx-hal contributors.
 */
/*
 * p4-psx-hal: PlayStation-compatible hardware layer for ESP32-P4.
 *
 * Every interface here is defined in terms of the console's documented
 * hardware semantics (nocash "PSX-SPX": GP0/GP1 command words, COP2
 * register numbers and command encodings, SPU register offsets, CD sector
 * layout).  No SDK structures or headers of any console SDK are used, so
 * this header can be consumed from C (PSY-Z adaptation layers) and from Rust
 * (`extern "C"` bindings in GPL projects) alike.
 *
 * Threading: GPU/GTE calls belong to the game thread.  p4hal_spu_render() is
 * called from the audio task; SPU register writes may come from any thread
 * and are serialised by an internal lock.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define P4HAL_VERSION_MAJOR 0
#define P4HAL_VERSION_MINOR 1

/* ======================================================================== */
/* System                                                                   */
/* ======================================================================== */

typedef struct {
    bool display;   /* MIPI-DSI panel + PPA scaler                           */
    bool sdcard;    /* SDMMC FAT mount                                       */
    bool audio;     /* I2S DAC + SPU render task                             */
    bool usb_pad;   /* USB host HID keyboard -> pad                          */
    bool atom_pad;  /* M5 ATOM Matrix (I2C) DualShock 4 bridge -> pad        */
} p4hal_config_t;

/* Initialise the subsystems selected in `cfg` (NULL = everything).
 * Returns 0 on success, negative errno-style code on the first failure. */
int p4hal_init(const p4hal_config_t* cfg);

uint64_t p4hal_time_us(void);       /* monotonic microseconds              */
uint32_t p4hal_vblank_count(void);  /* 60 Hz (NTSC) or 50 Hz (PAL) counter */
void p4hal_vsync_wait(void);        /* block until the next vblank         */
typedef void (*p4hal_vblank_cb_t)(void* user);
void p4hal_set_vblank_callback(p4hal_vblank_cb_t cb, void* user);

/* ======================================================================== */
/* GPU (GP0 / GP1 command words, 1 MiB VRAM 1024x512 RGB5551)               */
/* ======================================================================== */

#define P4HAL_VRAM_W 1024
#define P4HAL_VRAM_H 512

/* Write one GP0 word.  Multi-word commands and CPU->VRAM image transfers
 * are assembled internally exactly like the hardware command FIFO. */
void p4hal_gpu_gp0(uint32_t word);

/* Write `n` consecutive GP0 words (one or more complete or partial commands). */
void p4hal_gpu_gp0_block(const uint32_t* words, size_t n);

/* Number of words the GP0 command starting at `words[0]` occupies, looking
 * at no more than `avail` words.  Poly-lines (48h..5Fh) are measured up to
 * and including their 5xxx5xxxh terminator; CPU->VRAM transfers (A0h)
 * include their pixel payload.  Returns `avail` if the command is
 * truncated, and 1 for an empty input or a one-word command. */
size_t p4hal_gpu_gp0_packet_words(const uint32_t* words, size_t avail);

/* Write one GP1 (display control) word. */
void p4hal_gpu_gp1(uint32_t word);

/* GPUREAD: next word of a VRAM->CPU transfer (GP0 C0h) or GP1 10h info. */
uint32_t p4hal_gpu_read(void);

/* GPUSTAT (1F801814h).  The software GPU is always ready, so bits 26..28
 * are always set; the rest mirror the current GP0 E1h / GP1 state. */
uint32_t p4hal_gpu_status(void);

/* DMA channel 2 linked-list mode (ordering table walk).
 * Each node header is `words << 24 | next24`; the chain ends at 0xFFFFFF.
 * Because native ESP32-P4 pointers do not fit in 24 bits, node addresses are
 * reconstructed as `base | next24`: keep the ordering table and every packet
 * inside one 16 MiB aligned window and pass that window's base. */
void p4hal_gpu_dma_chain(uint32_t head24, uintptr_t base);

/* DMA channel 2 block mode to GP0 (CPU->VRAM image payload, etc.). */
void p4hal_gpu_dma_block(const uint32_t* words, size_t n);

/* Rasterise every batched primitive now (normally done lazily). */
void p4hal_gpu_flush(void);

/* Direct VRAM access for loaders and debug tools (flushes first). */
uint16_t* p4hal_gpu_vram(void);

typedef struct {
    int x, y;          /* display start in VRAM (GP1 05h)            */
    int w, h;          /* active resolution from GP1 08h / ranges    */
    bool enabled;      /* GP1 03h                                    */
    bool rgb24;        /* GP1 08h bit 4                              */
    bool pal;          /* GP1 08h bit 3                              */
} p4hal_display_window_t;

void p4hal_gpu_display_window(p4hal_display_window_t* out);

/* Convert a VRAM rectangle (RGB5551, BGR order) to tightly packed RGB565. */
void p4hal_gpu_scanout_rgb565(uint16_t* dst, int x, int y, int w, int h);

/* Hand the current display window to the panel (non-blocking, coalescing). */
void p4hal_gpu_present(void);

/* ======================================================================== */
/* GTE (COP2)                                                               */
/* ======================================================================== */

uint32_t p4hal_gte_mfc2(unsigned reg);              /* data reg 0..31    */
void p4hal_gte_mtc2(unsigned reg, uint32_t value);
uint32_t p4hal_gte_cfc2(unsigned reg);              /* control reg 0..31 */
void p4hal_gte_ctc2(unsigned reg, uint32_t value);

/* Execute a COP2 command.  `cmd` is the low 25 bits of the `cop2 imm25`
 * instruction: bits 0..5 opcode, 10 lm, 13..14 tx, 15..16 vx, 17..18 mx,
 * 19 sf. */
void p4hal_gte_cmd(uint32_t cmd);

/* Whole-register-file save/restore for context switches (64 words). */
void p4hal_gte_save(uint32_t regs[64]);
void p4hal_gte_load(const uint32_t regs[64]);
void p4hal_gte_reset(void);

/* ======================================================================== */
/* SPU (registers at offset 0..1FFh from 1F801C00h, 512 KiB sound RAM)      */
/* ======================================================================== */

#define P4HAL_SPU_RAM_BYTES   (512u * 1024u)
#define P4HAL_SPU_VOICES      24
#define P4HAL_SPU_RATE_HZ     44100

void p4hal_spu_reset(void);
void p4hal_spu_write(unsigned offset, uint16_t value);
uint16_t p4hal_spu_read(unsigned offset);

/* DMA channel 4: copy to / from sound RAM at the current transfer address
 * (register 1A6h * 8), advancing it like the hardware does. */
void p4hal_spu_dma_write(const void* src, size_t bytes);
void p4hal_spu_dma_read(void* dst, size_t bytes);

/* Direct sound RAM access for tools / tests. */
uint8_t* p4hal_spu_ram(void);

/* Render `frames` stereo frames (interleaved L,R int16) at 44.1 kHz.
 * Called by the audio task; safe against concurrent register writes. */
void p4hal_spu_render(int16_t* stereo, int frames);

/* CD audio input (XA / CD-DA) into the SPU's CD channel.  `rate_hz` is
 * 44100 or 37800 (XA); 18900 is accepted for XA mono/half rate. */
int p4hal_spu_cd_push(const int16_t* stereo, int frames, int rate_hz);
int p4hal_spu_cd_free_frames(void);
void p4hal_spu_cd_flush(void);

/* SPU interrupt (IRQ address hit), delivered from the render task. */
typedef void (*p4hal_spu_irq_cb_t)(void* user);
void p4hal_spu_set_irq_callback(p4hal_spu_irq_cb_t cb, void* user);

/* ======================================================================== */
/* CD-ROM image (BIN/CUE raw 2352 or ISO 2048 on the SD card)               */
/* ======================================================================== */

#define P4HAL_CD_SECTOR_RAW  2352
#define P4HAL_CD_SECTOR_DATA 2048

/* Open a disc image.  Accepts .cue (first data track), .bin or .iso. */
int p4hal_cd_open(const char* path);
void p4hal_cd_close(void);
bool p4hal_cd_is_open(void);
uint32_t p4hal_cd_sector_count(void);

/* Read `count` sectors starting at absolute LBA (sector 0 = 00:02:00).
 * raw2352=false copies the 2048-byte Mode 2 Form 1 / Mode 1 user data;
 * raw2352=true copies the 2340 bytes after the sync pattern for sectors
 * that carry XA subheaders (what the drive returns with "whole sector"). */
int p4hal_cd_read(uint32_t lba, void* dst, uint32_t count, bool raw2352);

/* Start/stop XA-ADPCM streaming.  Sectors from `lba` whose subheader
 * file/channel match are decoded and pushed into the SPU CD input. */
int p4hal_cd_xa_start(uint32_t lba, uint8_t file, uint8_t channel);
void p4hal_cd_xa_stop(void);
bool p4hal_cd_xa_playing(void);

/* Decode one 2336-byte XA audio sector payload (subheader first) into
 * interleaved stereo int16 (mono is duplicated).  Returns frames written
 * and the sample rate through `rate_hz`. */
int p4hal_xa_decode_sector(const uint8_t* subheader_and_data, int16_t* out,
                           int max_frames, int* rate_hz, int16_t hist[4]);

/* ======================================================================== */
/* Controllers and memory cards                                             */
/* ======================================================================== */

/* Digital pad, PlayStation active-low bit order:
 *   0 SELECT 1 L3 2 R3 3 START 4 UP 5 RIGHT 6 DOWN 7 LEFT
 *   8 L2 9 R2 10 L1 11 R1 12 TRIANGLE 13 CIRCLE 14 CROSS 15 SQUARE      */
#define P4HAL_PAD_SELECT   (1u << 0)
#define P4HAL_PAD_L3       (1u << 1)
#define P4HAL_PAD_R3       (1u << 2)
#define P4HAL_PAD_START    (1u << 3)
#define P4HAL_PAD_UP       (1u << 4)
#define P4HAL_PAD_RIGHT    (1u << 5)
#define P4HAL_PAD_DOWN     (1u << 6)
#define P4HAL_PAD_LEFT     (1u << 7)
#define P4HAL_PAD_L2       (1u << 8)
#define P4HAL_PAD_R2       (1u << 9)
#define P4HAL_PAD_L1       (1u << 10)
#define P4HAL_PAD_R1       (1u << 11)
#define P4HAL_PAD_TRIANGLE (1u << 12)
#define P4HAL_PAD_CIRCLE   (1u << 13)
#define P4HAL_PAD_CROSS    (1u << 14)
#define P4HAL_PAD_SQUARE   (1u << 15)

typedef struct {
    uint16_t buttons;            /* active-low, as read from the port    */
    uint8_t rx, ry, lx, ly;      /* analog sticks, 0x80 = centre          */
    bool connected;
    bool analog;
} p4hal_pad_t;

uint16_t p4hal_pad_buttons(int port);           /* 0xFFFF if absent    */
bool p4hal_pad_read(int port, p4hal_pad_t* out);

/* Memory card: 128 KiB images stored as files ("<dir>/card<N>.mcd"). */
#define P4HAL_MC_FRAME_BYTES 128
#define P4HAL_MC_FRAMES      1024
int p4hal_mc_open(int slot, const char* path);
int p4hal_mc_read_frame(int slot, unsigned frame, uint8_t out[128]);
int p4hal_mc_write_frame(int slot, unsigned frame, const uint8_t in[128]);
int p4hal_mc_flush(int slot);

/* ======================================================================== */
/* Board services                                                           */
/* ======================================================================== */

#define P4HAL_SD_MOUNT_POINT "/sdcard"

int p4hal_display_width(void);
int p4hal_display_height(void);
void p4hal_display_set_backlight(int percent);
void p4hal_display_message(const char* title, const char* body);
void p4hal_display_set_fps(float fps);

/* Present a w x h RGB5551 frame whose rows are `stride` pixels apart. */
void p4hal_display_present_5551(const uint16_t* src, int w, int h, int stride);

int p4hal_audio_sample_rate(void);
void p4hal_audio_pause(bool paused);

#ifdef __cplusplus
}
#endif
