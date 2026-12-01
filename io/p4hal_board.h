/* SPDX-License-Identifier: MPL-2.0
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 *
 * Copyright (c) 2026 atkio and p4-psx-hal contributors.
 * Originally written as board support for the esp_mgs ESP32-P4 project.
 */
/*
 * ESP32-P4 (WT9932P4-TINY) board services for p4-psx-hal.
 *
 *   - MIPI DSI EK79007 1024x600 display with PPA 2.5x hardware SRM scaling
 *     (320x240 PSX VRAM -> 800x600 centered on 1024x600, double-buffered DPI)
 *   - SDMMC slot 1, 4-bit, 50 MHz (SDIO200 / 4) FAT mount at /sdcard
 *   - I2S standard-mode 16-bit stereo DAC output (44.1 kHz)
 *   - USB 2.0 HS OTG host HID keyboard + USB-Serial-JTAG play.py input
 *   - ESP32-P4 PIE 128-bit SIMD assembly kernels
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ------------------------------------------------------------------------- */
/* Display (MIPI-DSI + PPA SRM)                                              */
/* ------------------------------------------------------------------------- */

esp_err_t p4hal_board_display_init(void);
int p4hal_board_display_width(void);
int p4hal_board_display_height(void);
void p4hal_board_display_set_backlight(int percent);

/*
 * Present a PSX 320x240 frame from 1024-pixel-stride RGB5551 VRAM (`src`
 * points to the top-left of the active display window inside `g_RawVram`).
 * Non-blocking: notifies the Core 1 scanout task (coalescing if busy).
 */
void p4hal_board_display_present_psx(const uint16_t *src, int src_w, int src_h, int vram_stride);

/* Draw a centered boot/error status screen before the game takes over. */
void p4hal_board_display_message(const char *title, const char *body);

/* Update the real-time game FPS shown on the right-hand telemetry sidebar. */
void p4hal_board_display_set_fps(float game_fps);

/* ------------------------------------------------------------------------- */
/* Storage (SDMMC 4-bit 50 MHz)                                              */
/* ------------------------------------------------------------------------- */

#define P4HAL_BOARD_SD_MOUNT "/sdcard"

esp_err_t p4hal_board_sdcard_mount(void);
int p4hal_board_sdcard_freq_khz(void);

/* ------------------------------------------------------------------------- */
/* Audio (I2S 44.1 kHz stereo DAC)                                           */
/* ------------------------------------------------------------------------- */

typedef void (*p4hal_board_audio_mix_cb_t)(int16_t *stereo_out, int frames, void *user);

esp_err_t p4hal_board_audio_init(void);
int p4hal_board_audio_sample_rate(void);
void p4hal_board_audio_set_mixer(p4hal_board_audio_mix_cb_t cb, void *user);
void p4hal_board_audio_pause(bool paused);

/* ------------------------------------------------------------------------- */
/* Input (USB HS HID Keyboard -> PSX Digital Pad mask)                       */
/* ------------------------------------------------------------------------- */

/*
 * Bitmask layout (byte-swapped PlayStation pad order; (active-HIGH here; inverted when
 * packed into PSX active-low pad frames):
 *   hi byte: 0x8000 LEFT  0x4000 DOWN  0x2000 RIGHT  0x1000 UP
 *            0x0800 START 0x0400 R3    0x0200 L3     0x0100 SELECT
 *   lo byte: 0x0080 SQUARE 0x0040 CROSS 0x0020 CIRCLE 0x0010 TRIANGLE
 *            0x0008 R1     0x0004 L1    0x0002 R2     0x0001 L2
 */
esp_err_t p4hal_usb_pad_init(void);
uint16_t p4hal_usb_pad_get_pad_mask(void);

/* ------------------------------------------------------------------------- */
/* Input (M5Stack ATOM Matrix I2C v2 -> DualShock 4 -> PSX Digital Pad)      */
/* ------------------------------------------------------------------------- */

typedef struct {
    bool atom_online;    /* I2C v2 HELLO succeeded and polls are healthy */
    bool ds4_connected;  /* DualShock 4 connected and delivering input */
    uint8_t link_state;  /* ATOM DS4 link state: 0=init, 1=scan, 2=conn, 3=ready */
    uint8_t battery;     /* DS4 battery 0..10, or 255 if unknown */
} p4hal_atom_ds4_status_t;

esp_err_t p4hal_atom_ds4_init(void);
uint16_t p4hal_atom_ds4_get_pad_mask(void);
void p4hal_atom_ds4_pad_consumed(void);
void p4hal_atom_ds4_get_status(p4hal_atom_ds4_status_t *out);

/* ------------------------------------------------------------------------- */
/* ESP32-P4 PIE 128-bit SIMD Assembly Kernels                                */
/* ------------------------------------------------------------------------- */

/*
 * Convert `count_blocks8` * 8 pixels from PSX BGR5551 (R[4:0], G[9:5], B[14:10])
 * to standard RGB565 (R[15:11], G[10:5], B[4:0]).
 * `src` and `dst` MUST be 16-byte aligned.
 */
void p4hal_pie_bgr555_to_rgb565_aligned(const uint16_t *src, uint16_t *dst, int count_blocks8);

/*
 * Fill `count_blocks8` * 8 uint16_t pixels with `color`.
 * `dst` MUST be 16-byte aligned.
 */
void p4hal_pie_fill_u16_aligned(uint16_t *dst, uint16_t color, int count_blocks8);

/*
 * Semi-transparent flat blend onto 16-byte aligned RGB5551 `dst` (8 pixels/iter):
 *   abr 0: (B + F) / 2
 *   abr 1: clamp(B + F, 0, 31)
 *   abr 2: clamp(B - F, 0, 31)
 *   abr 3: clamp(B + F / 4, 0, 31)
 * `fr5`, `fg5`, `fb5` are 5-bit [0..31] foreground channel values.
 */
void p4hal_pie_blend_flat_aligned(uint16_t *dst, int fr5, int fg5, int fb5, int abr, int count_blocks8);

/* Runtime self-test status flags (populated by p4hal_board_display_init). */
extern bool p4hal_pie_conv_ok;
extern bool p4hal_pie_fill_ok;
extern bool p4hal_pie_blend_ok;

#ifdef __cplusplus
}
#endif
