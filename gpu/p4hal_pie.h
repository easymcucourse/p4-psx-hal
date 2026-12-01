/* SPDX-License-Identifier: MPL-2.0
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 *
 * Copyright (c) 2026 atkio and p4-psx-hal contributors.
 * Originally written for the psyz_p4 ESP32-P4 platform backend (MPL-2.0).
 */
/*
 * ESP32-P4 PIE (128-bit RISC-V SIMD + xesploop) hardware acceleration kernels
 * for p4-psx-hal (p4hal).
 *
 * All aligned functions require 16-byte aligned pointers and operate on blocks
 * of 8x 16-bit elements (16 bytes) per iteration.
 */
#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Opaque 16-bit RGB5551 horizontal fill (8 pixels / iteration) */
void p4hal_pie_fill_u16_aligned(uint16_t* dst, uint16_t color,
                               int count_blocks8);

/* PSX RGB5551 -> Display RGB565 scanout conversion (8 pixels / iteration) */
void p4hal_pie_bgr555_to_rgb565_aligned(const uint16_t* src, uint16_t* dst,
                                       int count_blocks8);

/* PSX semi-transparent flat blend (abr = 0..3, 8 pixels / iteration) */
void p4hal_pie_blend_flat_aligned(uint16_t* dst, int fr5, int fg5, int fb5,
                                 int abr, int count_blocks8);

/* Opaque Gouraud RGB5551 span with hardware zero-overhead loop (8 px / iter).
 * r_fx/g_fx/b_fx and rdx/gdx/bdx are 16.16 fixed-point [0..255.999].
 * Recommended for span lengths >= 32 pixels (count_blocks8 >= 4). */
void p4hal_pie_gouraud_span_aligned(uint16_t* dst, int r_fx, int g_fx, int b_fx,
                                   int rdx, int gdx, int bdx,
                                   int count_blocks8);

/* SPU 16-bit signed saturating vector mix: dst[i] = sat16(dst[i] + src[i])
 * (8 samples / iteration, hardware zero-overhead loop). */
void p4hal_pie_add_s16_sat_aligned(int16_t* dst, const int16_t* src,
                                  int count_blocks8);

#ifdef __cplusplus
}
#endif
