/* SPDX-License-Identifier: MPL-2.0
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 *
 * Copyright (c) 2026 atkio and p4-psx-hal contributors.
 */
/*
 * Memory cards as 128 KiB raw images (1024 frames x 128 bytes) on the SD
 * card.  The image is cached in RAM and written back on p4hal_mc_flush().
 */
#include "p4hal.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define MC_BYTES (P4HAL_MC_FRAMES * P4HAL_MC_FRAME_BYTES)

typedef struct {
    char path[128];
    uint8_t* img;
    bool dirty;
} Card;

static Card s_card[2];

/* An unformatted card: frame 0 carries the "MC" magic, directory frames
 * 1..15 are marked free (A0h) with their XOR checksum. */
static void format_blank(uint8_t* img) {
    memset(img, 0, MC_BYTES);
    img[0] = 'M';
    img[1] = 'C';
    img[127] = 'M' ^ 'C';
    for (int f = 1; f < 16; f++) {
        uint8_t* d = img + f * 128;
        d[0] = 0xA0;
        d[8] = d[9] = 0xFF;
        uint8_t x = 0;
        for (int i = 0; i < 127; i++) x ^= d[i];
        d[127] = x;
    }
}

int p4hal_mc_open(int slot, const char* path) {
    if (slot < 0 || slot > 1 || !path) return -1;
    Card* c = &s_card[slot];
    if (!c->img) {
        c->img = (uint8_t*)malloc(MC_BYTES);
        if (!c->img) return -2;
    }
    strncpy(c->path, path, sizeof(c->path) - 1);
    c->path[sizeof(c->path) - 1] = 0;
    FILE* f = fopen(path, "rb");
    if (f && fread(c->img, 1, MC_BYTES, f) == MC_BYTES) {
        fclose(f);
        c->dirty = false;
        return 0;
    }
    if (f) fclose(f);
    format_blank(c->img);
    c->dirty = true;
    return p4hal_mc_flush(slot);
}

int p4hal_mc_read_frame(int slot, unsigned frame, uint8_t out[128]) {
    if (slot < 0 || slot > 1 || !s_card[slot].img || frame >= P4HAL_MC_FRAMES)
        return -1;
    memcpy(out, s_card[slot].img + frame * 128u, 128);
    return 0;
}

int p4hal_mc_write_frame(int slot, unsigned frame, const uint8_t in[128]) {
    if (slot < 0 || slot > 1 || !s_card[slot].img || frame >= P4HAL_MC_FRAMES)
        return -1;
    memcpy(s_card[slot].img + frame * 128u, in, 128);
    s_card[slot].dirty = true;
    return 0;
}

int p4hal_mc_flush(int slot) {
    if (slot < 0 || slot > 1 || !s_card[slot].img) return -1;
    Card* c = &s_card[slot];
    if (!c->dirty) return 0;
    FILE* f = fopen(c->path, "wb");
    if (!f) return -1;
    size_t n = fwrite(c->img, 1, MC_BYTES, f);
    fclose(f);
    if (n != MC_BYTES) return -1;
    c->dirty = false;
    return 0;
}
