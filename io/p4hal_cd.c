/* SPDX-License-Identifier: MPL-2.0
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 *
 * Copyright (c) 2026 atkio and p4-psx-hal contributors.
 */
/*
 * CD-ROM image access and XA-ADPCM streaming.
 *
 * Sector layout and the XA audio sector format follow the public nocash
 * PSX-SPX "CDROM" chapters (raw 2352-byte sectors: 12 sync + 4 header +
 * 8 subheader + 2328 payload; XA audio: 18 sound groups of 128 bytes).
 */
#include "p4hal.h"
#include "p4hal_port.h"

#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if defined(ESP_PLATFORM)
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_log.h"
static const char* TAG = "p4hal_cd";
#define CD_LOGI(...) ESP_LOGI(TAG, __VA_ARGS__)
#define CD_LOGW(...) ESP_LOGW(TAG, __VA_ARGS__)
static SemaphoreHandle_t s_io_lock;
static void io_lock(void) {
    if (!s_io_lock) s_io_lock = xSemaphoreCreateMutex();
    xSemaphoreTake(s_io_lock, portMAX_DELAY);
}
static void io_unlock(void) { xSemaphoreGive(s_io_lock); }
#else
#define CD_LOGI(...) ((void)0)
#define CD_LOGW(...) ((void)0)
static void io_lock(void) {}
static void io_unlock(void) {}
#endif

/* ---- image -------------------------------------------------------------- */

static FILE* s_img;
static uint32_t s_sector_size;   /* 2352 (raw) or 2048 (iso) */
static uint32_t s_sector_count;
static long s_track_offset;      /* byte offset of the first data sector */

static bool ends_with(const char* s, const char* suf) {
    size_t a = strlen(s), b = strlen(suf);
    if (a < b) return false;
    for (size_t i = 0; i < b; i++)
        if (tolower((unsigned char)s[a - b + i]) != tolower((unsigned char)suf[i]))
            return false;
    return true;
}

/* Minimal CUE parser: the first FILE entry and the first TRACK's mode. */
static int parse_cue(const char* cue, char* bin_out, size_t bin_len,
                     uint32_t* sector_size) {
    FILE* f = fopen(cue, "r");
    if (!f) return -1;
    char line[512];
    bin_out[0] = 0;
    *sector_size = 2352;
    while (fgets(line, sizeof(line), f)) {
        char* p = line;
        while (isspace((unsigned char)*p)) p++;
        if (!strncmp(p, "FILE", 4) && !bin_out[0]) {
            char* q1 = strchr(p, '"');
            char* q2 = q1 ? strchr(q1 + 1, '"') : NULL;
            if (!q1 || !q2) continue;
            /* resolve relative to the cue's directory */
            const char* slash = strrchr(cue, '/');
            size_t dir = slash ? (size_t)(slash - cue + 1) : 0;
            size_t name = (size_t)(q2 - q1 - 1);
            if (dir + name + 1 > bin_len) { fclose(f); return -1; }
            memcpy(bin_out, cue, dir);
            memcpy(bin_out + dir, q1 + 1, name);
            bin_out[dir + name] = 0;
        } else if (!strncmp(p, "TRACK", 5)) {
            if (strstr(p, "/2048")) *sector_size = 2048;
            break;
        }
    }
    fclose(f);
    return bin_out[0] ? 0 : -1;
}

int p4hal_cd_open(const char* path) {
    p4hal_cd_close();
    char bin[256];
    const char* file = path;
    uint32_t ssz = 2352;
    if (ends_with(path, ".cue")) {
        if (parse_cue(path, bin, sizeof(bin), &ssz) != 0) return -2;
        file = bin;
    } else if (ends_with(path, ".iso")) {
        ssz = 2048;
    }
    io_lock();
    s_img = fopen(file, "rb");
    if (!s_img) { io_unlock(); return -1; }
    setvbuf(s_img, NULL, _IOFBF, 16 * 1024);
    fseek(s_img, 0, SEEK_END);
    long size = ftell(s_img);
    fseek(s_img, 0, SEEK_SET);
    s_sector_size = ssz;
    s_track_offset = 0;
    s_sector_count = (uint32_t)(size / (long)ssz);
    io_unlock();
    CD_LOGI("opened %s: %u sectors of %u bytes", file, (unsigned)s_sector_count,
            (unsigned)ssz);
    return 0;
}

void p4hal_cd_close(void) {
    p4hal_cd_xa_stop();
    io_lock();
    if (s_img) fclose(s_img);
    s_img = NULL;
    s_sector_count = 0;
    io_unlock();
}

bool p4hal_cd_is_open(void) { return s_img != NULL; }
uint32_t p4hal_cd_sector_count(void) { return s_sector_count; }

/* Read one raw sector into `buf` (2352 bytes; ISO sectors are synthesised as
 * Mode 2 Form 1 with an empty subheader). */
static int read_raw(uint32_t lba, uint8_t* buf) {
    if (!s_img || lba >= s_sector_count) return -1;
    if (s_sector_size == 2352) {
        if (fseek(s_img, s_track_offset + (long)lba * 2352, SEEK_SET) != 0) return -1;
        return fread(buf, 1, 2352, s_img) == 2352 ? 0 : -1;
    }
    memset(buf, 0, 24);
    buf[15] = 2; /* mode 2 */
    buf[18] = buf[22] = 0x08; /* submode: data */
    if (fseek(s_img, (long)lba * 2048, SEEK_SET) != 0) return -1;
    return fread(buf + 24, 1, 2048, s_img) == 2048 ? 0 : -1;
}

int p4hal_cd_read(uint32_t lba, void* dst, uint32_t count, bool raw2352) {
    uint8_t* out = (uint8_t*)dst;
    int rc = 0;
    io_lock();
    if (!raw2352 && s_sector_size == 2048) {
        if (!s_img || lba + count > s_sector_count ||
            fseek(s_img, (long)lba * 2048, SEEK_SET) != 0 ||
            fread(out, 2048, count, s_img) != count) {
            rc = -1;
        }
        io_unlock();
        return rc;
    }
    static uint8_t sec[2352];
    for (uint32_t i = 0; i < count; i++) {
        if (read_raw(lba + i, sec) != 0) { rc = -1; break; }
        if (raw2352) {
            memcpy(out, sec + 12, 2340);
            out += 2340;
        } else {
            /* Mode 1: data at 16; Mode 2 (Form 1): data at 24 */
            memcpy(out, sec + (sec[15] == 1 ? 16 : 24), 2048);
            out += 2048;
        }
    }
    io_unlock();
    return rc;
}

/* ---- XA-ADPCM ----------------------------------------------------------- */

static const int8_t k_xa_pos[4] = {0, 60, 115, 98};
static const int8_t k_xa_neg[4] = {0, 0, -52, -55};

static void xa_unit(const uint8_t* group, int unit, int16_t* out, int stride,
                    int16_t* h) {
    uint8_t hdr = group[4 + unit];
    int shift = hdr & 0x0F;
    if (shift > 12) shift = 9;
    int filter = (hdr >> 4) & 3;
    int f0 = k_xa_pos[filter], f1 = k_xa_neg[filter];
    int32_t h1 = h[0], h2 = h[1];
    for (int j = 0; j < 28; j++) {
        int nib = (group[16 + j * 4 + (unit >> 1)] >> ((unit & 1) * 4)) & 0xF;
        int32_t s = ((int32_t)(int16_t)(nib << 12) >> shift) +
                    ((h1 * f0 + h2 * f1 + 32) >> 6);
        if (s > 32767) s = 32767;
        if (s < -32768) s = -32768;
        out[j * stride] = (int16_t)s;
        h2 = h1;
        h1 = s;
    }
    h[0] = (int16_t)h1;
    h[1] = (int16_t)h2;
}

int p4hal_xa_decode_sector(const uint8_t* sh, int16_t* out, int max_frames,
                           int* rate_hz, int16_t hist[4]) {
    uint8_t coding = sh[3];
    bool stereo = (coding & 0x03) == 1;
    bool half = ((coding >> 2) & 3) == 1;
    bool bits8 = ((coding >> 4) & 3) == 1;
    if (rate_hz) *rate_hz = half ? 18900 : 37800;
    if (bits8) return 0; /* 8-bit XA is not used by commercial-style streams */
    int frames = stereo ? 18 * 4 * 28 : 18 * 8 * 28;
    if (frames > max_frames) return 0;
    const uint8_t* data = sh + 8;
    int16_t mono[28];
    int f = 0;
    for (int gi = 0; gi < 18; gi++) {
        const uint8_t* group = data + gi * 128;
        for (int u = 0; u < 8; u++) {
            if (stereo) {
                int16_t* dst = out + (f + (u >> 1) * 28) * 2 + (u & 1);
                xa_unit(group, u, dst, 2, hist + (u & 1) * 2);
            } else {
                xa_unit(group, u, mono, 1, hist);
                for (int j = 0; j < 28; j++) {
                    out[(f + j) * 2] = out[(f + j) * 2 + 1] = mono[j];
                }
                f += 28;
            }
        }
        if (stereo) f += 4 * 28;
    }
    return f;
}

/* ---- XA streaming task --------------------------------------------------- */

static volatile bool s_xa_on;
static uint32_t s_xa_lba;
static uint8_t s_xa_file, s_xa_chan;

#if defined(ESP_PLATFORM)
static TaskHandle_t s_xa_task;

static void xa_task(void* arg) {
    (void)arg;
    static uint8_t sec[2352];
    static int16_t pcm[18 * 8 * 28 * 2];
    int16_t hist[4] = {0};
    while (1) {
        if (!s_xa_on) {
            ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
            memset(hist, 0, sizeof(hist));
            continue;
        }
        io_lock();
        int rc = read_raw(s_xa_lba, sec);
        io_unlock();
        if (rc != 0) { s_xa_on = false; continue; }
        s_xa_lba++;
        const uint8_t* sh = sec + 16;
        bool audio = (sh[2] & 0x04) != 0;
        if (!audio || sh[0] != s_xa_file || sh[1] != s_xa_chan) continue;
        int rate = 37800;
        int n = p4hal_xa_decode_sector(sh, pcm, 18 * 8 * 28, &rate, hist);
        int off = 0;
        while (off < n && s_xa_on) {
            int pushed = p4hal_spu_cd_push(pcm + off * 2, n - off, rate);
            off += pushed;
            if (off < n) vTaskDelay(pdMS_TO_TICKS(10));
        }
        if (sh[2] & 0x80) s_xa_on = false; /* end of file */
    }
}
#endif

int p4hal_cd_xa_start(uint32_t lba, uint8_t file, uint8_t channel) {
    if (!s_img) return -1;
    s_xa_lba = lba;
    s_xa_file = file;
    s_xa_chan = channel;
    p4hal_spu_cd_flush();
    s_xa_on = true;
#if defined(ESP_PLATFORM)
    if (!s_xa_task) {
        xTaskCreatePinnedToCore(xa_task, "p4hal_xa", 4096, NULL, 6, &s_xa_task, 1);
    }
    xTaskNotifyGive(s_xa_task);
#endif
    return 0;
}

void p4hal_cd_xa_stop(void) { s_xa_on = false; }
bool p4hal_cd_xa_playing(void) { return s_xa_on; }
