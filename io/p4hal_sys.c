/* SPDX-License-Identifier: MPL-2.0
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 *
 * Copyright (c) 2026 atkio and p4-psx-hal contributors.
 */
/*
 * System glue: subsystem bring-up, vblank timebase, SPU audio feed,
 * controller mapping and the thin public wrappers over the board drivers.
 */
#include "p4hal.h"
#include "p4hal_port.h"
#include "p4hal_board.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"

static const char* TAG = "p4hal";

/* ---- time & vblank ------------------------------------------------------- */

static volatile uint32_t s_vblank;
static TaskHandle_t s_vsync_waiter;
static p4hal_vblank_cb_t s_vb_cb;
static void* s_vb_user;
static esp_timer_handle_t s_vb_timer;

uint64_t p4hal_time_us(void) { return (uint64_t)esp_timer_get_time(); }
uint32_t p4hal_vblank_count(void) { return s_vblank; }

void p4hal_set_vblank_callback(p4hal_vblank_cb_t cb, void* user) {
    s_vb_user = user;
    s_vb_cb = cb;
}

static void vblank_tick(void* arg) {
    (void)arg;
    s_vblank++;
    if (s_vb_cb) s_vb_cb(s_vb_user);
    TaskHandle_t t = s_vsync_waiter;
    if (t) xTaskNotifyGive(t);
}

void p4hal_vsync_wait(void) {
    uint32_t start = s_vblank;
    s_vsync_waiter = xTaskGetCurrentTaskHandle();
    while (s_vblank == start) ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(40));
    s_vsync_waiter = NULL;
}

static void vblank_start(void) {
    if (s_vb_timer) return;
    p4hal_display_window_t win;
    p4hal_gpu_display_window(&win);
    const esp_timer_create_args_t args = {
        .callback = vblank_tick,
        .name = "p4hal_vblank",
        .dispatch_method = ESP_TIMER_TASK,
    };
    ESP_ERROR_CHECK(esp_timer_create(&args, &s_vb_timer));
    /* NTSC 59.94 Hz / PAL 50 Hz */
    ESP_ERROR_CHECK(esp_timer_start_periodic(s_vb_timer, win.pal ? 20000 : 16683));
}

/* ---- audio ---------------------------------------------------------------- */

static void spu_mix_cb(int16_t* stereo, int frames, void* user) {
    (void)user;
    p4hal_spu_render(stereo, frames);
}

int p4hal_audio_sample_rate(void) { return p4hal_board_audio_sample_rate(); }
void p4hal_audio_pause(bool paused) { p4hal_board_audio_pause(paused); }

/* ---- controllers ----------------------------------------------------------- */

/* Board drivers report an active-high, byte-swapped pad mask. */
static inline uint16_t to_port_order(uint16_t m) {
    uint16_t swapped = (uint16_t)((m >> 8) | (m << 8));
    return (uint16_t)~swapped;
}

static bool s_usb_pad, s_atom_pad;

bool p4hal_pad_read(int port, p4hal_pad_t* out) {
    if (!out) return false;
    out->rx = out->ry = out->lx = out->ly = 0x80;
    out->analog = false;
    if (port != 0) {
        out->buttons = 0xFFFF;
        out->connected = false;
        return false;
    }
    uint16_t m = 0;
#if CONFIG_P4HAL_USB_PAD
    if (s_usb_pad) m |= p4hal_usb_pad_get_pad_mask();
#endif
#if CONFIG_P4HAL_ATOM_DS4_ENABLE
    if (s_atom_pad) {
        m |= p4hal_atom_ds4_get_pad_mask();
        p4hal_atom_ds4_pad_consumed();
    }
#endif
    out->buttons = to_port_order(m);
    out->connected = s_usb_pad || s_atom_pad;
    return out->connected;
}

uint16_t p4hal_pad_buttons(int port) {
    p4hal_pad_t p;
    p4hal_pad_read(port, &p);
    return p.buttons;
}

/* ---- display wrappers --------------------------------------------------- */

static bool s_display;

int p4hal_display_width(void) { return p4hal_board_display_width(); }
int p4hal_display_height(void) { return p4hal_board_display_height(); }
void p4hal_display_set_backlight(int percent) {
    p4hal_board_display_set_backlight(percent);
}
void p4hal_display_message(const char* title, const char* body) {
    if (s_display) p4hal_board_display_message(title, body);
    ESP_LOGI(TAG, "%s: %s", title ? title : "", body ? body : "");
}
void p4hal_display_set_fps(float fps) { p4hal_board_display_set_fps(fps); }

void p4hal_display_present_5551(const uint16_t* src, int w, int h, int stride) {
    if (s_display) p4hal_board_display_present_psx(src, w, h, stride);
}

/* ---- bring-up ------------------------------------------------------------ */

int p4hal_init(const p4hal_config_t* cfg) {
    static const p4hal_config_t all = {true, true, true, true, true};
    if (!cfg) cfg = &all;

    p4hal_gte_reset();
    p4hal_spu_reset();
    (void)p4hal_gpu_vram(); /* allocates hot-FB, starts the raster worker */

    if (cfg->display) {
        if (p4hal_board_display_init() != ESP_OK) return -1;
        s_display = true;
    }
    if (cfg->sdcard) {
        if (p4hal_board_sdcard_mount() != ESP_OK) {
            ESP_LOGW(TAG, "SD card not mounted");
        }
    }
    if (cfg->audio) {
        if (p4hal_board_audio_init() == ESP_OK) {
            p4hal_board_audio_set_mixer(spu_mix_cb, NULL);
        } else {
            ESP_LOGW(TAG, "audio init failed");
        }
    }
#if CONFIG_P4HAL_USB_PAD
    if (cfg->usb_pad) s_usb_pad = p4hal_usb_pad_init() == ESP_OK;
#endif
#if CONFIG_P4HAL_ATOM_DS4_ENABLE
    if (cfg->atom_pad) s_atom_pad = p4hal_atom_ds4_init() == ESP_OK;
#endif
    vblank_start();
    ESP_LOGI(TAG, "p4-psx-hal %d.%d ready (display=%d usb_pad=%d atom_pad=%d)",
             P4HAL_VERSION_MAJOR, P4HAL_VERSION_MINOR, s_display, s_usb_pad,
             s_atom_pad);
    return 0;
}
