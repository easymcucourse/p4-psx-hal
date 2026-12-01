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
 * MIPI DSI EK79007 (1024x600, 2-lane) display backend for p4-psx-hal on WT9932P4-TINY.
 *
 * Hardware pipeline (when CONFIG_P4HAL_DISPLAY_USE_PPA=y):
 *   1. Core 1 scanout task converts the active PSX 320x240 RGB5551 window inside
 *      1024-stride `g_RawVram` into a contiguous 320x240 RGB565 staging buffer
 *      using ESP32-P4 PIE 128-bit SIMD (8 pixels/iteration) or C fallback.
 *   2. ESP32-P4 PPA SRM hardware engine scales 320x240 -> 800x600 (exact 2.5x)
 *      centered at (112, 0) directly into the PSRAM MIPI-DSI back frame buffer.
 *   3. DPI buffer flip on vsync (tear-free double buffering).
 *
 * Fallback pipeline (when CONFIG_P4HAL_DISPLAY_USE_PPA=n or PPA init fails):
 *   CPU nearest-neighbor 2.5x scaling line-by-line into the DPI back buffer.
 */
#include <ctype.h>
#include <stdio.h>
#include <string.h>

#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_attr.h"
#include "esp_cache.h"
#include "esp_heap_caps.h"
#include "esp_ldo_regulator.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "driver/ledc.h"
#include "driver/ppa.h"
#include "esp_lcd_ek79007.h"
#include "esp_lcd_mipi_dsi.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "hal/cache_hal.h"
#include "hal/cache_ll.h"

#include "p4hal_board.h"

static const char *TAG = "p4hal_board_display";

#define LCD_H_RES          CONFIG_P4HAL_LCD_H_RES
#define LCD_V_RES          CONFIG_P4HAL_LCD_V_RES
#define LCD_MIPI_LANE_NUM  2

#define BL_LEDC_MODE       LEDC_LOW_SPEED_MODE
#define BL_LEDC_TIMER      LEDC_TIMER_1
#define BL_LEDC_CHANNEL    LEDC_CHANNEL_1
#define BL_LEDC_DUTY_RES   LEDC_TIMER_10_BIT
#define BL_LEDC_MAX_DUTY   ((1U << 10) - 1U)

#define PSX_MAX_W          320
#define PSX_MAX_H          240
#define ALIGN_UP(x, a)     (((x) + ((a) - 1)) & ~((a) - 1))

typedef struct {
    const uint16_t *src;
    int w;
    int h;
    int stride;
} psx_frame_req_t;

static esp_lcd_panel_handle_t s_panel;
static uint16_t *s_fb[2];
static size_t s_fb_bytes;
static int s_back;
static bool s_bl_ready;
static int s_borders_clean[2];

static SemaphoreHandle_t s_vsync_sem;
static SemaphoreHandle_t s_display_lock;
static TaskHandle_t s_present_task;
static volatile psx_frame_req_t s_req;

/* PPA hardware SRM state */
static ppa_client_handle_t s_ppa_srm;
static uint16_t *s_stage_rgb565;
static size_t s_stage_bytes;
static bool s_use_ppa;

/* CPU scaling fallback buffers */
static int s_geom_w, s_geom_h;
static int s_dst_x, s_dst_y, s_dst_w, s_dst_h;
static uint16_t s_xmap[LCD_H_RES];
static int16_t s_ymap[LCD_V_RES];
static uint16_t *s_line;

/* Right-hand telemetry sidebar state (x = 832..1023, exact 128B L2 alignment
 * so CPU sidebar writes never share a cache line with PPA's 0..799 DMA writes). */
#define HUD_X0             832
#define HUD_W              (LCD_H_RES - HUD_X0) /* 192 px = 384 B = 3x 128B lines */
#define HUD_UPDATE_US      500000LL             /* refresh HUD at 2 Hz */

static volatile float s_hud_game_fps;
static float s_hud_disp_fps;
static float s_hud_frame_ms;
static int64_t s_hud_last_us;
static uint8_t s_hud_dirty_mask; /* bit 0 = s_fb[0], bit 1 = s_fb[1] */
static size_t s_total_sram;
static size_t s_total_psram;

static void draw_sidebar_hud(uint16_t *fb);

static IRAM_ATTR bool on_refresh_done(esp_lcd_panel_handle_t panel, esp_lcd_dpi_panel_event_data_t *edata,
                                      void *user_ctx)
{
    BaseType_t woken = pdFALSE;
    xSemaphoreGiveFromISR(s_vsync_sem, &woken);
    return woken == pdTRUE;
}

static inline uint16_t bgr555_to_rgb565_scalar(uint16_t c)
{
    uint16_t r = (uint16_t)((c & 0x001Fu) << 11);
    uint16_t g = (uint16_t)(((c & 0x03E0u) << 1) | ((c & 0x0200u) >> 4));
    uint16_t b = (uint16_t)((c & 0x7C00u) >> 10);
    return (uint16_t)(r | g | b);
}

static inline uint32_t bgr555_to_rgb565_pair(uint32_t p)
{
    uint32_t r = (p & 0x001F001Fu) << 11;
    uint32_t g = ((p & 0x03E003E0u) << 1) | ((p & 0x02000200u) >> 4);
    uint32_t b = (p & 0x7C007C00u) >> 10;
    return r | g | b;
}

static inline uint16_t blend5551_ref(uint16_t back, int fr5, int fg5, int fb5, int abr)
{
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
        r = br + fr5; if (r > 31) r = 31;
        g = bg + fg5; if (g > 31) g = 31;
        b = bb + fb5; if (b > 31) b = 31;
        break;
    case 2:
        r = br - fr5; if (r < 0) r = 0;
        g = bg - fg5; if (g < 0) g = 0;
        b = bb - fb5; if (b < 0) b = 0;
        break;
    default:
        r = br + (fr5 >> 2); if (r > 31) r = 31;
        g = bg + (fg5 >> 2); if (g > 31) g = 31;
        b = bb + (fb5 >> 2); if (b > 31) b = 31;
        break;
    }
    return (uint16_t)(r | (g << 5) | (b << 10));
}

bool p4hal_pie_conv_ok = false;
bool p4hal_pie_fill_ok = false;
bool p4hal_pie_blend_ok = false;

static void run_pie_selftest(void)
{
#if CONFIG_P4HAL_PIE_SIMD
    static const uint16_t test_in[16] __attribute__((aligned(16))) = {
        0x001F, 0x03E0, 0x7C00, 0x7FFF, 0x0000, 0x03FF, 0x7FE0, 0x7C1F,
        0x801F, 0x83E0, 0xFC00, 0xFFFF, 0x1234, 0x5678, 0x294A, 0xA55A
    };
    uint16_t dst[16] __attribute__((aligned(16)));

    /* 1. Verify 128-bit PIE fill kernel */
    memset(dst, 0, sizeof(dst));
    p4hal_pie_fill_u16_aligned(dst, 0x1234, 2);
    bool fill_ok = true;
    for (int i = 0; i < 16; i++) {
        if (dst[i] != 0x1234) {
            fill_ok = false;
            ESP_LOGW(TAG, "PIE fill mismatch[%d]: exp=0x1234 got=0x%04x", i, dst[i]);
        }
    }

    /* 2. Verify 128-bit PIE BGR5551 -> RGB565 scanout kernel */
    memset(dst, 0, sizeof(dst));
    p4hal_pie_bgr555_to_rgb565_aligned(test_in, dst, 2);
    bool conv_ok = true;
    for (int i = 0; i < 16; i++) {
        uint16_t exp = bgr555_to_rgb565_scalar(test_in[i]);
        if (dst[i] != exp) {
            conv_ok = false;
            ESP_LOGW(TAG, "PIE conv mismatch[%d]: in=0x%04x exp=0x%04x got=0x%04x",
                     i, test_in[i], exp, dst[i]);
        }
    }

    /* 3. Verify 128-bit PIE semi-transparent flat blend across all 4 PSX abr modes */
    bool blend_ok = true;
    const int fr5 = 19, fg5 = 13, fb5 = 25;
    for (int abr = 0; abr < 4; abr++) {
        memcpy(dst, test_in, sizeof(dst));
        p4hal_pie_blend_flat_aligned(dst, fr5, fg5, fb5, abr, 2);
        for (int i = 0; i < 16; i++) {
            uint16_t exp = blend5551_ref(test_in[i], fr5, fg5, fb5, abr);
            if (dst[i] != exp) {
                blend_ok = false;
                ESP_LOGW(TAG, "PIE blend(abr=%d) mismatch[%d]: in=0x%04x exp=0x%04x got=0x%04x",
                         abr, i, test_in[i], exp, dst[i]);
            }
        }
    }

    p4hal_pie_fill_ok = fill_ok;
    p4hal_pie_conv_ok = conv_ok;
    p4hal_pie_blend_ok = blend_ok;
    ESP_LOGI(TAG, "PIE-128 self-test: fill=%s conv=%s blend=%s",
             fill_ok ? "PASS" : "FAIL",
             conv_ok ? "PASS" : "FAIL",
             blend_ok ? "PASS" : "FAIL");
#endif
}

static void convert_row_bgr555_to_rgb565(const uint16_t *restrict src, uint16_t *restrict dst, int w)
{
#if CONFIG_P4HAL_PIE_SIMD
    if (p4hal_pie_conv_ok && (((uintptr_t)src & 15u) == 0u) && (((uintptr_t)dst & 15u) == 0u) && (w >= 8)) {
        int blocks8 = w >> 3;
        p4hal_pie_bgr555_to_rgb565_aligned(src, dst, blocks8);
        int done = blocks8 << 3;
        for (int x = done; x < w; x++) {
            dst[x] = bgr555_to_rgb565_scalar(src[x]);
        }
        return;
    }
#endif
    int x = 0;
    if ((((uintptr_t)src & 3u) == 0u) && (((uintptr_t)dst & 3u) == 0u)) {
        const uint32_t *s32 = (const uint32_t *)src;
        uint32_t *d32 = (uint32_t *)dst;
        int pairs = w >> 1;
        for (int i = 0; i < pairs; i++) {
            d32[i] = bgr555_to_rgb565_pair(s32[i]);
        }
        x = pairs << 1;
    }
    for (; x < w; x++) {
        dst[x] = bgr555_to_rgb565_scalar(src[x]);
    }
}

static void backlight_init(void)
{
#if CONFIG_P4HAL_LCD_BL_GPIO >= 0
    const ledc_timer_config_t timer_cfg = {
        .speed_mode = BL_LEDC_MODE,
        .duty_resolution = BL_LEDC_DUTY_RES,
        .timer_num = BL_LEDC_TIMER,
        .freq_hz = CONFIG_P4HAL_LCD_BL_PWM_FREQ_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer_cfg));
    const ledc_channel_config_t chan_cfg = {
        .gpio_num = CONFIG_P4HAL_LCD_BL_GPIO,
        .speed_mode = BL_LEDC_MODE,
        .channel = BL_LEDC_CHANNEL,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = BL_LEDC_TIMER,
#if CONFIG_P4HAL_LCD_BL_ACTIVE_HIGH
        .duty = 0,
#else
        .duty = BL_LEDC_MAX_DUTY,
#endif
        .hpoint = 0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&chan_cfg));
    s_bl_ready = true;
#endif
}

void p4hal_board_display_set_backlight(int percent)
{
    if (!s_bl_ready) {
        return;
    }
    if (percent < 0) {
        percent = 0;
    } else if (percent > 100) {
        percent = 100;
    }
    uint32_t duty = (BL_LEDC_MAX_DUTY * (uint32_t)percent) / 100U;
#if !CONFIG_P4HAL_LCD_BL_ACTIVE_HIGH
    duty = BL_LEDC_MAX_DUTY - duty;
#endif
    ledc_set_duty(BL_LEDC_MODE, BL_LEDC_CHANNEL, duty);
    ledc_update_duty(BL_LEDC_MODE, BL_LEDC_CHANNEL);
}

int p4hal_board_display_width(void)
{
    return LCD_H_RES;
}

int p4hal_board_display_height(void)
{
    return LCD_V_RES;
}

static void clear_back_buffer(uint16_t *fb)
{
    memset(fb, 0, s_fb_bytes);
    /* Write back & invalidate so PPA DMA writes directly into PSRAM are never
     * overwritten by stale CPU dirty cache lines. */
    esp_cache_msync(fb, s_fb_bytes, ESP_CACHE_MSYNC_FLAG_DIR_C2M | ESP_CACHE_MSYNC_FLAG_INVALIDATE);
}

static void flip_back_buffer(void)
{
    esp_lcd_panel_draw_bitmap(s_panel, 0, 0, LCD_H_RES, LCD_V_RES, s_fb[s_back]);
    xSemaphoreTake(s_vsync_sem, 0);
    xSemaphoreTake(s_vsync_sem, pdMS_TO_TICKS(100));
    s_back ^= 1;
}

static void update_geometry(int w, int h)
{
    if (w == s_geom_w && h == s_geom_h) {
        return;
    }
    s_geom_w = w;
    s_geom_h = h;

    if ((int64_t)w * LCD_V_RES <= (int64_t)h * LCD_H_RES) {
        s_dst_h = LCD_V_RES;
        s_dst_w = (int)((int64_t)w * LCD_V_RES / h);
    } else {
        s_dst_w = LCD_H_RES;
        s_dst_h = (int)((int64_t)h * LCD_H_RES / w);
    }
    /* Shift game image to the left edge (x=0) so the right-hand black region
     * (x=800..1023 on 1024x600) hosts the live FPS & memory telemetry sidebar. */
    s_dst_x = 0;
    s_dst_y = (LCD_V_RES - s_dst_h) / 2;
    s_hud_dirty_mask = 0x3;

    for (int x = 0; x < s_dst_w; x++) {
        s_xmap[x] = (uint16_t)(((int64_t)x * w) / s_dst_w);
    }
    for (int y = 0; y < LCD_V_RES; y++) {
        int dy = y - s_dst_y;
        s_ymap[y] = (dy < 0 || dy >= s_dst_h) ? -1 : (int16_t)(((int64_t)dy * h) / s_dst_h);
    }
    s_borders_clean[0] = s_borders_clean[1] = 0;
    ESP_LOGI(TAG, "PSX %dx%d -> panel %dx%d at (%d,%d) [%s + %s]", w, h, s_dst_w, s_dst_h, s_dst_x, s_dst_y,
             s_use_ppa ? "PPA-SRM" : "CPU-scale",
#if CONFIG_P4HAL_PIE_SIMD
             "PIE-SIMD"
#else
             "scalar-C"
#endif
    );
}

static void render_psx_ppa(const uint16_t *src, int w, int h, int stride)
{
    uint16_t *fb = s_fb[s_back];
    if (!s_borders_clean[s_back]) {
        clear_back_buffer(fb);
        s_borders_clean[s_back] = 1;
    }

    for (int y = 0; y < h; y++) {
        convert_row_bgr555_to_rgb565(src + (size_t)y * (size_t)stride, s_stage_rgb565 + (size_t)y * (size_t)w, w);
    }

    /* Flush staging buffer to memory before PPA reads it via 2D-DMA. */
    esp_cache_msync(s_stage_rgb565, s_stage_bytes, ESP_CACHE_MSYNC_FLAG_DIR_C2M);

    float sx = (float)s_dst_w / (float)w;
    float sy = (float)s_dst_h / (float)h;

    ppa_srm_oper_config_t srm_cfg = {
        .in = {
            .buffer = s_stage_rgb565,
            .pic_w = (uint32_t)w,
            .pic_h = (uint32_t)h,
            .block_w = (uint32_t)w,
            .block_h = (uint32_t)h,
            .block_offset_x = 0,
            .block_offset_y = 0,
            .srm_cm = PPA_SRM_COLOR_MODE_RGB565,
        },
        .out = {
            .buffer = fb,
            .buffer_size = (uint32_t)s_fb_bytes,
            .pic_w = LCD_H_RES,
            .pic_h = LCD_V_RES,
            .block_offset_x = (uint32_t)s_dst_x,
            .block_offset_y = (uint32_t)s_dst_y,
            .srm_cm = PPA_SRM_COLOR_MODE_RGB565,
        },
        .rotation_angle = PPA_SRM_ROTATION_ANGLE_0,
        .scale_x = sx,
        .scale_y = sy,
        .mirror_x = false,
        .mirror_y = false,
        .rgb_swap = false,
        .byte_swap = false,
        .mode = PPA_TRANS_MODE_BLOCKING,
    };

    esp_err_t err = ppa_do_scale_rotate_mirror(s_ppa_srm, &srm_cfg);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "PPA SRM failed (%s), switching to CPU scaling", esp_err_to_name(err));
        s_use_ppa = false;
        return;
    }

    if (s_hud_dirty_mask & (1u << s_back)) {
        draw_sidebar_hud(fb);
        s_hud_dirty_mask &= (uint8_t)~(1u << s_back);
    }

    flip_back_buffer();
}

static void render_psx_cpu(const uint16_t *src, int w, int h, int stride)
{
    uint16_t *fb = s_fb[s_back];
    if (!s_borders_clean[s_back]) {
        memset(fb, 0, s_fb_bytes);
        s_borders_clean[s_back] = 1;
    }

    int prev_src = -1;
    uint16_t *prev_dst = NULL;
    const size_t line_bytes = (size_t)s_dst_w * 2;
    uint16_t row_rgb565[PSX_MAX_W] __attribute__((aligned(16)));

    for (int y = 0; y < LCD_V_RES; y++) {
        int sy = s_ymap[y];
        if (sy < 0) {
            continue;
        }
        uint16_t *dst = fb + (size_t)y * LCD_H_RES + s_dst_x;
        if (sy == prev_src && prev_dst) {
            memcpy(dst, prev_dst, line_bytes);
            continue;
        }
        convert_row_bgr555_to_rgb565(src + (size_t)sy * (size_t)stride, row_rgb565, w);
        uint16_t *line = s_line;
        const uint16_t *xm = s_xmap;
        int n = s_dst_w;
        int x = 0;
        for (; x + 4 <= n; x += 4) {
            line[x + 0] = row_rgb565[xm[x + 0]];
            line[x + 1] = row_rgb565[xm[x + 1]];
            line[x + 2] = row_rgb565[xm[x + 2]];
            line[x + 3] = row_rgb565[xm[x + 3]];
        }
        for (; x < n; x++) {
            line[x] = row_rgb565[xm[x]];
        }
        memcpy(dst, line, line_bytes);
        prev_src = sy;
        prev_dst = dst;
    }

    if (s_hud_dirty_mask & (1u << s_back)) {
        draw_sidebar_hud(fb);
        s_hud_dirty_mask &= (uint8_t)~(1u << s_back);
    }

    flip_back_buffer();
}

static void present_task(void *arg)
{
    int64_t stat_t0 = esp_timer_get_time();
    int64_t hud_fps_t0 = stat_t0;
    int64_t busy_us = 0;
    int frames = 0;
    int hud_frames = 0;
    int64_t hud_busy_us = 0;

    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        psx_frame_req_t req;
        req.src = s_req.src;
        req.w = s_req.w;
        req.h = s_req.h;
        req.stride = s_req.stride;
        if (!req.src || req.w <= 0 || req.h <= 0 || req.w > PSX_MAX_W || req.h > PSX_MAX_H) {
            continue;
        }

        int64_t now_pre = esp_timer_get_time();
        if (now_pre - s_hud_last_us >= HUD_UPDATE_US) {
            s_hud_last_us = now_pre;
            s_hud_dirty_mask = 0x3;
        }

        xSemaphoreTake(s_display_lock, portMAX_DELAY);
        int64_t t0 = esp_timer_get_time();
        update_geometry(req.w, req.h);
        if (s_use_ppa && s_ppa_srm && s_stage_rgb565) {
            render_psx_ppa(req.src, req.w, req.h, req.stride);
        } else {
            render_psx_cpu(req.src, req.w, req.h, req.stride);
        }
        int64_t t1 = esp_timer_get_time();
        xSemaphoreGive(s_display_lock);

        busy_us += t1 - t0;
        frames++;
        hud_busy_us += t1 - t0;
        hud_frames++;
        if (t1 - hud_fps_t0 >= HUD_UPDATE_US) {
            double dt_s = (double)(t1 - hud_fps_t0) / 1e6;
            s_hud_disp_fps = (float)((double)hud_frames / (dt_s > 0.001 ? dt_s : 0.001));
            s_hud_frame_ms = hud_frames ? (float)(hud_busy_us / 1000.0 / hud_frames) : 0.0f;
            hud_fps_t0 = t1;
            hud_busy_us = 0;
            hud_frames = 0;
        }
        if (t1 - stat_t0 >= 10 * 1000000LL) {
            ESP_LOGI(TAG, "present (%s): %.1f fps, avg %.2f ms/frame (incl. vsync)",
                     s_use_ppa ? "PPA" : "CPU",
                     frames * 1e6 / (double)(t1 - stat_t0),
                     frames ? busy_us / 1000.0 / frames : 0.0);
            stat_t0 = t1;
            busy_us = 0;
            frames = 0;
        }
    }
}

void p4hal_board_display_set_fps(float game_fps)
{
    s_hud_game_fps = game_fps;
}

void p4hal_board_display_present_psx(const uint16_t *src, int src_w, int src_h, int vram_stride)
{
    if (!s_panel || !s_present_task || !src) {
        return;
    }
    s_req.src = src;
    s_req.w = src_w;
    s_req.h = src_h;
    s_req.stride = vram_stride;
    xTaskNotifyGive(s_present_task);
}

/* ------------------------------------------------------------------------- */
/* Tiny 5x7 font for boot / status / error screens                           */
/* ------------------------------------------------------------------------- */

typedef struct {
    char c;
    uint8_t rows[7];
} glyph_t;

static const glyph_t s_font[] = {
    {'A', {0x0E, 0x11, 0x11, 0x11, 0x1F, 0x11, 0x11}}, {'B', {0x1E, 0x11, 0x11, 0x1E, 0x11, 0x11, 0x1E}},
    {'C', {0x0E, 0x11, 0x10, 0x10, 0x10, 0x11, 0x0E}}, {'D', {0x1C, 0x12, 0x11, 0x11, 0x11, 0x12, 0x1C}},
    {'E', {0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x1F}}, {'F', {0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x10}},
    {'G', {0x0E, 0x11, 0x10, 0x17, 0x11, 0x11, 0x0F}}, {'H', {0x11, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11}},
    {'I', {0x0E, 0x04, 0x04, 0x04, 0x04, 0x04, 0x0E}}, {'J', {0x07, 0x02, 0x02, 0x02, 0x02, 0x12, 0x0C}},
    {'K', {0x11, 0x12, 0x14, 0x18, 0x14, 0x12, 0x11}}, {'L', {0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x1F}},
    {'M', {0x11, 0x1B, 0x15, 0x15, 0x11, 0x11, 0x11}}, {'N', {0x11, 0x11, 0x19, 0x15, 0x13, 0x11, 0x11}},
    {'O', {0x0E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E}}, {'P', {0x1E, 0x11, 0x11, 0x1E, 0x10, 0x10, 0x10}},
    {'Q', {0x0E, 0x11, 0x11, 0x11, 0x15, 0x12, 0x0D}}, {'R', {0x1E, 0x11, 0x11, 0x1E, 0x14, 0x12, 0x11}},
    {'S', {0x0F, 0x10, 0x10, 0x0E, 0x01, 0x01, 0x1E}}, {'T', {0x1F, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04}},
    {'U', {0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E}}, {'V', {0x11, 0x11, 0x11, 0x11, 0x11, 0x0A, 0x04}},
    {'W', {0x11, 0x11, 0x11, 0x15, 0x15, 0x15, 0x0A}}, {'X', {0x11, 0x11, 0x0A, 0x04, 0x0A, 0x11, 0x11}},
    {'Y', {0x11, 0x11, 0x11, 0x0A, 0x04, 0x04, 0x04}}, {'Z', {0x1F, 0x01, 0x02, 0x04, 0x08, 0x10, 0x1F}},
    {'0', {0x0E, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0E}}, {'1', {0x04, 0x0C, 0x04, 0x04, 0x04, 0x04, 0x0E}},
    {'2', {0x0E, 0x11, 0x01, 0x02, 0x04, 0x08, 0x1F}}, {'3', {0x1F, 0x02, 0x04, 0x02, 0x01, 0x11, 0x0E}},
    {'4', {0x02, 0x06, 0x0A, 0x12, 0x1F, 0x02, 0x02}}, {'5', {0x1F, 0x10, 0x1E, 0x01, 0x01, 0x11, 0x0E}},
    {'6', {0x06, 0x08, 0x10, 0x1E, 0x11, 0x11, 0x0E}}, {'7', {0x1F, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08}},
    {'8', {0x0E, 0x11, 0x11, 0x0E, 0x11, 0x11, 0x0E}}, {'9', {0x0E, 0x11, 0x11, 0x0F, 0x01, 0x02, 0x0C}},
    {'.', {0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x0C}}, {':', {0x00, 0x0C, 0x0C, 0x00, 0x0C, 0x0C, 0x00}},
    {'-', {0x00, 0x00, 0x00, 0x1F, 0x00, 0x00, 0x00}}, {'/', {0x00, 0x01, 0x02, 0x04, 0x08, 0x10, 0x00}},
    {'(', {0x02, 0x04, 0x08, 0x08, 0x08, 0x04, 0x02}}, {')', {0x08, 0x04, 0x02, 0x02, 0x02, 0x04, 0x08}},
    {'%', {0x18, 0x19, 0x02, 0x04, 0x08, 0x13, 0x03}}, {'_', {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1F}},
    {',', {0x00, 0x00, 0x00, 0x00, 0x0C, 0x04, 0x08}}, {'!', {0x04, 0x04, 0x04, 0x04, 0x04, 0x00, 0x04}},
    {'=', {0x00, 0x00, 0x1F, 0x00, 0x1F, 0x00, 0x00}}, {'+', {0x00, 0x04, 0x04, 0x1F, 0x04, 0x04, 0x00}},
    {'?', {0x0E, 0x11, 0x01, 0x02, 0x04, 0x00, 0x04}}, {'>', {0x08, 0x04, 0x02, 0x01, 0x02, 0x04, 0x08}},
    {'<', {0x02, 0x04, 0x08, 0x10, 0x08, 0x04, 0x02}},
};

static const uint8_t *find_glyph(char c)
{
    c = (char)toupper((unsigned char)c);
    for (size_t i = 0; i < sizeof(s_font) / sizeof(s_font[0]); i++) {
        if (s_font[i].c == c) {
            return s_font[i].rows;
        }
    }
    return NULL;
}

#define FONT_SCALE 3
#define CHAR_W     (6 * FONT_SCALE)
#define CHAR_H     (10 * FONT_SCALE)

static void draw_text(uint16_t *fb, int x, int y, const char *text, uint16_t color)
{
    int cx = x;
    for (const char *p = text; *p; p++) {
        if (*p == '\n') {
            cx = x;
            y += CHAR_H;
            continue;
        }
        if (cx + CHAR_W > LCD_H_RES) {
            cx = x;
            y += CHAR_H;
        }
        const uint8_t *g = find_glyph(*p);
        if (g && y + 7 * FONT_SCALE <= LCD_V_RES) {
            for (int r = 0; r < 7; r++) {
                for (int c = 0; c < 5; c++) {
                    if (g[r] & (0x10 >> c)) {
                        for (int sy = 0; sy < FONT_SCALE; sy++) {
                            uint16_t *row = fb + (size_t)(y + r * FONT_SCALE + sy) * LCD_H_RES + cx + c * FONT_SCALE;
                            for (int sx = 0; sx < FONT_SCALE; sx++) {
                                row[sx] = color;
                            }
                        }
                    }
                }
            }
        }
        cx += CHAR_W;
    }
}

static void draw_rect(uint16_t *fb, int x, int y, int w, int h, uint16_t color)
{
    if (x < 0) { w += x; x = 0; }
    if (y < 0) { h += y; y = 0; }
    if (x + w > LCD_H_RES) w = LCD_H_RES - x;
    if (y + h > LCD_V_RES) h = LCD_V_RES - y;
    if (w <= 0 || h <= 0) return;
    for (int r = 0; r < h; r++) {
        uint16_t *row = fb + (size_t)(y + r) * LCD_H_RES + x;
        for (int c = 0; c < w; c++) {
            row[c] = color;
        }
    }
}

static void draw_text_scaled(uint16_t *fb, int x, int y, const char *text, uint16_t color, int scale)
{
    int cw = 6 * scale;
    int ch = 10 * scale;
    int cx = x;
    for (const char *p = text; *p; p++) {
        if (*p == '\n') {
            cx = x;
            y += ch;
            continue;
        }
        if (cx + cw > LCD_H_RES) {
            break;
        }
        const uint8_t *g = find_glyph(*p);
        if (g && y + 7 * scale <= LCD_V_RES) {
            for (int r = 0; r < 7; r++) {
                for (int c = 0; c < 5; c++) {
                    if (g[r] & (0x10 >> c)) {
                        for (int sy = 0; sy < scale; sy++) {
                            uint16_t *row = fb + (size_t)(y + r * scale + sy) * LCD_H_RES + cx + c * scale;
                            for (int sx = 0; sx < scale; sx++) {
                                row[sx] = color;
                            }
                        }
                    }
                }
            }
        }
        cx += cw;
    }
}

static void draw_bar(uint16_t *fb, int x, int y, int w, int h, int pct, uint16_t fill_col)
{
    if (pct < 0) pct = 0;
    if (pct > 100) pct = 100;
    const uint16_t col_border = 0x2965; /* dark gray-green */
    const uint16_t col_bg     = 0x0841; /* near-black */
    draw_rect(fb, x, y, w, h, col_border);
    draw_rect(fb, x + 1, y + 1, w - 2, h - 2, col_bg);
    int inner_w = ((w - 4) * pct) / 100;
    if (inner_w > 0) {
        draw_rect(fb, x + 2, y + 2, inner_w, h - 4, fill_col);
    }
}

static void draw_sidebar_hud(uint16_t *fb)
{
    if (s_dst_x + s_dst_w > HUD_X0) {
        return; /* no room on right side */
    }

    const uint16_t col_bg     = 0x0000;
    const uint16_t col_accent = 0x07E0; /* accent green */
    const uint16_t col_dim    = 0x03E0; /* dark green */
    const uint16_t col_cyan   = 0x07FF;
    const uint16_t col_white  = 0xFFFF;
    const uint16_t col_yellow = 0xFFE0;
    const uint16_t col_red    = 0xF800;
    const uint16_t col_line   = 0x19E3;

    /* Clear sidebar area [HUD_X0..1023, 0..599] (exact 128B aligned per row!) */
    draw_rect(fb, HUD_X0, 0, HUD_W, LCD_V_RES, col_bg);
    /* Left vertical accent line at x=HUD_X0 */
    draw_rect(fb, HUD_X0, 0, 2, LCD_V_RES, col_dim);

    int tx = HUD_X0 + 12;
    int y = 18;
    char line[32];

    /* Header */
    draw_text_scaled(fb, tx, y, "ESP32-P4", col_accent, 2);
    y += 24;
    draw_text_scaled(fb, tx, y, "P4-PSX-HAL", col_dim, 2);
    y += 24;
    draw_rect(fb, tx, y, HUD_W - 22, 2, col_line);
    y += 12;

    /* FPS section */
    float gfps = s_hud_game_fps;
    float dfps = s_hud_disp_fps;
    float show_fps = (gfps > 0.1f) ? gfps : dfps;
    uint16_t fps_col = (show_fps >= 22.0f) ? col_accent : (show_fps >= 15.0f ? col_yellow : col_red);

    draw_text_scaled(fb, tx, y, "FPS", col_cyan, 2);
    y += 24;
    snprintf(line, sizeof(line), "%4.1f", (double)show_fps);
    draw_text_scaled(fb, tx, y, line, fps_col, 4);
    y += 40;
    snprintf(line, sizeof(line), "DISP:%4.1f", (double)dfps);
    draw_text_scaled(fb, tx, y, line, col_white, 2);
    y += 22;
    snprintf(line, sizeof(line), "TIME:%4.1fMS", (double)s_hud_frame_ms);
    draw_text_scaled(fb, tx, y, line, col_white, 2);
    y += 24;
    draw_rect(fb, tx, y, HUD_W - 22, 2, col_line);
    y += 12;

    /* Internal HP SRAM section */
    size_t sram_free = heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    size_t sram_min  = heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    size_t sram_max  = heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    size_t sram_tot  = s_total_sram > sram_free ? s_total_sram : sram_free;
    int sram_used_pct = sram_tot ? (int)(((sram_tot - sram_free) * 100u) / sram_tot) : 0;

    draw_text_scaled(fb, tx, y, "INT SRAM", col_cyan, 2);
    y += 24;
    snprintf(line, sizeof(line), "FREE:%3uKB", (unsigned)(sram_free / 1024u));
    draw_text_scaled(fb, tx, y, line, col_white, 2);
    y += 22;
    snprintf(line, sizeof(line), "MIN :%3uKB", (unsigned)(sram_min / 1024u));
    draw_text_scaled(fb, tx, y, line, col_yellow, 2);
    y += 22;
    snprintf(line, sizeof(line), "BLK :%3uKB", (unsigned)(sram_max / 1024u));
    draw_text_scaled(fb, tx, y, line, col_dim, 2);
    y += 24;
    draw_bar(fb, tx, y, HUD_W - 22, 14, sram_used_pct,
             sram_used_pct > 85 ? col_red : col_accent);
    y += 22;
    draw_rect(fb, tx, y, HUD_W - 22, 2, col_line);
    y += 12;

    /* External PSRAM section */
    size_t psram_free = heap_caps_get_free_size(MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    size_t psram_tot  = s_total_psram > psram_free ? s_total_psram : psram_free;
    size_t psram_used = psram_tot - psram_free;
    int psram_used_pct = psram_tot ? (int)((psram_used * 100u) / psram_tot) : 0;

    draw_text_scaled(fb, tx, y, "EXT PSRAM", col_cyan, 2);
    y += 24;
    snprintf(line, sizeof(line), "FREE:%4.1fMB", (double)psram_free / (1024.0 * 1024.0));
    draw_text_scaled(fb, tx, y, line, col_white, 2);
    y += 22;
    snprintf(line, sizeof(line), "USED:%4.1fMB", (double)psram_used / (1024.0 * 1024.0));
    draw_text_scaled(fb, tx, y, line, col_dim, 2);
    y += 24;
    draw_bar(fb, tx, y, HUD_W - 22, 14, psram_used_pct, col_cyan);
    y += 22;
    draw_rect(fb, tx, y, HUD_W - 22, 2, col_line);
    y += 12;

    /* HW Status footer */
    draw_text_scaled(fb, tx, y, "CPU :360MHZ", col_dim, 2);
    y += 20;
    draw_text_scaled(fb, tx, y, s_use_ppa ? "PPA :2.5X" : "CPU :SCALE", col_dim, 2);
    y += 20;
    draw_text_scaled(fb, tx, y, (p4hal_pie_conv_ok && p4hal_pie_blend_ok) ? "PIE :128BIT" : "PIE :OFF", col_dim, 2);
    y += 20;
    {
        p4hal_atom_ds4_status_t ds4;
        p4hal_atom_ds4_get_status(&ds4);
        uint16_t ds4_col = col_dim;
        if (ds4.atom_online && ds4.ds4_connected) {
            if (ds4.battery <= 10) {
                snprintf(line, sizeof(line), "DS4 :%u%%", (unsigned)(ds4.battery * 10u));
            } else {
                snprintf(line, sizeof(line), "DS4 :READY");
            }
            ds4_col = (ds4.battery <= 2) ? col_red : col_accent;
        } else if (ds4.atom_online) {
            snprintf(line, sizeof(line), ds4.link_state == 2 ? "DS4 :CONN" : "DS4 :SCAN");
            ds4_col = col_yellow;
        } else {
            snprintf(line, sizeof(line), "DS4 :OFF");
        }
        draw_text_scaled(fb, tx, y, line, ds4_col, 2);
    }

    /* Flush ONLY the disjoint right sidebar cache lines (x=832..1023 -> 384 B
     * = exact 3x 128B L2 lines per row) so MIPI-DSI DMA sees fresh pixels
     * without ever touching PPA's x=0..799 cache lines. */
    for (int r = 0; r < LCD_V_RES; r++) {
        esp_cache_msync(fb + (size_t)r * LCD_H_RES + HUD_X0,
                        (size_t)HUD_W * sizeof(uint16_t),
                        ESP_CACHE_MSYNC_FLAG_DIR_C2M);
    }
}

void p4hal_board_display_message(const char *title, const char *body)
{
    if (!s_panel) {
        return;
    }
    xSemaphoreTake(s_display_lock, portMAX_DELAY);
    uint16_t *fb = s_fb[s_back];
    memset(fb, 0, s_fb_bytes);
    draw_text(fb, 40, 60, title ? title : "", 0x07E0); /* accent green */
    draw_text(fb, 40, 60 + 2 * CHAR_H, body ? body : "", 0xFFFF);
    s_borders_clean[s_back] = 0;
    flip_back_buffer();
    s_borders_clean[s_back] = 0;
    xSemaphoreGive(s_display_lock);
}

static void init_ppa_srm(void)
{
#if CONFIG_P4HAL_DISPLAY_USE_PPA
    uint32_t ext_align = cache_hal_get_cache_line_size(CACHE_LL_LEVEL_EXT_MEM, CACHE_TYPE_DATA);
    uint32_t int_align = cache_hal_get_cache_line_size(CACHE_LL_LEVEL_INT_MEM, CACHE_TYPE_DATA);
    size_t align = ext_align > int_align ? ext_align : int_align;
    if (align < 64) {
        align = 64;
    }

    s_stage_bytes = ALIGN_UP((size_t)PSX_MAX_W * PSX_MAX_H * sizeof(uint16_t), align);
    /* Keep staging buffer in PSRAM (150 KiB) so internal HP SRAM stays free for
     * the 2D-DMA texture page cache and FreeRTOS mts stacks. */
    s_stage_rgb565 = heap_caps_aligned_calloc(align, 1, s_stage_bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!s_stage_rgb565) {
        ESP_LOGW(TAG, "PPA staging alloc failed, falling back to CPU scaling");
        return;
    }

    const ppa_client_config_t ppa_cfg = {
        .oper_type = PPA_OPERATION_SRM,
        .max_pending_trans_num = 1,
        .data_burst_length = PPA_DATA_BURST_LENGTH_128,
    };
    esp_err_t err = ppa_register_client(&ppa_cfg, &s_ppa_srm);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "ppa_register_client failed (%s), falling back to CPU scaling", esp_err_to_name(err));
        free(s_stage_rgb565);
        s_stage_rgb565 = NULL;
        return;
    }
    s_use_ppa = true;
    ESP_LOGI(TAG, "PPA SRM hardware scaling ready (stage=%p, %u B, align=%u)",
             s_stage_rgb565, (unsigned)s_stage_bytes, (unsigned)align);
#endif
}

esp_err_t p4hal_board_display_init(void)
{
    s_total_sram = heap_caps_get_total_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    s_total_psram = heap_caps_get_total_size(MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);

    s_vsync_sem = xSemaphoreCreateBinary();
    s_display_lock = xSemaphoreCreateMutex();
    if (!s_vsync_sem || !s_display_lock) {
        return ESP_ERR_NO_MEM;
    }

    s_line = heap_caps_malloc(LCD_H_RES * sizeof(uint16_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!s_line) {
        return ESP_ERR_NO_MEM;
    }

    backlight_init();

#if CONFIG_P4HAL_LCD_MIPI_PHY_LDO_CHAN >= 0
    esp_ldo_channel_handle_t ldo_mipi_phy = NULL;
    const esp_ldo_channel_config_t ldo_cfg = {
        .chan_id = CONFIG_P4HAL_LCD_MIPI_PHY_LDO_CHAN,
        .voltage_mv = CONFIG_P4HAL_LCD_MIPI_PHY_LDO_VOLTAGE_MV,
    };
    esp_err_t ldo_err = esp_ldo_acquire_channel(&ldo_cfg, &ldo_mipi_phy);
    if (ldo_err != ESP_OK) {
        ESP_LOGE(TAG, "MIPI PHY LDO acquire failed: %s", esp_err_to_name(ldo_err));
        return ldo_err;
    }
#endif

    esp_lcd_dsi_bus_handle_t mipi_dsi_bus = NULL;
    const esp_lcd_dsi_bus_config_t bus_config = {
        .bus_id = 0,
        .num_data_lanes = LCD_MIPI_LANE_NUM,
        .phy_clk_src = MIPI_DSI_PHY_CLK_SRC_DEFAULT,
        .lane_bit_rate_mbps = CONFIG_P4HAL_LCD_MIPI_LANE_BITRATE_MBPS,
    };
    ESP_ERROR_CHECK(esp_lcd_new_dsi_bus(&bus_config, &mipi_dsi_bus));

    esp_lcd_panel_io_handle_t mipi_dbi_io = NULL;
    const esp_lcd_dbi_io_config_t dbi_config = {
        .virtual_channel = 0,
        .lcd_cmd_bits = 8,
        .lcd_param_bits = 8,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_dbi(mipi_dsi_bus, &dbi_config, &mipi_dbi_io));

    const esp_lcd_dpi_panel_config_t dpi_config = {
        .virtual_channel = 0,
        .dpi_clk_src = MIPI_DSI_DPI_CLK_SRC_DEFAULT,
        .dpi_clock_freq_mhz = CONFIG_P4HAL_LCD_DPI_CLK_MHZ,
        .in_color_format = LCD_COLOR_FMT_RGB565,
        .out_color_format = LCD_COLOR_FMT_RGB565,
        .num_fbs = 2,
        .video_timing = {
            .h_size = LCD_H_RES,
            .v_size = LCD_V_RES,
            .hsync_pulse_width = CONFIG_P4HAL_LCD_HSYNC_PULSE_WIDTH,
            .hsync_back_porch = CONFIG_P4HAL_LCD_HSYNC_BACK_PORCH,
            .hsync_front_porch = CONFIG_P4HAL_LCD_HSYNC_FRONT_PORCH,
            .vsync_pulse_width = CONFIG_P4HAL_LCD_VSYNC_PULSE_WIDTH,
            .vsync_back_porch = CONFIG_P4HAL_LCD_VSYNC_BACK_PORCH,
            .vsync_front_porch = CONFIG_P4HAL_LCD_VSYNC_FRONT_PORCH,
        },
        .flags = {
            .use_dma2d = false,
        },
    };
    const ek79007_vendor_config_t vendor_config = {
        .mipi_config = {
            .dsi_bus = mipi_dsi_bus,
            .dpi_config = &dpi_config,
        },
    };
    const esp_lcd_panel_dev_config_t lcd_dev_config = {
        .reset_gpio_num = CONFIG_P4HAL_LCD_RST_GPIO,
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,
        .bits_per_pixel = 16,
        .vendor_config = (void *)&vendor_config,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_ek79007(mipi_dbi_io, &lcd_dev_config, &s_panel));
    ESP_ERROR_CHECK(esp_lcd_panel_reset(s_panel));
    ESP_ERROR_CHECK(esp_lcd_panel_init(s_panel));

    void *fb0 = NULL, *fb1 = NULL;
    ESP_ERROR_CHECK(esp_lcd_dpi_panel_get_frame_buffer(s_panel, 2, &fb0, &fb1));
    s_fb[0] = fb0;
    s_fb[1] = fb1;
    s_fb_bytes = (size_t)LCD_H_RES * LCD_V_RES * sizeof(uint16_t);
    clear_back_buffer(s_fb[0]);
    clear_back_buffer(s_fb[1]);

    const esp_lcd_dpi_panel_event_callbacks_t cbs = {
        .on_refresh_done = on_refresh_done,
    };
    ESP_ERROR_CHECK(esp_lcd_dpi_panel_register_event_callbacks(s_panel, &cbs, NULL));

    run_pie_selftest();
    init_ppa_srm();

    s_back = 0;
    flip_back_buffer();

    if (xTaskCreatePinnedToCore(present_task, "p4hal_board_present", 4096, NULL, 8, &s_present_task, 1) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }

    for (int b = 0; b <= CONFIG_P4HAL_LCD_BL_DEFAULT_BRIGHTNESS; b += 10) {
        p4hal_board_display_set_backlight(b);
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    p4hal_board_display_set_backlight(CONFIG_P4HAL_LCD_BL_DEFAULT_BRIGHTNESS);

    ESP_LOGI(TAG, "EK79007 %dx%d ready (2 PSRAM fbs: %p / %p, PPA=%d)",
             LCD_H_RES, LCD_V_RES, fb0, fb1, (int)s_use_ppa);
    return ESP_OK;
}
