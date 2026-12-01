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
 * I2S standard-mode (Philips, 16-bit stereo) DAC output on WT9932P4-TINY.
 * Default pins: WS=GPIO13, DOUT=GPIO14, BCLK=GPIO15, 44.1 kHz, 32-bit slots.
 */
#include <string.h>

#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "driver/i2s_std.h"

#include "p4hal_board.h"

static const char *TAG = "p4hal_board_audio";

#define AUDIO_BLOCK_FRAMES 256

#if CONFIG_P4HAL_I2S_SLOT_32BIT
#define AUDIO_SLOT_BITS 32
#else
#define AUDIO_SLOT_BITS 16
#endif

static i2s_chan_handle_t s_tx;
static volatile p4hal_board_audio_mix_cb_t s_cb;
static void *volatile s_cb_user;
static volatile bool s_paused;

static void audio_task(void *arg)
{
    int16_t *block = heap_caps_malloc(AUDIO_BLOCK_FRAMES * 2 * sizeof(int16_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    assert(block);

    for (;;) {
        p4hal_board_audio_mix_cb_t cb = s_cb;
        if (cb && !s_paused) {
            cb(block, AUDIO_BLOCK_FRAMES, s_cb_user);
        } else {
            memset(block, 0, AUDIO_BLOCK_FRAMES * 2 * sizeof(int16_t));
        }
        size_t written = 0;
        i2s_channel_write(s_tx, block, AUDIO_BLOCK_FRAMES * 2 * sizeof(int16_t), &written, portMAX_DELAY);
    }
}

esp_err_t p4hal_board_audio_init(void)
{
    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    chan_cfg.auto_clear = true;
    chan_cfg.dma_desc_num = 6;
    chan_cfg.dma_frame_num = AUDIO_BLOCK_FRAMES;

    esp_err_t err = i2s_new_channel(&chan_cfg, &s_tx, NULL);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "i2s_new_channel: %s", esp_err_to_name(err));
        return err;
    }

    i2s_std_config_t std_cfg = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(CONFIG_P4HAL_I2S_SAMPLE_RATE),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED,
            .bclk = CONFIG_P4HAL_I2S_PIN_BCLK,
            .ws = CONFIG_P4HAL_I2S_PIN_WSEL,
            .dout = CONFIG_P4HAL_I2S_PIN_DOUT,
            .din = I2S_GPIO_UNUSED,
            .invert_flags = {0},
        },
    };
#if CONFIG_P4HAL_I2S_SLOT_32BIT
    std_cfg.slot_cfg.slot_bit_width = I2S_SLOT_BIT_WIDTH_32BIT;
#endif
    err = i2s_channel_init_std_mode(s_tx, &std_cfg);
    if (err == ESP_OK) {
        err = i2s_channel_enable(s_tx);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "I2S init failed: %s", esp_err_to_name(err));
        i2s_del_channel(s_tx);
        s_tx = NULL;
        return err;
    }

    if (xTaskCreatePinnedToCore(audio_task, "p4hal_board_audio", 4096, NULL, 9, NULL, 1) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    ESP_LOGI(TAG, "I2S out %d Hz 16-bit stereo, %d-bit slots (BCLK=%d WS=%d DOUT=%d)",
             CONFIG_P4HAL_I2S_SAMPLE_RATE, AUDIO_SLOT_BITS,
             CONFIG_P4HAL_I2S_PIN_BCLK, CONFIG_P4HAL_I2S_PIN_WSEL, CONFIG_P4HAL_I2S_PIN_DOUT);
    return ESP_OK;
}

int p4hal_board_audio_sample_rate(void)
{
    return CONFIG_P4HAL_I2S_SAMPLE_RATE;
}

void p4hal_board_audio_set_mixer(p4hal_board_audio_mix_cb_t cb, void *user)
{
    s_cb = NULL;
    s_cb_user = user;
    s_cb = cb;
}

void p4hal_board_audio_pause(bool paused)
{
    s_paused = paused;
}
