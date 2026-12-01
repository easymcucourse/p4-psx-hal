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
 * SDMMC slot 1 (GPIO matrix, 4-bit) FAT mount at 50 MHz on WT9932P4-TINY.
 * Reuses the proven SDIO200/4 + input-delay phase probe pipeline from ESP_RA.
 */
#include <string.h>

#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "esp_vfs_fat.h"
#include "esp_private/esp_clk_tree_common.h"
#include "esp_private/periph_ctrl.h"
#include "hal/sdmmc_ll.h"
#include "driver/sdmmc_host.h"
#include "sdmmc_cmd.h"
#if SOC_SDMMC_IO_POWER_EXTERNAL
#include "sd_pwr_ctrl_by_on_chip_ldo.h"
#endif

#include "p4hal_board.h"

static const char *TAG = "p4hal_board_sdcard";

#define PROBE_SECTORS 128 /* 64 KiB */

typedef struct {
    soc_periph_sdmmc_clk_src_t src;
    int div;
    int khz;
} clk_profile_t;

static const clk_profile_t s_clk_safe = {SDMMC_CLK_SRC_PLL160M, 8, 20000};
static const clk_profile_t s_clk_50m = {SDMMC_CLK_SRC_SDIO_200M, 4, 50000};

static sdmmc_card_t *s_card;
static int s_freq_khz;
static sdmmc_host_t s_host;
static sdmmc_slot_config_t s_slot;

static const esp_vfs_fat_sdmmc_mount_config_t s_mount_config = {
    .format_if_mount_failed = false,
    .max_files = 16,
    .allocation_unit_size = 32 * 1024,
};

static void apply_hw_clock(const clk_profile_t *p)
{
    esp_clk_tree_enable_src((soc_module_clk_t)p->src, true);
    PERIPH_RCC_ATOMIC() {
        sdmmc_ll_set_clock_div(SDMMC_LL_GET_HW(0), p->div);
        sdmmc_ll_select_clk_source(SDMMC_LL_GET_HW(0), p->src);
        sdmmc_ll_init_phase_delay(SDMMC_LL_GET_HW(0));
#if SOC_CLK_SDIO_PLL_SUPPORTED
        if (p->src == SDMMC_CLK_SRC_SDIO_200M) {
            sdmmc_ll_enable_sdio_pll(SDMMC_LL_GET_HW(0), true);
        }
#endif
    }
    esp_rom_delay_us(50);
}

static esp_err_t mount_card(void)
{
    esp_err_t err = esp_vfs_fat_sdmmc_mount(P4HAL_BOARD_SD_MOUNT, &s_host, &s_slot, &s_mount_config, &s_card);
    if (err != ESP_OK) {
        s_card = NULL;
    }
    return err;
}

static esp_err_t remount_card(void)
{
    if (s_card) {
        apply_hw_clock(&s_clk_safe);
        sdmmc_host_set_input_delay(SDMMC_HOST_SLOT_1, SDMMC_DELAY_PHASE_0);
        esp_vfs_fat_sdcard_unmount(P4HAL_BOARD_SD_MOUNT, s_card);
        s_card = NULL;
    }
    vTaskDelay(pdMS_TO_TICKS(50));
    esp_err_t err = mount_card();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Re-mount failed: %s", esp_err_to_name(err));
    }
    return err;
}

static bool probe_reads(uint8_t *buf, const uint8_t *ref, int passes)
{
    for (int pass = 0; pass < passes; pass++) {
        memset(buf, 0xA5, PROBE_SECTORS * 512);
        if (sdmmc_read_sectors(s_card, buf, 0, PROBE_SECTORS) != ESP_OK ||
            memcmp(buf, ref, PROBE_SECTORS * 512) != 0) {
            return false;
        }
    }
    return true;
}

static int pick_phase(int good_mask)
{
    int best_start = -1, best_len = 0;
    for (int start = 0; start < 4; start++) {
        int len = 0;
        while (start + len < 4 && (good_mask & (1 << (start + len)))) {
            len++;
        }
        if (len > best_len) {
            best_len = len;
            best_start = start;
        }
    }
    return best_len ? best_start + best_len / 2 : -1;
}

static void tune_50mhz(void)
{
    s_freq_khz = s_card->real_freq_khz;
    if (CONFIG_P4HAL_SDMMC_TARGET_FREQ_KHZ < 50000) {
        return;
    }

    uint8_t *ref = heap_caps_malloc(PROBE_SECTORS * 512, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    uint8_t *buf = heap_caps_malloc(PROBE_SECTORS * 512, MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
    if (!buf) {
        buf = heap_caps_malloc(PROBE_SECTORS * 512, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    }
    if (!ref || !buf) {
        ESP_LOGW(TAG, "No memory for clock probe; staying at %d kHz", s_freq_khz);
        goto out;
    }

    if (sdmmc_read_sectors(s_card, ref, 0, PROBE_SECTORS) != ESP_OK) {
        ESP_LOGW(TAG, "Reference read failed; staying at %d kHz", s_freq_khz);
        goto out;
    }

    int good_mask = 0;
    for (int ph = SDMMC_DELAY_PHASE_0; ph <= SDMMC_DELAY_PHASE_3; ph++) {
        apply_hw_clock(&s_clk_50m);
        sdmmc_host_set_input_delay(SDMMC_HOST_SLOT_1, (sdmmc_delay_phase_t)ph);
        if (probe_reads(buf, ref, 4)) {
            good_mask |= 1 << ph;
        } else if (remount_card() != ESP_OK) {
            goto out;
        }
    }

    int chosen = pick_phase(good_mask);
    if (chosen >= 0) {
        apply_hw_clock(&s_clk_50m);
        sdmmc_host_set_input_delay(SDMMC_HOST_SLOT_1, (sdmmc_delay_phase_t)chosen);
        if (probe_reads(buf, ref, 8)) {
            s_freq_khz = s_clk_50m.khz;
            ESP_LOGI(TAG, "50 MHz (SDIO200/4) enabled, phase mask 0x%x -> P%d", good_mask, chosen);
            goto out;
        }
        ESP_LOGW(TAG, "50 MHz P%d failed verification", chosen);
    }

    ESP_LOGW(TAG, "No stable phase at 50 MHz (mask 0x%x); using driver clock", good_mask);
    if (remount_card() == ESP_OK) {
        s_freq_khz = s_card->real_freq_khz;
    }

out:
    free(ref);
    free(buf);
}

static void quick_benchmark(void)
{
    const size_t chunk = 64 * 1024;
    uint8_t *buf = heap_caps_malloc(chunk, MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
    if (!buf) {
        return;
    }
    int64_t t0 = esp_timer_get_time();
    esp_err_t err = ESP_OK;
    for (int i = 0; i < 32 && err == ESP_OK; i++) {
        err = sdmmc_read_sectors(s_card, buf, (size_t)i * (chunk / 512), chunk / 512);
    }
    int64_t dt = esp_timer_get_time() - t0;
    free(buf);
    if (err == ESP_OK && dt > 0) {
        ESP_LOGI(TAG, "Raw sequential read: %.2f MB/s", (32.0 * chunk) / (double)dt);
    }
}

esp_err_t p4hal_board_sdcard_mount(void)
{
    s_host = (sdmmc_host_t)SDMMC_HOST_DEFAULT();
    s_host.slot = SDMMC_HOST_SLOT_1;
    s_host.max_freq_khz = SDMMC_FREQ_HIGHSPEED;

#if SOC_SDMMC_IO_POWER_EXTERNAL
    if (CONFIG_P4HAL_SDMMC_LDO_CHAN_ID >= 0) {
        sd_pwr_ctrl_ldo_config_t ldo_config = {
            .ldo_chan_id = CONFIG_P4HAL_SDMMC_LDO_CHAN_ID,
        };
        sd_pwr_ctrl_handle_t pwr = NULL;
        esp_err_t err = sd_pwr_ctrl_new_on_chip_ldo(&ldo_config, &pwr);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "On-chip LDO ch%d init failed: %s", CONFIG_P4HAL_SDMMC_LDO_CHAN_ID, esp_err_to_name(err));
            return err;
        }
        s_host.pwr_ctrl_handle = pwr;
    }
#endif

    s_slot = (sdmmc_slot_config_t)SDMMC_SLOT_CONFIG_DEFAULT();
    s_slot.width = 4;
    s_slot.clk = CONFIG_P4HAL_SDMMC_PIN_CLK;
    s_slot.cmd = CONFIG_P4HAL_SDMMC_PIN_CMD;
    s_slot.d0 = CONFIG_P4HAL_SDMMC_PIN_D0;
    s_slot.d1 = CONFIG_P4HAL_SDMMC_PIN_D1;
    s_slot.d2 = CONFIG_P4HAL_SDMMC_PIN_D2;
    s_slot.d3 = CONFIG_P4HAL_SDMMC_PIN_D3;
    s_slot.flags |= SDMMC_SLOT_FLAG_INTERNAL_PULLUP;

    esp_err_t err = mount_card();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "SD mount failed: %s", esp_err_to_name(err));
        return err;
    }
    sdmmc_card_print_info(stdout, s_card);

    tune_50mhz();
    if (!s_card) {
        return ESP_FAIL;
    }
    quick_benchmark();
    return ESP_OK;
}

int p4hal_board_sdcard_freq_khz(void)
{
    return s_card ? s_freq_khz : 0;
}
