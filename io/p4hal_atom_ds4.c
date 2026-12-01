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
 * M5Stack ATOM Matrix (I2C slave 0x42, protocol v2) DualShock 4 input driver
 * for p4-psx-hal on ESP32-P4 (WT9932P4-TINY).
 *
 * Wiring:
 *   ESP32-P4 GPIO11 (SDA) <-> M5 ATOM Matrix G26 (Grove Port A SDA)
 *   ESP32-P4 GPIO12 (SCL) <-> M5 ATOM Matrix G32 (Grove Port A SCL)
 *   GND                   <-> GND (do NOT connect 5V if both boards use USB)
 */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c_master.h"
#include "esp_check.h"
#include "esp_log.h"

#include "p4hal_board.h"

#if CONFIG_P4HAL_ATOM_DS4_ENABLE

static const char *TAG = "p4hal_atom_ds4";

/* ------------------------------------------------------------------------- */
/* ATOM I2C v2 protocol definitions (matching m5_atom_matrix / atom_protocol) */
/* ------------------------------------------------------------------------- */

enum {
    ATOM_PROTOCOL_VERSION   = 2,
    ATOM_REQUEST_SIZE       = 9,
    ATOM_HELLO_SIZE         = 12,
    ATOM_POLL_SIZE          = 28,
    ATOM_RESPONSE_MAX       = 35,
    ATOM_CMD_HELLO          = 0x01,
    ATOM_CMD_POLL           = 0x10,
    ATOM_BUTTON_MASK        = (1u << 18) - 1,
    ATOM_DEBUG_SIM          = 1u << 0,
    ATOM_INPUT_DS           = 0,
    ATOM_FEATURE_INPUT_MODE = 1u << 4,
};

typedef enum {
    ATOM_OK = 0,
    ATOM_BAD_CRC,
    ATOM_BAD_VERSION,
    ATOM_UNKNOWN_CMD,
    ATOM_BAD_PARAM,
    ATOM_NOT_READY,
} atom_status_t;

typedef struct {
    uint8_t seq;
    uint8_t cmd;
    uint32_t param;
} atom_request_t;

typedef struct {
    atom_status_t status;
    uint8_t version;
    uint8_t length;
    const uint8_t *payload;
} atom_response_t;

typedef struct {
    uint32_t boot_id;
    uint32_t ack_id;
    uint32_t local_mask;
    uint8_t seq;
    uint8_t failures;
    bool online;
    bool mismatch;
} atom_client_t;

typedef enum {
    ATOM_CLIENT_RETRY,
    ATOM_CLIENT_OFFLINE,
    ATOM_CLIENT_MISMATCH,
    ATOM_CLIENT_HELLO,
    ATOM_CLIENT_POLL,
    ATOM_CLIENT_RESTART,
} atom_client_result_t;

/* PSX Digital Pad bits (byte-swapped PlayStation pad order) */
#define PSX_PAD_LEFT     0x8000u
#define PSX_PAD_DOWN     0x4000u
#define PSX_PAD_RIGHT    0x2000u
#define PSX_PAD_UP       0x1000u
#define PSX_PAD_START    0x0800u
#define PSX_PAD_R3       0x0400u
#define PSX_PAD_L3       0x0200u
#define PSX_PAD_SELECT   0x0100u
#define PSX_PAD_SQUARE   0x0080u
#define PSX_PAD_CROSS    0x0040u
#define PSX_PAD_CIRCLE   0x0020u
#define PSX_PAD_TRIANGLE 0x0010u
#define PSX_PAD_R1       0x0008u
#define PSX_PAD_L1       0x0004u
#define PSX_PAD_R2       0x0002u
#define PSX_PAD_L2       0x0001u

/* DS4 canonical button bits (matching m5_atom_matrix/main/ds4_report.c) */
#define DS4_BIT_SHARE    (1u << 0)
#define DS4_BIT_L3       (1u << 1)
#define DS4_BIT_R3       (1u << 2)
#define DS4_BIT_OPTIONS  (1u << 3)
#define DS4_BIT_UP       (1u << 4)
#define DS4_BIT_RIGHT    (1u << 5)
#define DS4_BIT_DOWN     (1u << 6)
#define DS4_BIT_LEFT     (1u << 7)
#define DS4_BIT_L2       (1u << 8)
#define DS4_BIT_R2       (1u << 9)
#define DS4_BIT_L1       (1u << 10)
#define DS4_BIT_R1       (1u << 11)
#define DS4_BIT_TRIANGLE (1u << 12)
#define DS4_BIT_CIRCLE   (1u << 13)
#define DS4_BIT_CROSS    (1u << 14)
#define DS4_BIT_SQUARE   (1u << 15)
#define DS4_BIT_PS       (1u << 16)
#define DS4_BIT_TOUCHPAD (1u << 17)

#define ATOM_REPLY_DELAY_MS    15
#define ATOM_XFER_TIMEOUT_MS   100
#define ATOM_MAX_FAILURES      8
#define DS4_TRIGGER_THRESHOLD  64

static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static uint16_t s_live_mask;
static uint16_t s_tap_latch;
static uint8_t s_tap_hold_frames;
static p4hal_atom_ds4_status_t s_status = { .battery = 255 };

static i2c_master_bus_handle_t s_i2c_bus;
static i2c_master_dev_handle_t s_i2c_dev;
static bool s_started;

/* ------------------------------------------------------------------------- */
/* Protocol helpers                                                          */
/* ------------------------------------------------------------------------- */

static uint8_t atom_crc8(const uint8_t *bytes, size_t length)
{
    uint8_t crc = 0;
    for (size_t i = 0; i < length; ++i) {
        crc ^= bytes[i];
        for (unsigned bit = 0; bit < 8; ++bit) {
            crc = (uint8_t)((crc << 1) ^ ((crc & 0x80u) ? 0x07u : 0x00u));
        }
    }
    return crc;
}

static uint32_t atom_read_le(const uint8_t *bytes, unsigned width)
{
    uint32_t value = 0;
    for (unsigned i = 0; i < width && i < 4; ++i) {
        value |= (uint32_t)bytes[i] << (8u * i);
    }
    return value;
}

static void atom_write_le(uint8_t *bytes, uint32_t value, unsigned width)
{
    for (unsigned i = 0; i < width && i < 4; ++i) {
        bytes[i] = (uint8_t)(value >> (8u * i));
    }
}

static void atom_encode_request(uint8_t out[ATOM_REQUEST_SIZE], atom_request_t req)
{
    out[0] = 0xa5;
    out[1] = ATOM_PROTOCOL_VERSION;
    out[2] = req.seq;
    out[3] = req.cmd;
    atom_write_le(out + 4, req.param, 4);
    out[8] = atom_crc8(out, 8);
}

static bool atom_decode_response(const uint8_t *bytes, size_t size, atom_request_t req,
                                 uint8_t success_length, atom_response_t *resp)
{
    if (!bytes || !resp || size < 7 || bytes[0] != 0x5a ||
        bytes[2] != req.seq || bytes[3] != req.cmd || bytes[4] > ATOM_NOT_READY) {
        return false;
    }
    uint8_t length = bytes[5];
    if (length > ATOM_POLL_SIZE || size < (size_t)length + 7 ||
        (bytes[4] == ATOM_OK ? length != success_length : length != 0) ||
        atom_crc8(bytes, 6 + length) != bytes[6 + length]) {
        return false;
    }
    *resp = (atom_response_t){
        .status = (atom_status_t)bytes[4],
        .version = bytes[1],
        .length = length,
        .payload = bytes + 6,
    };
    return true;
}

static atom_request_t atom_client_request(const atom_client_t *c)
{
    return (atom_request_t){
        .seq = c->seq,
        .cmd = c->online ? ATOM_CMD_POLL : ATOM_CMD_HELLO,
        .param = c->online ? c->ack_id : (0x0202u | ((uint32_t)ATOM_INPUT_DS << 16)),
    };
}

static atom_client_result_t atom_client_failure(atom_client_t *c)
{
    uint8_t limit = c->online ? ATOM_MAX_FAILURES : 3;
    if (c->failures < limit) {
        ++c->failures;
    }
    if (c->failures < limit) {
        return ATOM_CLIENT_RETRY;
    }
    bool hello = !c->online;
    c->online = false;
    c->ack_id = 0;
    c->failures = 0;
    c->mismatch = hello;
    return hello ? ATOM_CLIENT_MISMATCH : ATOM_CLIENT_OFFLINE;
}

static atom_client_result_t atom_client_response(atom_client_t *c, const uint8_t *bytes,
                                                 size_t size, const uint8_t **payload)
{
    if (payload) {
        *payload = NULL;
    }
    atom_request_t req = atom_client_request(c);
    atom_response_t resp;
    if (!atom_decode_response(bytes, size, req,
                              c->online ? ATOM_POLL_SIZE : ATOM_HELLO_SIZE, &resp)) {
        return atom_client_failure(c);
    }
    if (resp.version != ATOM_PROTOCOL_VERSION || resp.status == ATOM_BAD_VERSION) {
        c->online = false;
        c->mismatch = true;
        c->ack_id = 0;
        return ATOM_CLIENT_MISMATCH;
    }
    if (resp.status != ATOM_OK) {
        return atom_client_failure(c);
    }

    const uint8_t *p = resp.payload;
    uint32_t boot = atom_read_le(p, 4);
    if (!boot) {
        return atom_client_failure(c);
    }

    if (!c->online) {
        uint32_t mask = atom_read_le(p + 8, 3);
        if (p[11] || !p[7] || !(p[6] & ATOM_FEATURE_INPUT_MODE) || !(p[6] & 8) ||
            (mask & ~ATOM_BUTTON_MASK)) {
            return atom_client_failure(c);
        }
        c->boot_id = boot;
        c->local_mask = mask;
        c->ack_id = 0;
        c->online = true;
        c->failures = 0;
        c->mismatch = false;
        ++c->seq;
        return ATOM_CLIENT_HELLO;
    }

    if (boot != c->boot_id) {
        c->online = false;
        c->ack_id = 0;
        c->failures = 0;
        ++c->seq;
        return ATOM_CLIENT_RESTART;
    }

    uint32_t buttons = atom_read_le(p + 11, 3);
    uint32_t event_buttons = atom_read_le(p + 23, 3);
    bool valid = (p[18] & 1) != 0;
    if (p[4] > 3 || p[5] > 3 || (p[6] & ~1u) || (p[7] & ~15u) ||
        (p[18] & ~3u) || (!valid && (p[18] || atom_read_le(p + 19, 4) || event_buttons || p[26])) ||
        (valid && !atom_read_le(p + 19, 4)) ||
        ((buttons | event_buttons) & (~ATOM_BUTTON_MASK | c->local_mask)) ||
        (p[8] > 10 && p[8] != 255) ||
        (p[4] != 3 && (p[8] != 255 || buttons || atom_read_le(p + 14, 4)))) {
        return atom_client_failure(c);
    }

    c->failures = 0;
    c->mismatch = false;
    ++c->seq;
    if (payload) {
        *payload = p;
    }
    return ATOM_CLIENT_POLL;
}

static uint16_t ds4_to_psx_mask(uint32_t buttons, uint8_t l2_analog, uint8_t r2_analog)
{
    uint16_t mask = 0;
    if (buttons & DS4_BIT_UP)       mask |= PSX_PAD_UP;
    if (buttons & DS4_BIT_DOWN)     mask |= PSX_PAD_DOWN;
    if (buttons & DS4_BIT_LEFT)     mask |= PSX_PAD_LEFT;
    if (buttons & DS4_BIT_RIGHT)    mask |= PSX_PAD_RIGHT;
    if (buttons & DS4_BIT_CIRCLE)   mask |= PSX_PAD_CIRCLE;
    if (buttons & DS4_BIT_CROSS)    mask |= PSX_PAD_CROSS;
    if (buttons & DS4_BIT_TRIANGLE) mask |= PSX_PAD_TRIANGLE;
    if (buttons & DS4_BIT_SQUARE)   mask |= PSX_PAD_SQUARE;
    if (buttons & DS4_BIT_L1)       mask |= PSX_PAD_L1;
    if (buttons & DS4_BIT_R1)       mask |= PSX_PAD_R1;
    if ((buttons & DS4_BIT_L2) || l2_analog >= DS4_TRIGGER_THRESHOLD) {
        mask |= PSX_PAD_L2;
    }
    if ((buttons & DS4_BIT_R2) || r2_analog >= DS4_TRIGGER_THRESHOLD) {
        mask |= PSX_PAD_R2;
    }
    if (buttons & DS4_BIT_OPTIONS)  mask |= PSX_PAD_START;
    if (buttons & (DS4_BIT_SHARE | DS4_BIT_TOUCHPAD)) {
        mask |= PSX_PAD_SELECT;
    }
    if (buttons & DS4_BIT_L3)       mask |= PSX_PAD_L3;
    if (buttons & DS4_BIT_R3)       mask |= PSX_PAD_R3;
    return mask;
}

static void clear_pad_state(bool atom_online)
{
    portENTER_CRITICAL(&s_lock);
    s_live_mask = 0;
    s_tap_latch = 0;
    s_tap_hold_frames = 0;
    s_status.atom_online = atom_online;
    s_status.ds4_connected = false;
    s_status.link_state = 0;
    s_status.battery = 255;
    portEXIT_CRITICAL(&s_lock);
}

static void publish_pad_state(bool atom_online, bool ds4_connected, uint8_t link_state,
                              uint8_t battery, uint16_t live_mask, uint16_t tap_mask)
{
    portENTER_CRITICAL(&s_lock);
    s_live_mask = live_mask;
    if (tap_mask) {
        s_tap_latch |= tap_mask;
        if (s_tap_hold_frames < 2) {
            s_tap_hold_frames = 2;
        }
    }
    s_status.atom_online = atom_online;
    s_status.ds4_connected = ds4_connected;
    s_status.link_state = link_state;
    s_status.battery = battery;
    portEXIT_CRITICAL(&s_lock);
}

/* ------------------------------------------------------------------------- */
/* Polling task (Core 1)                                                     */
/* ------------------------------------------------------------------------- */

static uint32_t now_ms(void)
{
    return (uint32_t)((uint64_t)xTaskGetTickCount() * portTICK_PERIOD_MS);
}

static void atom_ds4_task(void *arg)
{
    (void)arg;
    atom_client_t client = {0};
    bool discard_cached = true;
    bool prev_ds4_connected = false;
    uint8_t last_source_tag = 0;
    uint32_t prev_event_buttons = 0;
    uint32_t last_buttons = 0;
    uint32_t last_diag_ms = 0;

    for (;;) {
        TickType_t cycle = xTaskGetTickCount();

        if (!client.online) {
            if (i2c_master_probe(s_i2c_bus, CONFIG_P4HAL_ATOM_I2C_ADDR, ATOM_XFER_TIMEOUT_MS) != ESP_OK) {
                clear_pad_state(false);
                if (now_ms() - last_diag_ms >= 5000) {
                    last_diag_ms = now_ms();
                    ESP_LOGW(TAG, "Waiting for M5 ATOM Matrix at I2C 0x%02x (SDA=GPIO%d, SCL=GPIO%d)",
                             CONFIG_P4HAL_ATOM_I2C_ADDR, CONFIG_P4HAL_ATOM_I2C_SDA_GPIO,
                             CONFIG_P4HAL_ATOM_I2C_SCL_GPIO);
                }
                vTaskDelay(pdMS_TO_TICKS(client.mismatch ? 5000 : 1000));
                continue;
            }
        }

        atom_request_t req = atom_client_request(&client);
        uint8_t cmd[ATOM_REQUEST_SIZE];
        uint8_t reply[ATOM_RESPONSE_MAX] = {0};
        atom_encode_request(cmd, req);
        size_t reply_size = 7 + (client.online ? ATOM_POLL_SIZE : ATOM_HELLO_SIZE);

        esp_err_t err = i2c_master_transmit(s_i2c_dev, cmd, sizeof(cmd), ATOM_XFER_TIMEOUT_MS);
        if (err == ESP_OK) {
            vTaskDelay(pdMS_TO_TICKS(ATOM_REPLY_DELAY_MS));
            err = i2c_master_receive(s_i2c_dev, reply, reply_size, ATOM_XFER_TIMEOUT_MS);
        }

        const uint8_t *p = NULL;
        atom_client_result_t result = (err == ESP_OK)
            ? atom_client_response(&client, reply, reply_size, &p)
            : atom_client_failure(&client);

        if (result == ATOM_CLIENT_RETRY) {
            if (now_ms() - last_diag_ms >= 2000) {
                last_diag_ms = now_ms();
                uint8_t limit = client.online ? ATOM_MAX_FAILURES : 3;
                if (err != ESP_OK) {
                    ESP_LOGD(TAG, "I2C retry (%u/%u) seq=%u err=%s",
                             client.failures, limit, client.seq, esp_err_to_name(err));
                } else {
                    size_t frame_len = (size_t)reply[5] + 7;
                    uint8_t got_crc = (frame_len <= reply_size) ? reply[frame_len - 1] : 0;
                    uint8_t exp_crc = (frame_len <= reply_size) ? atom_crc8(reply, frame_len - 1) : 0;
                    ESP_LOGD(TAG, "Reply retry (%u/%u) head=0x%02x v=%u seq=%u/%u cmd=0x%02x status=%u len=%u crc=%02x/%02x",
                             client.failures, limit, reply[0], reply[1], reply[2], req.seq,
                             reply[3], reply[4], reply[5], got_crc, exp_crc);
                }
            }
        } else if (result == ATOM_CLIENT_OFFLINE || result == ATOM_CLIENT_MISMATCH ||
                   result == ATOM_CLIENT_RESTART) {
            clear_pad_state(false);
            discard_cached = true;
            prev_ds4_connected = false;
            prev_event_buttons = 0;
            last_buttons = 0;
            ESP_LOGW(TAG, "%s",
                     result == ATOM_CLIENT_RESTART ? "ATOM restarted; re-handshaking" :
                     client.mismatch ? "ATOM protocol mismatch / HELLO failed" :
                                       "ATOM I2C link lost");
            if (err != ESP_OK) {
                i2c_master_bus_reset(s_i2c_bus);
            }
            if (result != ATOM_CLIENT_RESTART) {
                vTaskDelay(pdMS_TO_TICKS(client.mismatch ? 5000 : 250));
                continue;
            }
        } else if (result == ATOM_CLIENT_HELLO) {
            clear_pad_state(true);
            discard_cached = true;
            prev_ds4_connected = false;
            prev_event_buttons = 0;
            last_buttons = 0;
            ESP_LOGI(TAG, "M5 ATOM Matrix v2 online (boot_id=%lu, local_mask=0x%06lx)",
                     (unsigned long)client.boot_id, (unsigned long)client.local_mask);
        } else if (result == ATOM_CLIENT_POLL && p) {
            if (p[27] != last_source_tag) {
                last_source_tag = p[27];
                discard_cached = true;
                prev_event_buttons = 0;
                last_buttons = 0;
                clear_pad_state(true);
            }

            uint8_t link_state = p[4];
            uint8_t battery = p[8];
            bool ds4_online = (link_state == 3);
            uint32_t buttons = ds4_online ? atom_read_le(p + 11, 3) : 0;
            uint8_t l2_val = ds4_online ? p[16] : 0;
            uint8_t r2_val = ds4_online ? p[17] : 0;
            uint16_t tap_mask = 0;

            bool evt_valid = (p[18] & 1u) != 0;
            if (evt_valid) {
                uint32_t evt_id = atom_read_le(p + 19, 4);
                if (evt_id != client.ack_id) {
                    uint32_t evt_buttons = atom_read_le(p + 23, 3);
                    if (ds4_online && !discard_cached) {
                        uint32_t rising = evt_buttons & ~prev_event_buttons;
                        if (rising) {
                            tap_mask = ds4_to_psx_mask(rising, 0, 0);
                        }
                    }
                    prev_event_buttons = evt_buttons;
                    client.ack_id = evt_id;
                }
            }
            if (ds4_online && discard_cached && !evt_valid) {
                discard_cached = false;
                prev_event_buttons = buttons;
            }

            if (ds4_online != prev_ds4_connected) {
                prev_ds4_connected = ds4_online;
                if (ds4_online) {
                    ESP_LOGI(TAG, "DualShock 4 connected via ATOM Matrix (battery=%u)", battery);
                } else {
                    ESP_LOGI(TAG, "DualShock 4 disconnected (link_state=%u)", link_state);
                }
            }

            if (ds4_online && buttons != last_buttons) {
                ESP_LOGD(TAG, "DS4 buttons=0x%05lx L2=%u R2=%u",
                         (unsigned long)buttons, l2_val, r2_val);
                last_buttons = buttons;
            }

            uint16_t live_mask = ds4_online ? ds4_to_psx_mask(buttons, l2_val, r2_val) : 0;
            publish_pad_state(true, ds4_online, link_state, battery, live_mask, tap_mask);
        }

        TickType_t elapsed = xTaskGetTickCount() - cycle;
        TickType_t period = pdMS_TO_TICKS(CONFIG_P4HAL_ATOM_POLL_PERIOD_MS);
        if (elapsed < period) {
            vTaskDelay(period - elapsed);
        }
    }
}

/* ------------------------------------------------------------------------- */
/* Public API                                                                */
/* ------------------------------------------------------------------------- */

esp_err_t p4hal_atom_ds4_init(void)
{
    if (s_started) {
        return ESP_OK;
    }

    const i2c_master_bus_config_t bus_cfg = {
        .i2c_port = CONFIG_P4HAL_ATOM_I2C_PORT,
        .sda_io_num = CONFIG_P4HAL_ATOM_I2C_SDA_GPIO,
        .scl_io_num = CONFIG_P4HAL_ATOM_I2C_SCL_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    esp_err_t err = i2c_new_master_bus(&bus_cfg, &s_i2c_bus);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "i2c_new_master_bus failed: %s", esp_err_to_name(err));
        return err;
    }

    const i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = CONFIG_P4HAL_ATOM_I2C_ADDR,
        .scl_speed_hz = CONFIG_P4HAL_ATOM_I2C_FREQ_HZ,
        .scl_wait_us = 20000,
    };
    err = i2c_master_bus_add_device(s_i2c_bus, &dev_cfg, &s_i2c_dev);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "i2c_master_bus_add_device failed: %s", esp_err_to_name(err));
        i2c_del_master_bus(s_i2c_bus);
        s_i2c_bus = NULL;
        return err;
    }

    /* Silence per-transfer NACK spam from esp_driver_i2c; p4hal_atom_ds4 handles
     * retries and logs link transitions cleanly. */
    esp_log_level_set("i2c.master", ESP_LOG_NONE);

    if (xTaskCreatePinnedToCore(atom_ds4_task, "atom_ds4", 4096, NULL, 4, NULL, 1) != pdPASS) {
        i2c_master_bus_rm_device(s_i2c_dev);
        i2c_del_master_bus(s_i2c_bus);
        s_i2c_dev = NULL;
        s_i2c_bus = NULL;
        return ESP_ERR_NO_MEM;
    }

    s_started = true;
    ESP_LOGI(TAG, "ATOM DS4 I2C master ready (port=%d SDA=GPIO%d SCL=GPIO%d addr=0x%02x %d Hz)",
             CONFIG_P4HAL_ATOM_I2C_PORT, CONFIG_P4HAL_ATOM_I2C_SDA_GPIO,
             CONFIG_P4HAL_ATOM_I2C_SCL_GPIO, CONFIG_P4HAL_ATOM_I2C_ADDR,
             CONFIG_P4HAL_ATOM_I2C_FREQ_HZ);
    return ESP_OK;
}

uint16_t p4hal_atom_ds4_get_pad_mask(void)
{
    uint16_t mask;
    portENTER_CRITICAL(&s_lock);
    mask = (uint16_t)(s_live_mask | s_tap_latch);
    portEXIT_CRITICAL(&s_lock);
    return mask;
}

void p4hal_atom_ds4_pad_consumed(void)
{
    portENTER_CRITICAL(&s_lock);
    if (s_tap_hold_frames > 0) {
        --s_tap_hold_frames;
        if (s_tap_hold_frames == 0) {
            s_tap_latch = 0;
        }
    }
    portEXIT_CRITICAL(&s_lock);
}

void p4hal_atom_ds4_get_status(p4hal_atom_ds4_status_t *out)
{
    if (!out) {
        return;
    }
    portENTER_CRITICAL(&s_lock);
    *out = s_status;
    portEXIT_CRITICAL(&s_lock);
}

#else /* !CONFIG_P4HAL_ATOM_DS4_ENABLE */

esp_err_t p4hal_atom_ds4_init(void) { return ESP_OK; }
uint16_t p4hal_atom_ds4_get_pad_mask(void) { return 0; }
void p4hal_atom_ds4_pad_consumed(void) {}
void p4hal_atom_ds4_get_status(p4hal_atom_ds4_status_t *out)
{
    if (out) {
        *out = (p4hal_atom_ds4_status_t){ .battery = 255 };
    }
}

#endif /* CONFIG_P4HAL_ATOM_DS4_ENABLE */
