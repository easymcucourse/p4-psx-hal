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
 * USB 2.0 HS OTG host HID keyboard -> PSX Digital Pad bitmask for WT9932P4-TINY.
 *
 * Full-speed USB pins (GPIO26/27) are used by LCD backlight/reset on this board,
 * so the USB keyboard (or USB Hub) connects to the USB 2.0 HS OTG port.
 */
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "esp_intr_alloc.h"
#include "esp_log.h"
#include "usb/hid_host.h"
#include "usb/hid_usage_keyboard.h"
#include "usb/usb_host.h"

#include "p4hal_board.h"

static const char *TAG = "p4hal_usb_pad";

#define IFACE_MAX 4

/* PSX Digital Pad bits (byte-swapped PlayStation pad order) */
#define PSX_PAD_LEFT     0x8000u
#define PSX_PAD_DOWN     0x4000u
#define PSX_PAD_RIGHT    0x2000u
#define PSX_PAD_UP       0x1000u
#define PSX_PAD_START    0x0800u
#define PSX_PAD_SELECT   0x0100u
#define PSX_PAD_SQUARE   0x0080u
#define PSX_PAD_CROSS    0x0040u
#define PSX_PAD_CIRCLE   0x0020u
#define PSX_PAD_TRIANGLE 0x0010u
#define PSX_PAD_R1       0x0008u
#define PSX_PAD_L1       0x0004u
#define PSX_PAD_R2       0x0002u
#define PSX_PAD_L2       0x0001u

typedef struct {
    hid_host_device_handle_t handle;
    hid_host_driver_event_t event;
    void *arg;
} usb_app_event_t;

static QueueHandle_t s_app_queue;
static hid_host_device_handle_t s_ifaces[IFACE_MAX];
static volatile uint16_t s_usb_pad_mask;

static uint16_t hid_key_to_psx(uint8_t key)
{
    switch (key) {
    case HID_KEY_W:
    case HID_KEY_UP:
        return PSX_PAD_UP;
    case HID_KEY_S:
    case HID_KEY_DOWN:
        return PSX_PAD_DOWN;
    case HID_KEY_A:
    case HID_KEY_LEFT:
        return PSX_PAD_LEFT;
    case HID_KEY_D:
    case HID_KEY_RIGHT:
        return PSX_PAD_RIGHT;
    case HID_KEY_E:
    case HID_KEY_J:
        return PSX_PAD_CIRCLE;    /* Confirm / Punch / Action */
    case HID_KEY_X:
    case HID_KEY_K:
        return PSX_PAD_CROSS;     /* Cancel / Crouch / Crawl */
    case HID_KEY_Q:
    case HID_KEY_U:
        return PSX_PAD_TRIANGLE;  /* First-person view */
    case HID_KEY_Z:
    case HID_KEY_I:
        return PSX_PAD_SQUARE;    /* Weapon / Fire / Grab */
    case HID_KEY_1:
        return PSX_PAD_L1;
    case HID_KEY_2:
        return PSX_PAD_R1;
    case HID_KEY_3:
    case HID_KEY_C:
        return PSX_PAD_L2;        /* Equipment menu */
    case HID_KEY_4:
    case HID_KEY_V:
        return PSX_PAD_R2;        /* Weapon menu */
    case HID_KEY_ENTER:
    case HID_KEY_KEYPAD_ENTER:
        return PSX_PAD_START;     /* Pause */
    case HID_KEY_SPACE:
    case HID_KEY_TAB:
        return PSX_PAD_SELECT;    /* Codec */
    default:
        return 0;
    }
}

static void keyboard_report(const uint8_t *data, size_t len)
{
    if (len < sizeof(hid_keyboard_input_report_boot_t)) {
        return;
    }
    const hid_keyboard_input_report_boot_t *r = (const hid_keyboard_input_report_boot_t *)data;
    uint16_t mask = 0;

    if (r->modifier.left_shift) {
        mask |= PSX_PAD_L1;
    }
    if (r->modifier.right_shift) {
        mask |= PSX_PAD_R1;
    }
    for (int i = 0; i < HID_KEYBOARD_KEY_MAX; i++) {
        uint8_t k = r->key[i];
        if (k > HID_KEY_ERROR_UNDEFINED) {
            mask |= hid_key_to_psx(k);
        }
    }
    s_usb_pad_mask = mask;
}

uint16_t p4hal_usb_pad_get_pad_mask(void)
{
    return s_usb_pad_mask;
}

static void iface_cb(hid_host_device_handle_t dev, const hid_host_interface_event_t event, void *arg)
{
    uint8_t data[64];
    size_t len = 0;
    hid_host_dev_params_t params;

    if (hid_host_device_get_params(dev, &params) != ESP_OK) {
        return;
    }
    switch (event) {
    case HID_HOST_INTERFACE_EVENT_INPUT_REPORT:
        if (hid_host_device_get_raw_input_report_data(dev, data, sizeof(data), &len) != ESP_OK) {
            return;
        }
        if (params.sub_class == HID_SUBCLASS_BOOT_INTERFACE && params.proto == HID_PROTOCOL_KEYBOARD) {
            keyboard_report(data, len);
        }
        break;
    case HID_HOST_INTERFACE_EVENT_DISCONNECTED:
        ESP_LOGI(TAG, "HID disconnected (addr=%u iface=%u proto=%d)", params.addr, params.iface_num, params.proto);
        s_usb_pad_mask = 0;
        for (int i = 0; i < IFACE_MAX; i++) {
            if (s_ifaces[i] == dev) {
                s_ifaces[i] = NULL;
            }
        }
        hid_host_device_close(dev);
        break;
    case HID_HOST_INTERFACE_EVENT_TRANSFER_ERROR:
        ESP_LOGW(TAG, "HID transfer error (proto=%d)", params.proto);
        break;
    default:
        break;
    }
}

static void device_connected(hid_host_device_handle_t dev)
{
    hid_host_dev_params_t params;
    if (hid_host_device_get_params(dev, &params) != ESP_OK) {
        return;
    }
    ESP_LOGI(TAG, "HID connected (addr=%u iface=%u proto=%d subclass=%d)",
             params.addr, params.iface_num, params.proto, params.sub_class);
    if (params.proto != HID_PROTOCOL_KEYBOARD) {
        return;
    }

    int slot = -1;
    for (int i = 0; i < IFACE_MAX; i++) {
        if (!s_ifaces[i]) {
            slot = i;
            break;
        }
    }
    if (slot < 0) {
        return;
    }

    const hid_host_device_config_t cfg = {
        .callback = iface_cb,
        .callback_arg = NULL,
    };
    if (hid_host_device_open(dev, &cfg) != ESP_OK) {
        return;
    }
    if (params.sub_class == HID_SUBCLASS_BOOT_INTERFACE) {
        hid_class_request_set_protocol(dev, HID_REPORT_PROTOCOL_BOOT);
        hid_class_request_set_idle(dev, 0, 0);
    }
    if (hid_host_device_start(dev) != ESP_OK) {
        hid_host_device_close(dev);
        return;
    }
    s_ifaces[slot] = dev;
}

static void driver_cb(hid_host_device_handle_t dev, const hid_host_driver_event_t event, void *arg)
{
    usb_app_event_t evt = {.handle = dev, .event = event, .arg = arg};
    xQueueSend(s_app_queue, &evt, 0);
}

static void usb_lib_task(void *arg)
{
    for (;;) {
        uint32_t flags = 0;
        usb_host_lib_handle_events(portMAX_DELAY, &flags);
        if (flags & USB_HOST_LIB_EVENT_FLAGS_NO_CLIENTS) {
            usb_host_device_free_all();
        }
    }
}

static void usb_app_task(void *arg)
{
    usb_app_event_t evt;
    for (;;) {
        if (xQueueReceive(s_app_queue, &evt, portMAX_DELAY) && evt.event == HID_HOST_DRIVER_EVENT_CONNECTED) {
            device_connected(evt.handle);
        }
    }
}

esp_err_t p4hal_usb_pad_init(void)
{
    s_app_queue = xQueueCreate(16, sizeof(usb_app_event_t));
    if (!s_app_queue) {
        return ESP_ERR_NO_MEM;
    }

    const usb_host_config_t host_config = {
        .skip_phy_setup = false,
        .intr_flags = ESP_INTR_FLAG_LEVEL1,
        .peripheral_map = BIT0, /* USB 2.0 HS OTG */
    };
    esp_err_t err = usb_host_install(&host_config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "usb_host_install: %s", esp_err_to_name(err));
        return err;
    }
    xTaskCreatePinnedToCore(usb_lib_task, "usb_lib", 4096, NULL, 5, NULL, 1);

    const hid_host_driver_config_t hid_cfg = {
        .create_background_task = true,
        .task_priority = 5,
        .stack_size = 4096,
        .core_id = 1,
        .callback = driver_cb,
        .callback_arg = NULL,
    };
    err = hid_host_install(&hid_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "hid_host_install: %s", esp_err_to_name(err));
        return err;
    }
    xTaskCreatePinnedToCore(usb_app_task, "usb_hid_app", 4096, NULL, 4, NULL, 1);
    ESP_LOGI(TAG, "USB HS host ready for HID keyboard");
    return ESP_OK;
}
