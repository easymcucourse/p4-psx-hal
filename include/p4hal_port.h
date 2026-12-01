/* SPDX-License-Identifier: MPL-2.0
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 *
 * Copyright (c) 2026 atkio and p4-psx-hal contributors.
 */
/*
 * Internal portability shims so the portable cores (GPU rasteriser, GTE,
 * SPU, XA decoder) also build on a desktop compiler for unit tests.
 */
#pragma once

#if defined(ESP_PLATFORM)
#include "sdkconfig.h"
#include "esp_attr.h"
#define P4HAL_IRAM IRAM_ATTR
#define P4HAL_DRAM DRAM_ATTR
#define P4HAL_XRAM_BSS EXT_RAM_BSS_ATTR
#else
#define P4HAL_IRAM
#define P4HAL_DRAM
#define P4HAL_XRAM_BSS
#ifndef IRAM_ATTR
#define IRAM_ATTR
#endif
#ifndef DRAM_ATTR
#define DRAM_ATTR
#endif
#ifndef EXT_RAM_BSS_ATTR
#define EXT_RAM_BSS_ATTR
#endif
#endif

#if defined(ESP_PLATFORM) && defined(CONFIG_IDF_TARGET_ESP32P4)
#define P4HAL_TARGET_P4 1
#else
#define P4HAL_TARGET_P4 0
#endif

/* Lock used to serialise SPU register writes against the render task. */
void p4hal_spu_lock(void);
void p4hal_spu_unlock(void);
