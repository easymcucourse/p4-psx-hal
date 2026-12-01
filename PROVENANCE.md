# p4-psx-hal provenance

Audit date: 2026-12-01. Engineering record, not legal advice.

## Licence

Every source file is MPL-2.0 (`SPDX-License-Identifier: MPL-2.0`, full text
in `LICENSE`). No file carries the "Incompatible With Secondary Licenses"
notice, so under MPL-2.0 section 3.3 the HAL may be combined with
GPL-2.0-or-later works such as hl-psx / PSoXide, while modified HAL files stay
available under MPL-2.0.

## What is **not** in this repository

- No console SDK (PSY-Q) headers, structures or API functions.
- No code from PSY-Z `psyz/include` or `psyz/src/psyq` (unlicensed).
- No code from PSY-Z `decomp/` (decompiled Sony libraries) and nothing that
  includes `libspu_private.h`.
- No BIOS, firmware, game data or console system-area data.

`tools/check-provenance.sh` enforces the first three points on every build
(CMake runs it at configure time when `CONFIG_P4HAL_PROVENANCE_CHECK=y`).

## Origin of each part

| Path | Origin |
|---|---|
| `gpu/p4hal_gpu.c` | Rasteriser from the author's own psyz_p4 ESP32-P4 backend (`psyz/src/platform/esp32p4/psyz_p4_gpu.c`, MPL-2.0). Its polygon/line/rectangle packet decoding descends from PSY-Z `src/platform/soft_raster.inc.c` (MPL-2.0, PSY-Z contributors), credited in the file header. Console-SDK types (`RECT`, `DISPENV`, `u_long`, the `Draw_*` backend interface) were removed; the front end was rewritten as a GP0/GP1 command FIFO from PSX-SPX. Texture windows (GP0 E2h) were added. |
| `gpu/p4hal_dma2d.[ch]`, `gpu/p4hal_pie.[Sh]` | The author's own psyz_p4 ESP32-P4 code (MPL-2.0), renamed. Depends only on ESP-IDF. |
| `gte/p4hal_gte.c` | New. Written from the PSX-SPX GTE chapters (register file, FLAG bits, command formulas, UNR division table formula). PSY-Z `libgte.c` was **not** used: it implements SDK functions on top of SDK types. |
| `spu/p4hal_spu.c` | New. Written from the PSX-SPX SPU chapters (register map, ADPCM, ADSR, sweep, noise, pitch modulation, ENDX, IRQ, CD input). PSY-Z `psyz_spu.c` was **not** used because it is built on `decomp/src/libspu/libspu_private.h`. The Gaussian interpolation table is generated at start-up from a closed-form formula (mathematics, not a copied table). |
| `io/p4hal_cd.c` | New. CUE/BIN/ISO access and XA-ADPCM decoding from the PSX-SPX CDROM chapters. |
| `io/p4hal_mc.c`, `io/p4hal_sys.c` | New. |
| `io/p4hal_display.c`, `p4hal_sdcard.c`, `p4hal_audio.c`, `p4hal_usb_pad.c`, `p4hal_atom_ds4.c`, `p4hal_board.h` | The author's own esp_mgs board support (`components/mgs_board`), renamed and with game-specific naming removed. |

## Hardware references

- nocash, *PSX-SPX: PlayStation Specifications* (GPU, GTE, SPU, CDROM, memory card chapters).
- Espressif ESP-IDF v5.5 documentation (2D-DMA, PPA, MIPI-DSI, SDMMC, I2S, USB host).
