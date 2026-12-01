# p4-psx-hal

PlayStation-compatible hardware layer for the ESP32-P4, licensed MPL-2.0.

It exposes the console's documented hardware interfaces — GP0/GP1 command
words, COP2 registers and commands, the SPU register block, CD sectors — as a
plain C API (`include/p4hal.h`), so very different front ends can share it:

- **PSY-Z (MPL)**: a thin `platform/esp32p4/` adapter turns SDK structures into
  GP0 words and `p4hal_*` calls (MGS, Net Yaroze titles, …).
- **PSoXide / hl-psx (GPL)**: the SDK crates gain a `target_arch = "riscv32"`
  backend that calls `p4hal_*` through Rust FFI. MPL-2.0 §3.3 allows combining.

The HAL contains no console-SDK headers, SDK-derived code or decompiled library
code. `tools/check-provenance.sh` enforces that; see [PROVENANCE.md](PROVENANCE.md).

## Layout

| Dir | Contents |
|---|---|
| `include/` | `p4hal.h` public API, `p4hal_port.h` portability shims |
| `gpu/` | GP0 FIFO + dual-core stripe rasteriser, 2D-DMA VRAM ops and texture band cache, PIE SIMD kernels |
| `gte/` | Register-level COP2 (RTPS/RTPT/NCLIP/MVMVA/NC*/CC/CDP/DPC*/INTPL/SQR/AVSZ*/GPF/GPL/OP) with exact UNR division |
| `spu/` | 24-voice SPU: ADPCM, Gaussian interpolation, ADSR, volume sweeps, noise, pitch modulation, ENDX, IRQ, CD input |
| `io/` | CUE/BIN/ISO reader + XA streaming, memory-card images, MIPI-DSI + PPA display, SDMMC, I2S, USB HID and ATOM DS4 pads, vblank timebase |
| `tools/` | `check-provenance.sh` |
| `tests/host/` | Desktop unit tests for GPU, GTE, SPU, XA, memory card |

## Use from ESP-IDF

```cmake
# project CMakeLists.txt
set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/../p4-psx-hal")
```

```c
#include "p4hal.h"
p4hal_init(NULL);                         /* display, SD, audio, pads, vblank */
p4hal_cd_open("/sdcard/HLPSX/hl-psx.cue");
p4hal_gpu_gp0_block(words, n);            /* draw */
p4hal_gpu_present();                      /* show GP1(05h) display area */
```

Options live under `menuconfig → p4-psx-hal` (PIE, dual-core raster, hot
framebuffer, 2D-DMA texture cache, board pins).

## Host tests

```sh
cmake -S . -B build-host        # add -G "MinGW Makefiles" on Windows
cmake --build build-host
ctest --test-dir build-host
```

## Known gaps

- SPU reverb is stored but not rendered; voice 1/3 and CD capture buffers are not written.
- GP0 E6h mask bit is reported in GPUSTAT but not applied when drawing; dithering is ignored.
- 8-bit XA audio is not decoded.
- The Gaussian table is formula-generated; it may differ from the hardware ROM by ±1 LSB on small taps.
