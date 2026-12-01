/* SPDX-License-Identifier: MPL-2.0
 *
 * Host unit tests for the register-level SPU: transfer FIFO/DMA, key on,
 * ADPCM decode through the Gaussian interpolator, ADSR, ENDX, key off.
 */
#include "p4hal.h"
#include "t.h"

#include <string.h>

int main(void) {
    p4hal_spu_reset();

    /* Two ADPCM blocks: block 0 (loop start) and block 1 (loop end+repeat),
     * shift 0, filter 0, every nibble 7 -> sample 7000h. */
    uint8_t blocks[32];
    memset(blocks, 0x77, sizeof(blocks));
    blocks[0] = 0x00; blocks[1] = 0x04;
    blocks[16] = 0x00; blocks[17] = 0x03;

    p4hal_spu_write(0x1A6, 0x1000 >> 3);          /* transfer address */
    CHECK_EQ(p4hal_spu_read(0x1A6), 0x1000 >> 3);
    p4hal_spu_dma_write(blocks, sizeof(blocks));
    CHECK_EQ(p4hal_spu_read(0x1A6), (0x1000 + 32) >> 3);
    CHECK_EQ(p4hal_spu_ram()[0x1000 + 2], 0x77);

    /* FIFO path writes 16 bits at a time */
    p4hal_spu_write(0x1A6, 0x2000 >> 3);
    p4hal_spu_write(0x1A8, 0xBEEF);
    CHECK_EQ(p4hal_spu_ram()[0x2000], 0xEF);
    CHECK_EQ(p4hal_spu_ram()[0x2001], 0xBE);

    /* voice 0 */
    p4hal_spu_write(0x00, 0x3FFF);                /* vol L (fixed) */
    p4hal_spu_write(0x02, 0x3FFF);                /* vol R */
    p4hal_spu_write(0x04, 0x1000);                /* pitch 1.0 */
    p4hal_spu_write(0x06, 0x1000 >> 3);           /* start */
    p4hal_spu_write(0x08, 0x000F);                /* fastest linear attack, SL=15 */
    p4hal_spu_write(0x0A, 0x0000);                /* sustain hold, fast linear release */
    p4hal_spu_write(0x180, 0x3FFF);
    p4hal_spu_write(0x182, 0x3FFF);
    p4hal_spu_write(0x1AA, 0xC000);               /* enable + unmute */
    CHECK_EQ(p4hal_spu_read(0x1AE) & 0x3F, 0);

    p4hal_spu_write(0x188, 0x0001);               /* KON voice 0 */
    CHECK_EQ(p4hal_spu_read(0x19C) & 1, 0);

    int16_t buf[200 * 2];
    p4hal_spu_render(buf, 200);
    CHECK(buf[0] >= 0 && buf[0] < 2000);          /* attack + interpolator ramp */
    CHECK(buf[100 * 2] > 28500 && buf[100 * 2] <= 28672);
    CHECK_EQ(buf[100 * 2], buf[100 * 2 + 1]);
    CHECK_EQ(p4hal_spu_read(0x19C) & 1, 1);       /* ENDX after loop end */
    CHECK(p4hal_spu_read(0x0C) == 0x7FFF);        /* envelope at max */
    CHECK(buf[199 * 2] > 28500);                  /* still looping (repeat) */

    p4hal_spu_write(0x18C, 0x0001);               /* KOFF -> release */
    p4hal_spu_render(buf, 50);
    CHECK_EQ(buf[49 * 2], 0);
    CHECK_EQ(p4hal_spu_read(0x0C), 0);

    /* mute bit silences everything */
    p4hal_spu_write(0x188, 0x0001);
    p4hal_spu_write(0x1AA, 0x8000);
    p4hal_spu_render(buf, 100);
    CHECK_EQ(buf[99 * 2], 0);

    /* CD input: 44.1 kHz constant passes through at CD volume 1.0 */
    p4hal_spu_write(0x18C, 0x0001);
    p4hal_spu_write(0x1AA, 0xC001);               /* + CD audio enable */
    p4hal_spu_write(0x1B0, 0x7FFF);
    p4hal_spu_write(0x1B2, 0x7FFF);
    int16_t cd[256 * 2];
    for (int i = 0; i < 256; i++) { cd[i * 2] = 10000; cd[i * 2 + 1] = -10000; }
    CHECK_EQ(p4hal_spu_cd_push(cd, 256, 44100), 256);
    p4hal_spu_render(buf, 100);
    CHECK(buf[50 * 2] > 9900 && buf[50 * 2] <= 10000);
    CHECK(buf[50 * 2 + 1] < -9900 && buf[50 * 2 + 1] >= -10000);

    /* IRQ address hit raises SPUSTAT.6 */
    p4hal_spu_write(0x1A4, 0x1000 >> 3);
    p4hal_spu_write(0x1AA, 0xC040);
    p4hal_spu_write(0x188, 0x0001);
    p4hal_spu_render(buf, 4);
    CHECK(p4hal_spu_read(0x1AE) & 0x40);
    p4hal_spu_write(0x1AA, 0xC000);               /* ack by clearing enable */
    CHECK_EQ(p4hal_spu_read(0x1AE) & 0x40, 0);

    DONE();
}
