/* SPDX-License-Identifier: MPL-2.0
 *
 * Host unit tests for XA-ADPCM decoding and memory-card images.
 */
#include "p4hal.h"
#include "t.h"

#include <stdio.h>
#include <string.h>

int main(void) {
    static uint8_t sector[2336];
    static int16_t pcm[18 * 8 * 28 * 2];
    int16_t hist[4] = {0};
    int rate = 0;

    /* stereo, 37.8 kHz, 4-bit, all-zero payload -> 2016 silent frames */
    memset(sector, 0, sizeof(sector));
    sector[2] = 0x64;     /* submode: audio + realtime */
    sector[3] = 0x01;     /* coding: stereo */
    int n = p4hal_xa_decode_sector(sector, pcm, 18 * 8 * 28, &rate, hist);
    CHECK_EQ(n, 2016);
    CHECK_EQ(rate, 37800);
    CHECK_EQ(pcm[0], 0);

    /* mono 18.9 kHz: unit 0 nibbles = 1, shift 12 -> sample 1 (filter 0) */
    memset(sector, 0, sizeof(sector));
    sector[3] = 0x04;
    uint8_t* g0 = sector + 8;
    g0[4] = 0x0C;          /* unit 0 header: shift 12, filter 0 */
    for (int j = 0; j < 28; j++) g0[16 + j * 4] = 0x01; /* unit 0 low nibble */
    memset(hist, 0, sizeof(hist));
    n = p4hal_xa_decode_sector(sector, pcm, 18 * 8 * 28, &rate, hist);
    CHECK_EQ(n, 4032);
    CHECK_EQ(rate, 18900);
    CHECK_EQ(pcm[0], 1);
    CHECK_EQ(pcm[1], 1);           /* mono duplicated */
    CHECK_EQ(pcm[28 * 2], 0);      /* unit 1 silent */

    /* memory card: blank image is formatted, frames round-trip */
    const char* path = "test_card.mcd";
    remove(path);
    CHECK_EQ(p4hal_mc_open(0, path), 0);
    uint8_t f[128];
    CHECK_EQ(p4hal_mc_read_frame(0, 0, f), 0);
    CHECK(f[0] == 'M' && f[1] == 'C');
    memset(f, 0x5A, sizeof(f));
    CHECK_EQ(p4hal_mc_write_frame(0, 100, f), 0);
    CHECK_EQ(p4hal_mc_flush(0), 0);
    CHECK_EQ(p4hal_mc_open(0, path), 0);
    memset(f, 0, sizeof(f));
    CHECK_EQ(p4hal_mc_read_frame(0, 100, f), 0);
    CHECK_EQ(f[127], 0x5A);
    remove(path);

    DONE();
}
