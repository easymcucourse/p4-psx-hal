/* SPDX-License-Identifier: MPL-2.0
 *
 * Host unit tests for the GP0/GP1 software GPU.
 */
#include "p4hal.h"
#include "t.h"

#include <stdint.h>
#include <string.h>

static uint16_t px(int x, int y) { return p4hal_gpu_vram()[y * P4HAL_VRAM_W + x]; }

int main(void) {
    p4hal_gpu_gp1(0x00000000);                     /* reset */
    p4hal_gpu_gp0(0xE3000000);                     /* draw area 0,0 .. */
    p4hal_gpu_gp0(0xE4000000 | (511u << 10) | 1023u);
    p4hal_gpu_gp0(0xE5000000);                     /* offset 0,0 */

    /* GP0(02h) fill: red, x rounded to 16 */
    uint32_t fill[3] = {0x020000FF, (0u << 16) | 3u, (4u << 16) | 16u};
    p4hal_gpu_gp0_block(fill, 3);
    CHECK_EQ(px(0, 0), 0x001F);
    CHECK_EQ(px(15, 3), 0x001F);
    CHECK_EQ(px(16, 0), 0x0000);

    /* flat triangle 20h, green */
    uint32_t tri[4] = {0x2000FF00, (10u << 16) | 10u, (10u << 16) | 20u,
                       (20u << 16) | 10u};
    p4hal_gpu_gp0_block(tri, 4);
    CHECK_EQ(px(12, 12), 0x03E0);
    CHECK_EQ(px(19, 19), 0x0000);

    /* same triangle fed one word at a time (FIFO path), at +100 x */
    uint32_t tri2[4] = {0x20FF0000, (10u << 16) | 110u, (10u << 16) | 120u,
                        (20u << 16) | 110u};
    for (int i = 0; i < 4; i++) p4hal_gpu_gp0(tri2[i]);
    CHECK_EQ(px(112, 12), 0x7C00);

    /* GP0(A0h) CPU->VRAM 2x2, split across two calls */
    uint32_t up[5] = {0xA0000000, (100u << 16) | 100u, (2u << 16) | 2u,
                      0x12345678, 0x9ABCDEF0};
    p4hal_gpu_gp0_block(up, 4);
    p4hal_gpu_gp0_block(up + 4, 1);
    CHECK_EQ(px(100, 100), 0x5678);
    CHECK_EQ(px(101, 100), 0x1234);
    CHECK_EQ(px(100, 101), 0xDEF0);
    CHECK_EQ(px(101, 101), 0x9ABC);

    /* GP0(C0h) VRAM->CPU */
    uint32_t dn[3] = {0xC0000000, (100u << 16) | 100u, (2u << 16) | 2u};
    p4hal_gpu_gp0_block(dn, 3);
    CHECK(p4hal_gpu_status() & (1u << 27));
    CHECK_EQ(p4hal_gpu_read(), 0x12345678u);
    CHECK_EQ(p4hal_gpu_read(), 0x9ABCDEF0u);
    CHECK_EQ(p4hal_gpu_status() & (1u << 27), 0);

    /* GP0(80h) VRAM->VRAM */
    uint32_t cp[4] = {0x80000000, (100u << 16) | 100u, (200u << 16) | 200u,
                      (2u << 16) | 2u};
    p4hal_gpu_gp0_block(cp, 4);
    CHECK_EQ(px(201, 201), 0x9ABC);

    /* raw-textured 15bpp sprite (65h) from a texture page at x=512 */
    uint32_t tex[4] = {0xA0000000, (0u << 16) | 512u, (1u << 16) | 2u,
                       (0x03E0u << 16) | 0x001Fu};
    p4hal_gpu_gp0_block(tex, 4);
    p4hal_gpu_gp0(0xE1000000 | (2u << 7) | 8u);    /* 15bpp, page x=8*64 */
    uint32_t spr[4] = {0x65000000, (300u << 16) | 300u, 0x00000000,
                       (1u << 16) | 2u};
    p4hal_gpu_gp0_block(spr, 4);
    CHECK_EQ(px(300, 300), 0x001F);
    CHECK_EQ(px(301, 300), 0x03E0);

    /* texture window repeats the first texel: mask 1 (8px), offset 0 */
    p4hal_gpu_gp0(0xE2000000 | (1u << 0));
    uint32_t spr2[4] = {0x65000000, (310u << 16) | 300u, 0x00000008,
                        (1u << 16) | 1u};       /* u=8 wraps to u=0 */
    p4hal_gpu_gp0_block(spr2, 4);
    CHECK_EQ(px(300, 310), 0x001F);
    p4hal_gpu_gp0(0xE2000000);

    /* draw offset + clipping: tile 60h at (-5,-5) size 10x10 with offset 400 */
    p4hal_gpu_gp0(0xE5000000 | (400u << 11) | 400u);
    uint32_t tile[3] = {0x60FFFFFF, ((uint32_t)(uint16_t)-5 << 16) | (uint16_t)-5,
                        (10u << 16) | 10u};
    p4hal_gpu_gp0_block(tile, 3);
    CHECK_EQ(px(395, 395), 0x7FFF);
    CHECK_EQ(px(404, 404), 0x7FFF);
    CHECK_EQ(px(405, 405), 0x0000);
    p4hal_gpu_gp0(0xE5000000);

    /* poly-line 48h: (0,50)-(9,50)-(9,59), terminated */
    uint32_t pl[5] = {0x48FFFFFF, (50u << 16) | 0u, (50u << 16) | 9u,
                      (59u << 16) | 9u, 0x55555555};
    p4hal_gpu_gp0_block(pl, 5);
    CHECK_EQ(px(5, 50), 0x7FFF);
    CHECK_EQ(px(9, 55), 0x7FFF);
    uint32_t after[3] = {0x02000000, (50u << 16) | 0u, (1u << 16) | 16u};
    p4hal_gpu_gp0_block(after, 3);                 /* parser resynchronised */
    CHECK_EQ(px(5, 50), 0x0000);

    /* ordering-table DMA chain: two nodes, the second draws a fill */
    static uint32_t mem[16];
    uintptr_t base = (uintptr_t)mem & ~(uintptr_t)0xFFFFFF;
    if (((uintptr_t)&mem[15] & ~(uintptr_t)0xFFFFFF) == base) {
        uint32_t a24 = (uint32_t)((uintptr_t)&mem[0] & 0xFFFFFF);
        uint32_t b24 = (uint32_t)((uintptr_t)&mem[4] & 0xFFFFFF);
        mem[0] = (0u << 24) | b24;                 /* empty OT entry */
        mem[4] = (3u << 24) | 0xFFFFFF;            /* fill packet, end */
        mem[5] = 0x02FF0000;                       /* blue */
        mem[6] = (300u << 16) | 0u;
        mem[7] = (1u << 16) | 16u;
        p4hal_gpu_dma_chain(a24, base);
        CHECK_EQ(px(3, 300), 0x7C00);
    }

    /* packet sizing used by SDK-level adapters */
    CHECK_EQ(p4hal_gpu_gp0_packet_words(tri, 4), 4);
    CHECK_EQ(p4hal_gpu_gp0_packet_words(tile, 3), 3);
    CHECK_EQ(p4hal_gpu_gp0_packet_words(pl, 5), 5);
    CHECK_EQ(p4hal_gpu_gp0_packet_words(up, 5), 5);     /* A0h 2x2 = 3 + 2 */
    CHECK_EQ(p4hal_gpu_gp0_packet_words(tri, 2), 2);    /* truncated */
    uint32_t gt[9] = {0x3C000000, 0, 0, 0, 0, 0, 0, 0, 0}; /* textured Gouraud quad = 12 */
    CHECK_EQ(p4hal_gpu_gp0_packet_words(gt, 9), 9);
    uint32_t gt4[12] = {0x3C000000};
    CHECK_EQ(p4hal_gpu_gp0_packet_words(gt4, 12), 12);

    /* GP1 display control */
    p4hal_gpu_gp1(0x05000000 | (240u << 10) | 0u);
    p4hal_gpu_gp1(0x08000001);                     /* 320 wide */
    p4hal_gpu_gp1(0x03000000);                     /* display on */
    p4hal_display_window_t w;
    p4hal_gpu_display_window(&w);
    CHECK_EQ(w.x, 0);
    CHECK_EQ(w.y, 240);
    CHECK_EQ(w.w, 320);
    CHECK(w.enabled);
    CHECK_EQ((p4hal_gpu_status() >> 23) & 1, 0);

    /* RGB565 scanout of the red fill */
    uint16_t line[4];
    p4hal_gpu_scanout_rgb565(line, 0, 0, 4, 1);
    CHECK_EQ(line[0], 0xF800);

    DONE();
}
