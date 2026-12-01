/* SPDX-License-Identifier: MPL-2.0
 *
 * Host unit tests for the register-level GTE.  Expected values are derived
 * by hand from the PSX-SPX formulas (see comments).
 */
#include "p4hal.h"
#include "t.h"

#define CMD_SF (1u << 19)

int main(void) {
    p4hal_gte_reset();

    /* matrix register packing and sign-extended reads */
    p4hal_gte_ctc2(0, 0x20001000u);
    CHECK_EQ(p4hal_gte_cfc2(0), 0x20001000u);
    p4hal_gte_ctc2(4, 0xABCD1000u);
    CHECK_EQ(p4hal_gte_cfc2(4), 0x00001000u);
    p4hal_gte_ctc2(26, 0x8000u);                 /* H reads sign-extended */
    CHECK_EQ(p4hal_gte_cfc2(26), 0xFFFF8000u);

    /* RTPS: identity RT, V0=(100,50,1000), H=1000, OF=(160,120).
     * SZ3 = 1000, UNR(1000/1000) = 0x10000 -> SX = 100+160, SY = 50+120. */
    p4hal_gte_ctc2(0, 0x00001000u);  /* RT11=1000h RT12=0 */
    p4hal_gte_ctc2(1, 0x00000000u);  /* RT13=0 RT21=0 */
    p4hal_gte_ctc2(2, 0x00001000u);  /* RT22=1000h RT23=0 */
    p4hal_gte_ctc2(3, 0x00000000u);  /* RT31=0 RT32=0 */
    p4hal_gte_ctc2(4, 0x00001000u);  /* RT33=1000h */
    p4hal_gte_ctc2(5, 0); p4hal_gte_ctc2(6, 0); p4hal_gte_ctc2(7, 0);
    p4hal_gte_ctc2(24, 160u << 16);
    p4hal_gte_ctc2(25, 120u << 16);
    p4hal_gte_ctc2(26, 1000);
    p4hal_gte_ctc2(27, 0);
    p4hal_gte_ctc2(28, 0);
    p4hal_gte_mtc2(0, (50u << 16) | 100u);
    p4hal_gte_mtc2(1, 1000);
    p4hal_gte_cmd(CMD_SF | 0x01);
    CHECK_EQ(p4hal_gte_mfc2(14), (170u << 16) | 260u);  /* SXY2 */
    CHECK_EQ(p4hal_gte_mfc2(15), (170u << 16) | 260u);  /* SXYP mirrors SXY2 */
    CHECK_EQ(p4hal_gte_mfc2(19), 1000u);                /* SZ3 */
    CHECK_EQ(p4hal_gte_mfc2(9), 100u);                  /* IR1 */
    CHECK_EQ(p4hal_gte_mfc2(25), 100u);                 /* MAC1 */
    CHECK_EQ(p4hal_gte_cfc2(31), 0u);                   /* FLAG clean */

    /* Division overflow: H >= 2*SZ3 -> 1FFFFh and FLAG.17 (+ FLAG.31). */
    p4hal_gte_mtc2(1, 400);
    p4hal_gte_cmd(CMD_SF | 0x01);
    CHECK(p4hal_gte_cfc2(31) & (1u << 17));
    CHECK(p4hal_gte_cfc2(31) & (1u << 31));

    /* RTPT pushes three screen coordinates through the FIFO. */
    p4hal_gte_mtc2(0, (0u << 16) | 0u);  p4hal_gte_mtc2(1, 1000);
    p4hal_gte_mtc2(2, (0u << 16) | 10u); p4hal_gte_mtc2(3, 1000);
    p4hal_gte_mtc2(4, (10u << 16) | 0u); p4hal_gte_mtc2(5, 1000);
    p4hal_gte_cmd(CMD_SF | 0x30);
    CHECK_EQ(p4hal_gte_mfc2(12), (120u << 16) | 160u);
    CHECK_EQ(p4hal_gte_mfc2(13), (120u << 16) | 170u);
    CHECK_EQ(p4hal_gte_mfc2(14), (130u << 16) | 160u);

    /* NCLIP on (0,0) (10,0) (0,10) = 100 */
    p4hal_gte_mtc2(12, 0);
    p4hal_gte_mtc2(13, 10);
    p4hal_gte_mtc2(14, 10u << 16);
    p4hal_gte_cmd(0x06);
    CHECK_EQ((int32_t)p4hal_gte_mfc2(24), 100);

    /* AVSZ3: ZSF3=555h, SZ1..3=300 -> MAC0=1228500, OTZ=299 */
    p4hal_gte_ctc2(29, 0x555);
    p4hal_gte_mtc2(17, 300); p4hal_gte_mtc2(18, 300); p4hal_gte_mtc2(19, 300);
    p4hal_gte_cmd(0x2D);
    CHECK_EQ(p4hal_gte_mfc2(24), 1228500u);
    CHECK_EQ(p4hal_gte_mfc2(7), 299u);

    /* LZCS/LZCR */
    p4hal_gte_mtc2(30, 0x00F00000u); CHECK_EQ(p4hal_gte_mfc2(31), 8u);
    p4hal_gte_mtc2(30, 0xFFFF0000u); CHECK_EQ(p4hal_gte_mfc2(31), 16u);
    p4hal_gte_mtc2(30, 0u);          CHECK_EQ(p4hal_gte_mfc2(31), 32u);

    /* IRGB/ORGB */
    p4hal_gte_mtc2(28, 0x7FFF);
    CHECK_EQ(p4hal_gte_mfc2(9), 0xF80u);
    CHECK_EQ(p4hal_gte_mfc2(29), 0x7FFFu);

    /* SQR with sf: IR=(0x1000,0x800,-0x1000) -> (0x1000,0x400,0x1000) */
    p4hal_gte_mtc2(9, 0x1000); p4hal_gte_mtc2(10, 0x800); p4hal_gte_mtc2(11, 0xF000);
    p4hal_gte_cmd(CMD_SF | 0x28);
    CHECK_EQ(p4hal_gte_mfc2(9), 0x1000u);
    CHECK_EQ(p4hal_gte_mfc2(10), 0x400u);
    CHECK_EQ(p4hal_gte_mfc2(11), 0x1000u);

    /* MVMVA RT*V0 + TR, IR saturation flag with lm=1 for a negative result */
    p4hal_gte_ctc2(5, 0); p4hal_gte_ctc2(6, 0); p4hal_gte_ctc2(7, 0);
    p4hal_gte_mtc2(0, (uint32_t)(uint16_t)-5); p4hal_gte_mtc2(1, 7);
    p4hal_gte_cmd(CMD_SF | (1u << 10) | 0x12);  /* mx=RT vx=V0 tx=TR lm=1 */
    CHECK_EQ((int32_t)p4hal_gte_mfc2(25), -5);
    CHECK_EQ(p4hal_gte_mfc2(9), 0u);
    CHECK(p4hal_gte_cfc2(31) & (1u << 24));

    /* save / load round trip */
    uint32_t regs[64];
    p4hal_gte_save(regs);
    p4hal_gte_reset();
    p4hal_gte_load(regs);
    CHECK_EQ(p4hal_gte_mfc2(7), 299u);
    CHECK_EQ(p4hal_gte_cfc2(29), 0x555u);

    DONE();
}
