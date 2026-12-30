#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "../firmware/g3507_arm_sorter/sorter_logic.h"

static void make_k230_pkt(const char *body, char *out, size_t cap)
{
    uint8_t x = 0U;
    size_t i;
    for (i = 0U; body[i] != '\0'; ++i) {
        x ^= (uint8_t)body[i];
    }
    snprintf(out, cap, "@%s*%02X", body, (unsigned)x);
}

int main(void)
{
    ArmPose poses[POSE_COUNT];
    ReachPoint reach[REACH_POINT_COUNT];
    VisionConfig vcfg;
    ArmPose solved;
    K230State ks;
    K230LineBuf klb;
    CliCmd cmd;
    LineBuf lb;
    char pkt[128];
    int i;

    /* 1. Default poses & reach table pass strict safety bounds */
    poses_load_defaults(poses);
    reach_load_defaults(reach);
    viscfg_load_defaults(&vcfg);
    for (i = 0; i < POSE_COUNT; ++i) {
        assert(pose_is_safe(&poses[i]) == 1);
    }
    for (i = 0; i < (int)REACH_POINT_COUNT; ++i) {
        assert(reach_point_is_safe(&reach[i]) == 1);
    }

    /* 2. 3-point cy -> reach interpolation & clamping (v2.8: 412 / 273 / 127) */
    assert(reach_solve_from_cy(reach, 412, 1690U, 398U, &solved) == 1);
    assert(solved.arm_us == reach[REACH_NEAR].arm_us && solved.id1 == reach[REACH_NEAR].id1 && solved.id2 == reach[REACH_NEAR].id2);

    assert(reach_solve_from_cy(reach, 273, 1690U, 398U, &solved) == 1);
    assert(solved.arm_us == reach[REACH_MID].arm_us && solved.id1 == reach[REACH_MID].id1 && solved.id2 == reach[REACH_MID].id2);

    assert(reach_solve_from_cy(reach, 127, 1690U, 398U, &solved) == 1);
    assert(solved.arm_us == reach[REACH_FAR].arm_us && solved.id1 == reach[REACH_FAR].id1 && solved.id2 == reach[REACH_FAR].id2);

    /* Midpoint between MID(273, arm=1654) and FAR(127, arm=2060) -> cy=200 => arm=1857 */
    assert(reach_solve_from_cy(reach, 200, 1550U, 398U, &solved) == 1);
    assert(solved.base_us == 1550U && solved.arm_us >= 1853U && solved.arm_us <= 1861U && solved.id3 == 398U);

    /* Clamping beyond NEAR/FAR never extrapolates dangerously */
    assert(reach_solve_from_cy(reach, 460, 1600U, 398U, &solved) == 1);
    assert(solved.arm_us == reach[REACH_NEAR].arm_us);
    assert(reach_solve_from_cy(reach, 100, 1600U, 398U, &solved) == 1);
    assert(solved.arm_us == reach[REACH_FAR].arm_us);

    /* Direct LOOKUP cy_up fallback solver: [260..380] valid, <260 rejected as out of reach */
    assert(reach_solve_from_lookup_cy(reach, 171, 1750U, 398U, &solved) == 0);
    assert(reach_solve_from_lookup_cy(reach, 320, 1750U, 398U, &solved) == 1);
    assert(solved.arm_us >= 2125U && solved.arm_us <= 2135U && solved.id1 >= 496U && solved.id1 <= 504U);
    assert(reach_solve_from_lookup_cy(reach, 390, 1750U, 398U, &solved) == 1);
    assert(solved.arm_us == reach[REACH_FAR].arm_us && solved.id1 == reach[REACH_FAR].id1);

    /* Expanding back-first bipolar retry sweep: -55 -> +55 -> -95 -> +95, always safe & clamped */
    {
        ArmPose base_mid, r1, r2, r3, r4;
        assert(reach_solve_from_cy(reach, 273, 1650U, 398U, &base_mid) == 1);
        r1 = base_mid; assert(reach_apply_retry_offset(&r1, 1U) == 1);
        assert(r1.arm_us == base_mid.arm_us - 55U && r1.id1 == base_mid.id1 - 32U);
        r2 = base_mid; assert(reach_apply_retry_offset(&r2, 2U) == 1);
        assert(r2.arm_us == base_mid.arm_us + 55U && r2.id1 == base_mid.id1 + 32U);
        r3 = base_mid; assert(reach_apply_retry_offset(&r3, 3U) == 1);
        assert(r3.arm_us == base_mid.arm_us - 95U && r3.id1 == base_mid.id1 - 55U);
        r4 = base_mid; assert(reach_apply_retry_offset(&r4, 4U) == 1);
        assert(r4.arm_us == base_mid.arm_us + 95U && r4.id1 == base_mid.id1 + 55U && pose_is_safe(&r4) == 1);
        /* Clamping at extreme max arm never exceeds ARM_SAFE_MAX_US */
        r4.arm_us = ARM_SAFE_MAX_US - 10U; r4.id1 = 640U;
        assert(reach_apply_retry_offset(&r4, 4U) == 1);
        assert(r4.arm_us == ARM_SAFE_MAX_US && r4.id1 == 650U);
    }

    /* 2x2 non-colliding drop slots for RED / GREEN / BLUE stay safe and well separated */
    {
        ArmPose d[4];
        int p_idx;
        for (p_idx = POSE_RED; p_idx <= POSE_BLUE; ++p_idx) {
            for (i = 0; i < 4; ++i) {
                assert(drop_pose_for_slot(&poses[p_idx], (uint8_t)i, &d[i]) == 1);
                assert(pose_is_safe(&d[i]) == 1);
            }
            assert(d[0].base_us == poses[p_idx].base_us && d[0].arm_us > d[1].arm_us);
            assert(d[2].base_us == poses[p_idx].base_us - 60U && d[2].arm_us == d[0].arm_us);
            assert(d[3].base_us == d[2].base_us && d[3].arm_us == d[1].arm_us);
        }
    }

    /* 3. Closed-loop horizontal visual alignment sign, fine step & clamping */
    assert(vcfg.cx_target == 338U && vcfg.cx_tol == 5U && vcfg.scan_min == 1560U && vcfg.scan_max == 1840U);
    assert(compute_base_align_delta(320, 320U, 10U) == 0);
    assert(compute_base_align_delta(329, 320U, 10U) == 0);
    assert(compute_base_align_delta(309, 320U, 10U) == 8);   /* Fine min step +8 us */
    assert(compute_base_align_delta(331, 320U, 10U) == -8);  /* Fine min step -8 us */
    assert(compute_base_align_delta(220, 320U, 10U) > 0);    /* Block left -> BASE increases */
    assert(compute_base_align_delta(420, 320U, 10U) < 0);    /* Block right -> BASE decreases */
    assert(compute_base_align_delta(40, 320U, 10U) == 130);  /* Clamped to +130 us max step */
    assert(compute_base_align_delta(600, 320U, 10U) == -130);

    /* 4. K230 XOR frame parser + deterministic priority + freshness */
    k230_state_reset(&ks);
    make_k230_pkt("T,10,90,90,310,350,1850,220,300,2400,180,370,2900", pkt, sizeof(pkt));
    for (i = 0; i < 4; ++i) {
        assert(k230_parse_frame(pkt, (uint32_t)(1000 + i * 100), &ks) == 1);
    }
    /* Deterministic RED > GREEN > BLUE even though BLUE has larger pixels */
    assert(k230_get_ready_color(&ks, 1350U) == COLOR_RED);
    assert(ks.cx[0] == 310 && ks.cy[0] == 350);
    assert(k230_get_ready_color(&ks, 2500U) == COLOR_NONE);

    /* Independent per-color streak: flickering tiny GREEN speckle (226px) must NOT block real BLUE (1790px) */
    k230_state_reset(&ks);
    make_k230_pkt("T,20,90,90,-1,-1,0,-1,-1,0,180,330,1790", pkt, sizeof(pkt));
    assert(k230_parse_frame(pkt, 1000U, &ks) == 1);
    make_k230_pkt("T,21,90,90,-1,-1,0,147,118,226,180,330,1790", pkt, sizeof(pkt));
    assert(k230_parse_frame(pkt, 1070U, &ks) == 1);
    make_k230_pkt("T,22,90,90,-1,-1,0,-1,-1,0,180,330,1790", pkt, sizeof(pkt));
    assert(k230_parse_frame(pkt, 1140U, &ks) == 1);
    make_k230_pkt("T,23,90,90,-1,-1,0,147,118,226,180,330,1790", pkt, sizeof(pkt));
    assert(k230_parse_frame(pkt, 1210U, &ks) == 1);
    assert(k230_get_ready_color(&ks, 1250U) == COLOR_BLUE);

    k230_line_reset(&klb);
    for (i = 0; pkt[i] != '\0'; ++i) {
        assert(k230_line_push(&klb, (uint8_t)pkt[i]) == 0);
    }
    assert(k230_line_push(&klb, '\n') == 1);

    /* 5. CLI parsing for v2.1 commands (including widened base 550..2450) */
    assert(cli_parse("FIND", &cmd) && cmd.kind == CLI_FIND);
    assert(cli_parse("REACH", &cmd) && cmd.kind == CLI_REACH);
    assert(cli_parse("PWM BASE 2310 1200", &cmd) && cmd.kind == CLI_PWM && cmd.v0 == 2310U);
    assert(cli_parse("PWM BASE 550 1200", &cmd) && cmd.kind == CLI_PWM && cmd.v0 == 550U);
    assert(!cli_parse("PWM BASE 500 1200", &cmd));
    assert(!cli_parse("PWM BASE 2500 1200", &cmd));
    assert(cli_parse("SETREACH NEAR 420 1850 475 155", &cmd) &&
           cmd.kind == CLI_SETREACH && cmd.sub == REACH_NEAR && cmd.v0 == 420U);
    assert(!cli_parse("SETREACH NEAR 20 1850 475 155", &cmd));
    assert(cli_parse("VISCFG 315 15 1250 1900", &cmd) &&
           cmd.kind == CLI_VISCFG && cmd.v0 == 315U && cmd.v2 == 1250U);
    assert(!cli_parse("VISCFG 315 15 1900 1250", &cmd));
    assert(cli_parse("BUS 3 405 1000", &cmd) && cmd.kind == CLI_BUS);

    line_reset(&lb);
    for (i = 0; i < (int)SORTER_LINE_CAP + 4; ++i) {
        assert(line_push(&lb, 'Z') == 0);
    }
    assert(line_push(&lb, '\n') == -1);

    /* 6. Smoothstep S-curve interpolation: exact endpoints, midpoint, gentle ends & monotonicity */
    {
        uint16_t prev = 1000U;
        uint32_t s;
        assert(lerp_u16(1000U, 2000U, 0U, 100U) == 1000U);
        assert(lerp_u16(1000U, 2000U, 50U, 100U) == 1500U);
        assert(lerp_u16(1000U, 2000U, 100U, 100U) == 2000U);
        /* At 10% time, S-curve moves only ~2.8% (28us) instead of 100us -> gentle start */
        assert(lerp_u16(1000U, 2000U, 10U, 100U) <= 1035U);
        /* At 90% time, S-curve is already at ~97.2% -> gentle deceleration */
        assert(lerp_u16(1000U, 2000U, 90U, 100U) >= 1965U);
        for (s = 1U; s <= 100U; ++s) {
            uint16_t cur = lerp_u16(1000U, 2000U, s, 100U);
            assert(cur >= prev && cur <= 2000U);
            prev = cur;
        }
        /* Reverse direction (arm lifting from 1680 -> 1240) is strictly non-increasing */
        prev = 1680U;
        for (s = 1U; s <= 120U; ++s) {
            uint16_t cur = lerp_u16(1680U, 1240U, s, 120U);
            assert(cur <= prev && cur >= 1240U);
            prev = cur;
        }
        assert(prev == 1240U);
    }

    printf("ALL g3507_arm_sorter v2.17 unit tests PASSED.\n");
    return 0;
}
