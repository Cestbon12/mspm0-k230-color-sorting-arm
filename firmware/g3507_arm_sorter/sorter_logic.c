#include "sorter_logic.h"

#include "../g3507_bus_test/bus_protocol.h"

#include <string.h>

static char up_ascii(char c)
{
    if (c >= 'a' && c <= 'z') {
        return (char)(c - ('a' - 'A'));
    }
    return c;
}

static int ieq(const char *a, const char *b)
{
    size_t i = 0U;
    while (a[i] != '\0' && b[i] != '\0') {
        if (up_ascii(a[i]) != up_ascii(b[i])) {
            return 0;
        }
        ++i;
    }
    return (a[i] == '\0' && b[i] == '\0') ? 1 : 0;
}

static int parse_u16(const char *s, uint16_t *out)
{
    uint32_t v = 0U;
    size_t n = 0U;
    if (s == NULL || *s == '\0') {
        return 0;
    }
    while (*s != '\0') {
        if (*s < '0' || *s > '9') {
            return 0;
        }
        v = v * 10U + (uint32_t)(*s - '0');
        if (v > 65535U) {
            return 0;
        }
        ++n;
        ++s;
    }
    if (n == 0U) {
        return 0;
    }
    *out = (uint16_t)v;
    return 1;
}

static int parse_i32_field(const char **pp, int32_t *out, char delim)
{
    const char *p = *pp;
    int neg = 0;
    uint32_t mag = 0U;
    size_t n = 0U;

    if (*p == '-') {
        neg = 1;
        ++p;
    }
    while (*p >= '0' && *p <= '9') {
        if (mag > 100000000UL) {
            return 0;
        }
        mag = mag * 10U + (uint32_t)(*p - '0');
        ++n;
        ++p;
    }
    if (n == 0U) {
        return 0;
    }
    if (delim != '\0') {
        if (*p != delim) {
            return 0;
        }
        ++p;
    }
    *pp = p;
    *out = neg ? -(int32_t)mag : (int32_t)mag;
    return 1;
}

static int hex_nibble(char c)
{
    if (c >= '0' && c <= '9') { return c - '0'; }
    if (c >= 'A' && c <= 'F') { return c - 'A' + 10; }
    if (c >= 'a' && c <= 'f') { return c - 'a' + 10; }
    return -1;
}

const char *color_name(SortColor c)
{
    switch (c) {
        case COLOR_RED: return "RED";
        case COLOR_GREEN: return "GREEN";
        case COLOR_BLUE: return "BLUE";
        default: return "NONE";
    }
}

const char *pose_name(PoseIndex idx)
{
    switch (idx) {
        case POSE_READY: return "READY";
        case POSE_PICK: return "PICK";
        case POSE_LIFT: return "LIFT";
        case POSE_RED: return "RED";
        case POSE_GREEN: return "GREEN";
        case POSE_BLUE: return "BLUE";
        default: return "?";
    }
}

const char *reach_name(ReachIndex idx)
{
    switch (idx) {
        case REACH_NEAR: return "NEAR";
        case REACH_MID: return "MID";
        case REACH_FAR: return "FAR";
        default: return "?";
    }
}

int sorter_bus_pos_safe(uint8_t id, uint16_t pos)
{
    if (id == 1U) { return (pos >= 60U && pos <= 650U) ? 1 : 0; }
    if (id == 2U) { return (pos >= 20U && pos <= 380U) ? 1 : 0; }
    if (id == 3U) { return (pos >= 160U && pos <= 460U) ? 1 : 0; }
    return 0;
}

size_t sorter_build_move_cmd(uint8_t id, uint16_t pos, uint16_t duration_ms, uint8_t out[10])
{
    uint32_t sum = 0U;
    size_t i;
    if (!sorter_bus_pos_safe(id, pos)) {
        return 0U;
    }
    if (duration_ms < SORTER_BUS_MIN_MS || duration_ms > BUS_MAX_DURATION_MS) {
        return 0U;
    }
    out[0] = 0x55U;
    out[1] = 0x55U;
    out[2] = id;
    out[3] = 7U;
    out[4] = BUS_CMD_MOVE_TIME_WRITE;
    out[5] = (uint8_t)(pos & 0xFFU);
    out[6] = (uint8_t)((pos >> 8) & 0xFFU);
    out[7] = (uint8_t)(duration_ms & 0xFFU);
    out[8] = (uint8_t)((duration_ms >> 8) & 0xFFU);
    for (i = 2U; i < 9U; ++i) {
        sum += out[i];
    }
    out[9] = (uint8_t)(255U - (sum & 255U));
    return 10U;
}

void poses_load_defaults(ArmPose poses[POSE_COUNT])
{
    /* Verified 2026-12-10 v2.13: READY shifted +30us left (1630) so right GREEN drop zone (1250) stays off-screen. */
    poses[POSE_READY] = (ArmPose){1630U, 1240U, 315U, 65U,  185U};
    poses[POSE_PICK]  = (ArmPose){1690U, 1840U, 361U, 198U, 398U};
    poses[POSE_LIFT]  = (ArmPose){1690U, 1260U, 310U, 160U, 398U};
    poses[POSE_RED]   = (ArmPose){2220U, 1840U, 361U, 198U, 185U}; /* Left-Inner (10cm right of BLUE) */
    poses[POSE_GREEN] = (ArmPose){1250U, 1840U, 361U, 198U, 185U}; /* Right drop zone */
    poses[POSE_BLUE]  = (ArmPose){2450U, 1840U, 361U, 198U, 185U}; /* Far-Left drop zone */
}

void reach_load_defaults(ReachPoint tbl[REACH_POINT_COUNT])
{
    /* Verified 2026-12-10 v2.12 FINAL: NEAR lowered ~1.0cm vertically to block waist; MID tapered; FAR locked. */
    tbl[REACH_NEAR] = (ReachPoint){412U, 1546U, 121U, 178U};
    tbl[REACH_MID]  = (ReachPoint){273U, 1654U, 221U, 178U};
    tbl[REACH_FAR]  = (ReachPoint){127U, 2060U, 460U, 181U};
}

void viscfg_load_defaults(VisionConfig *cfg)
{
    /* Verified 2026-12-10 v2.14: cx_target=338, tol=5 for symmetric dual-jaw clamping. */
    cfg->cx_target = 338U;
    cfg->cx_tol = 5U;
    cfg->scan_min = 1560U;
    cfg->scan_max = 1840U;
}

int pose_is_safe(const ArmPose *p)
{
    if (p == NULL) {
        return 0;
    }
    if (p->base_us < PWM_SAFE_MIN_US || p->base_us > PWM_SAFE_MAX_US) {
        return 0;
    }
    if (p->arm_us < ARM_SAFE_MIN_US || p->arm_us > ARM_SAFE_MAX_US) {
        return 0;
    }
    if (!sorter_bus_pos_safe(1U, p->id1)) { return 0; }
    if (!sorter_bus_pos_safe(2U, p->id2)) { return 0; }
    if (!sorter_bus_pos_safe(3U, p->id3)) { return 0; }
    return 1;
}

int reach_point_is_safe(const ReachPoint *rp)
{
    if (rp == NULL) {
        return 0;
    }
    if (rp->cy < 40U || rp->cy > 479U) {
        return 0;
    }
    if (rp->arm_us < ARM_SAFE_MIN_US || rp->arm_us > ARM_SAFE_MAX_US) {
        return 0;
    }
    if (!sorter_bus_pos_safe(1U, rp->id1) || !sorter_bus_pos_safe(2U, rp->id2)) {
        return 0;
    }
    return 1;
}

static uint16_t interp_pair(uint16_t y, uint16_t y0, uint16_t y1, uint16_t v0, uint16_t v1)
{
    int32_t dy = (int32_t)y1 - (int32_t)y0;
    int32_t dv = (int32_t)v1 - (int32_t)v0;
    if (dy == 0) {
        return v0;
    }
    return (uint16_t)((int32_t)v0 + (dv * ((int32_t)y - (int32_t)y0)) / dy);
}

int reach_solve_from_cy(
    const ReachPoint tbl[REACH_POINT_COUNT],
    int16_t cy,
    uint16_t base_us,
    uint16_t grip_id3,
    ArmPose *out)
{
    const ReachPoint *p0;
    const ReachPoint *p1;
    uint16_t y;
    ArmPose res;

    if (tbl == NULL || out == NULL || cy < 0 || cy > 479) {
        return 0;
    }
    /* Require monotonic NEAR.cy > MID.cy > FAR.cy */
    if (!(tbl[REACH_NEAR].cy > tbl[REACH_MID].cy && tbl[REACH_MID].cy > tbl[REACH_FAR].cy)) {
        return 0;
    }

    y = (uint16_t)cy;
    if (y >= tbl[REACH_NEAR].cy) {
        res.arm_us = tbl[REACH_NEAR].arm_us;
        res.id1 = tbl[REACH_NEAR].id1;
        res.id2 = tbl[REACH_NEAR].id2;
    } else if (y <= tbl[REACH_FAR].cy) {
        res.arm_us = tbl[REACH_FAR].arm_us;
        res.id1 = tbl[REACH_FAR].id1;
        res.id2 = tbl[REACH_FAR].id2;
    } else {
        if (y >= tbl[REACH_MID].cy) {
            p0 = &tbl[REACH_NEAR];
            p1 = &tbl[REACH_MID];
        } else {
            p0 = &tbl[REACH_MID];
            p1 = &tbl[REACH_FAR];
        }
        res.arm_us = interp_pair(y, p0->cy, p1->cy, p0->arm_us, p1->arm_us);
        res.id1    = interp_pair(y, p0->cy, p1->cy, p0->id1,    p1->id1);
        res.id2    = interp_pair(y, p0->cy, p1->cy, p0->id2,    p1->id2);
    }

    res.base_us = base_us;
    res.id3 = grip_id3;
    if (!pose_is_safe(&res)) {
        return 0;
    }
    *out = res;
    return 1;
}

int reach_solve_from_lookup_cy(
    const ReachPoint tbl[REACH_POINT_COUNT],
    int16_t cy_up,
    uint16_t base_us,
    uint16_t grip_id3,
    ArmPose *out)
{
    const ReachPoint far_pt = (tbl != NULL) ? tbl[REACH_FAR] : (ReachPoint){127U, 2060U, 460U, 181U};
    const uint16_t xfar_arm = 2200U;
    const uint16_t xfar_id1 = 541U;
    const uint16_t xfar_id2 = 181U;
    uint16_t y;
    ArmPose res;

    if (tbl == NULL || out == NULL || cy_up < (int16_t)LOOKUP_CY_MIN || cy_up > 479) {
        return 0;
    }
    y = (uint16_t)cy_up;
    if (y >= LOOKUP_CY_NEAR) {
        res.arm_us = far_pt.arm_us;
        res.id1    = far_pt.id1;
        res.id2    = far_pt.id2;
    } else {
        res.arm_us = interp_pair(y, LOOKUP_CY_NEAR, LOOKUP_CY_MIN, far_pt.arm_us, xfar_arm);
        res.id1    = interp_pair(y, LOOKUP_CY_NEAR, LOOKUP_CY_MIN, far_pt.id1,    xfar_id1);
        res.id2    = interp_pair(y, LOOKUP_CY_NEAR, LOOKUP_CY_MIN, far_pt.id2,    xfar_id2);
    }
    res.base_us = base_us;
    res.id3 = grip_id3;
    if (!pose_is_safe(&res)) {
        return 0;
    }
    *out = res;
    return 1;
}

static uint16_t clamp_i32_u16(int32_t v, uint16_t lo, uint16_t hi)
{
    if (v < (int32_t)lo) { return lo; }
    if (v > (int32_t)hi) { return hi; }
    return (uint16_t)v;
}

int reach_apply_retry_offset(ArmPose *pose, uint8_t retry_idx)
{
    /* Expanding back-first bipolar sweep at true 0.58 desk-level clearance (never scrapes desk):
     *   0: nominal calibrated reach
     *   1: BACK  big   ~2.5cm (arm-55, id1-32, id2-10)
     *   2: FWD   big   ~2.5cm (arm+55, id1+32, id2+6)
     *   3: BACK  wider ~4.2cm (arm-95, id1-55, id2-16)
     *   4: FWD   wider ~4.2cm (arm+95, id1+55, id2+10)
     */
    static const int16_t k_darm[5] = { 0, -55,  55, -95,  95 };
    static const int16_t k_did1[5] = { 0, -32,  32, -55,  55 };
    static const int16_t k_did2[5] = { 0, -10,   6, -16,  10 };
    uint8_t slot;
    ArmPose adj;

    if (pose == NULL) {
        return 0;
    }
    slot = (uint8_t)(retry_idx % 5U);
    if (slot == 0U) {
        return pose_is_safe(pose);
    }
    adj = *pose;
    adj.arm_us = clamp_i32_u16((int32_t)adj.arm_us + (int32_t)k_darm[slot], ARM_SAFE_MIN_US, ARM_SAFE_MAX_US);
    adj.id1    = clamp_i32_u16((int32_t)adj.id1    + (int32_t)k_did1[slot], 60U, 650U);
    adj.id2    = clamp_i32_u16((int32_t)adj.id2    + (int32_t)k_did2[slot], 20U, 380U);
    if (!pose_is_safe(&adj)) {
        return 0;
    }
    *pose = adj;
    return 1;
}

int drop_pose_for_slot(const ArmPose *base_drop, uint8_t slot, ArmPose *out)
{
    /* 2x2 non-colliding drop grid (~5-6cm between slots) at clean ~1cm desk clearance:
     *   0: far row,  nominal base (RED 2220 / GREEN 1250 / BLUE 2450)
     *   1: near row, nominal base (6.5cm closer than slot 0)
     *   2: far row,  base -60     (RED 2160 / GREEN 1190 / BLUE 2390)
     *   3: near row, base -60     (6.5cm closer than slot 2)
     */
    static const int16_t k_dbase[4] = {   0,   0, -60, -60 };
    static const int16_t k_darm[4]  = {  75, -90,  75, -90 };
    static const int16_t k_did1[4]  = {  58, -38,  58, -38 };
    static const int16_t k_did2[4]  = {  -4,   0,  -4,   0 };
    uint8_t s;
    ArmPose p;

    if (base_drop == NULL || out == NULL) {
        return 0;
    }
    s = (uint8_t)(slot & 3U);
    p = *base_drop;
    p.base_us = clamp_i32_u16((int32_t)p.base_us + (int32_t)k_dbase[s], PWM_SAFE_MIN_US, PWM_SAFE_MAX_US);
    p.arm_us  = clamp_i32_u16((int32_t)p.arm_us  + (int32_t)k_darm[s],  ARM_SAFE_MIN_US, ARM_SAFE_MAX_US);
    p.id1     = clamp_i32_u16((int32_t)p.id1     + (int32_t)k_did1[s],  60U, 650U);
    p.id2     = clamp_i32_u16((int32_t)p.id2     + (int32_t)k_did2[s],  20U, 380U);
    if (!pose_is_safe(&p)) {
        return 0;
    }
    *out = p;
    return 1;
}

int16_t compute_base_align_delta(int16_t cx, uint16_t cx_target, uint16_t cx_tol)
{
    int32_t err = (int32_t)cx - (int32_t)cx_target;
    int32_t delta;

    if (err >= -(int32_t)cx_tol && err <= (int32_t)cx_tol) {
        return 0;
    }
    /* Verified sign: block LEFT in image (cx < target, err < 0) -> BASE increases (turn LEFT). */
    delta = -(err * 70) / 100;
    if (delta > 130)  { delta = 130; }
    if (delta < -130) { delta = -130; }
    if (delta > 0 && delta < 8)  { delta = 8; }
    if (delta < 0 && delta > -8) { delta = -8; }
    return (int16_t)delta;
}

void k230_state_reset(K230State *st)
{
    int i;
    memset(st, 0, sizeof(*st));
    for (i = 0; i < 3; ++i) {
        st->cx[i] = -1;
        st->cy[i] = -1;
        st->px[i] = 0U;
    }
}

void k230_line_reset(K230LineBuf *lb)
{
    lb->len = 0U;
    lb->in_frame = 0U;
    lb->buf[0] = '\0';
}

int k230_line_push(K230LineBuf *lb, uint8_t byte)
{
    if (byte == '@') {
        lb->len = 0U;
        lb->in_frame = 1U;
        lb->buf[lb->len++] = '@';
        return 0;
    }
    if (lb->in_frame == 0U) {
        return 0;
    }
    if (byte == '\r' || byte == '\n') {
        lb->buf[lb->len] = '\0';
        lb->in_frame = 0U;
        return (lb->len >= 10U) ? 1 : 0;
    }
    if (lb->len + 1U >= K230_LINE_CAP) {
        k230_line_reset(lb);
        return -1;
    }
    lb->buf[lb->len++] = (char)byte;
    return 0;
}

int k230_parse_frame(const char *frame, uint32_t now_ms, K230State *st)
{
    const char *star;
    const char *p;
    uint8_t x = 0U;
    int hi, lo;
    int32_t seq, pan, tilt;
    int32_t cx[3], cy[3], px[3];
    int i;
    SortColor dom = COLOR_NONE;

    if (frame == NULL || frame[0] != '@' || frame[1] != 'T' || frame[2] != ',') {
        ++st->frames_bad;
        return 0;
    }
    star = strchr(frame + 1, '*');
    if (star == NULL || star[1] == '\0' || star[2] == '\0' || star[3] != '\0') {
        ++st->frames_bad;
        return 0;
    }
    for (p = frame + 1; p < star; ++p) {
        x ^= (uint8_t)(*p);
    }
    hi = hex_nibble(star[1]);
    lo = hex_nibble(star[2]);
    if (hi < 0 || lo < 0 || x != (uint8_t)((hi << 4) | lo)) {
        ++st->frames_bad;
        return 0;
    }

    p = frame + 3;
    if (!parse_i32_field(&p, &seq, ',') ||
        !parse_i32_field(&p, &pan, ',') ||
        !parse_i32_field(&p, &tilt, ',')) {
        ++st->frames_bad;
        return 0;
    }
    (void)pan;
    (void)tilt;
    for (i = 0; i < 3; ++i) {
        char last_delim = (i == 2) ? '*' : ',';
        if (!parse_i32_field(&p, &cx[i], ',') ||
            !parse_i32_field(&p, &cy[i], ',') ||
            !parse_i32_field(&p, &px[i], last_delim)) {
            ++st->frames_bad;
            return 0;
        }
        if (px[i] < 0 || px[i] > 65535) {
            ++st->frames_bad;
            return 0;
        }
    }

    st->seq = (uint32_t)(seq < 0 ? 0 : seq);
    for (i = 0; i < 3; ++i) {
        st->cx[i] = (int16_t)cx[i];
        st->cy[i] = (int16_t)cy[i];
        st->px[i] = (uint16_t)px[i];
        /* Independent per-color streak so a flickering R/G speckle never resets BLUE's confirmation! */
        if (st->px[i] > 0U) {
            if (st->col_streak[i] < K230_STABLE_REQUIRED) {
                ++st->col_streak[i];
            }
        } else {
            st->col_streak[i] = 0U;
        }
        /* Deterministic priority RED -> GREEN -> BLUE among real blocks (>= 450px); fallback to any non-zero. */
        if (dom == COLOR_NONE && st->px[i] >= 450U) {
            dom = (SortColor)(i + 1);
        }
    }
    if (dom == COLOR_NONE) {
        for (i = 0; i < 3; ++i) {
            if (st->px[i] > 0U) {
                dom = (SortColor)(i + 1);
                break;
            }
        }
    }
    st->dominant = dom;
    st->last_rx_ms = now_ms;
    ++st->frames_ok;

    /* Pick confirmed stable color: prefer real (>=450px) stable blocks in R->G->B order, else any stable color. */
    {
        SortColor chosen = COLOR_NONE;
        for (i = 0; i < 3; ++i) {
            if (st->col_streak[i] >= K230_STABLE_REQUIRED && st->px[i] >= 450U) {
                chosen = (SortColor)(i + 1);
                break;
            }
        }
        if (chosen == COLOR_NONE) {
            for (i = 0; i < 3; ++i) {
                if (st->col_streak[i] >= K230_STABLE_REQUIRED) {
                    chosen = (SortColor)(i + 1);
                    break;
                }
            }
        }
        st->stable_color = chosen;
        st->stable_candidate = dom;
        st->stable_count = (chosen != COLOR_NONE) ? K230_STABLE_REQUIRED : 0U;
    }
    return 1;
}

SortColor k230_get_ready_color(const K230State *st, uint32_t now_ms)
{
    if (st->frames_ok == 0U || st->stable_color == COLOR_NONE) {
        return COLOR_NONE;
    }
    if ((uint32_t)(now_ms - st->last_rx_ms) > K230_FRESH_MS) {
        return COLOR_NONE;
    }
    return st->stable_color;
}

void line_reset(LineBuf *lb)
{
    lb->len = 0U;
    lb->overflow = 0U;
    lb->buf[0] = '\0';
}

int line_push(LineBuf *lb, uint8_t byte)
{
    if (byte == '\r' || byte == '\n') {
        if (lb->overflow != 0U) {
            line_reset(lb);
            return -1;
        }
        if (lb->len == 0U) {
            return 0;
        }
        lb->buf[lb->len] = '\0';
        return 1;
    }
    if (lb->overflow != 0U) {
        return 0;
    }
    if (lb->len + 1U >= SORTER_LINE_CAP) {
        lb->overflow = 1U;
        lb->len = 0U;
        lb->buf[0] = '\0';
        return 0;
    }
    lb->buf[lb->len++] = (char)byte;
    return 0;
}

static const char *skip_ws(const char *p)
{
    while (*p == ' ' || *p == '\t') {
        ++p;
    }
    return p;
}

static const char *next_tok(const char *p, char *dst, size_t cap)
{
    size_t n = 0U;
    p = skip_ws(p);
    while (*p != '\0' && *p != ' ' && *p != '\t') {
        if (n + 1U >= cap) {
            return NULL;
        }
        dst[n++] = *p++;
    }
    dst[n] = '\0';
    return p;
}

static int parse_pose_name(const char *s, PoseIndex *out)
{
    if (ieq(s, "READY")) { *out = POSE_READY; return 1; }
    if (ieq(s, "PICK"))  { *out = POSE_PICK;  return 1; }
    if (ieq(s, "LIFT"))  { *out = POSE_LIFT;  return 1; }
    if (ieq(s, "RED"))   { *out = POSE_RED;   return 1; }
    if (ieq(s, "GREEN")) { *out = POSE_GREEN; return 1; }
    if (ieq(s, "BLUE"))  { *out = POSE_BLUE;  return 1; }
    return 0;
}

static int parse_reach_name(const char *s, ReachIndex *out)
{
    if (ieq(s, "NEAR")) { *out = REACH_NEAR; return 1; }
    if (ieq(s, "MID"))  { *out = REACH_MID;  return 1; }
    if (ieq(s, "FAR"))  { *out = REACH_FAR;  return 1; }
    return 0;
}

int cli_parse(const char *text, CliCmd *out)
{
    char tok[7][16];
    int ntok = 0;
    const char *p = text;
    PoseIndex pidx;
    ReachIndex ridx;

    memset(out, 0, sizeof(*out));
    if (text == NULL) {
        return 0;
    }
    while (ntok < 7) {
        p = next_tok(p, tok[ntok], sizeof(tok[0]));
        if (p == NULL) {
            return 0;
        }
        if (tok[ntok][0] == '\0') {
            break;
        }
        ++ntok;
    }
    p = skip_ws(p);
    if (ntok == 0 || *p != '\0') {
        return 0;
    }

    if (ntok == 1) {
        if (ieq(tok[0], "PING"))    { out->kind = CLI_PING;    return 1; }
        if (ieq(tok[0], "HELP"))    { out->kind = CLI_HELP;    return 1; }
        if (ieq(tok[0], "STATUS"))  { out->kind = CLI_STATUS;  return 1; }
        if (ieq(tok[0], "SENSORS")) { out->kind = CLI_SENSORS; return 1; }
        if (ieq(tok[0], "POSES"))   { out->kind = CLI_POSES;   return 1; }
        if (ieq(tok[0], "REACH"))   { out->kind = CLI_REACH;   return 1; }
        if (ieq(tok[0], "ENABLE"))  { out->kind = CLI_ENABLE;  return 1; }
        if (ieq(tok[0], "DISABLE")) { out->kind = CLI_DISABLE; return 1; }
        if (ieq(tok[0], "ESTOP") || ieq(tok[0], "OFF")) { out->kind = CLI_ESTOP; return 1; }
        if (ieq(tok[0], "READALL")) { out->kind = CLI_READALL; return 1; }
        if (ieq(tok[0], "FIND"))    { out->kind = CLI_FIND;    return 1; }
        return 0;
    }

    if (ieq(tok[0], "UNLOAD") && ntok == 2) {
        uint16_t id = 0U;
        if (ieq(tok[1], "ALL")) {
            out->kind = CLI_UNLOAD;
            out->sub = 0U;
            return 1;
        }
        if (parse_u16(tok[1], &id) && id >= 1U && id <= 3U) {
            out->kind = CLI_UNLOAD;
            out->sub = (uint8_t)id;
            return 1;
        }
        return 0;
    }

    if (ieq(tok[0], "AUTO") && ntok == 2) {
        if (ieq(tok[1], "ON"))  { out->kind = CLI_AUTO; out->sub = 1U; return 1; }
        if (ieq(tok[1], "OFF")) { out->kind = CLI_AUTO; out->sub = 0U; return 1; }
        return 0;
    }

    if (ieq(tok[0], "SORT") && ntok == 2) {
        if (ieq(tok[1], "R") || ieq(tok[1], "RED"))   { out->kind = CLI_SORT; out->sub = COLOR_RED;   return 1; }
        if (ieq(tok[1], "G") || ieq(tok[1], "GREEN")) { out->kind = CLI_SORT; out->sub = COLOR_GREEN; return 1; }
        if (ieq(tok[1], "B") || ieq(tok[1], "BLUE"))  { out->kind = CLI_SORT; out->sub = COLOR_BLUE;  return 1; }
        return 0;
    }

    if (ieq(tok[0], "PWM") && (ntok == 3 || ntok == 4)) {
        uint16_t us = 0U, ms = 1200U;
        uint8_t ch;
        if (ieq(tok[1], "BASE")) { ch = 0U; }
        else if (ieq(tok[1], "ARM")) { ch = 1U; }
        else { return 0; }
        if (!parse_u16(tok[2], &us)) { return 0; }
        if (ch == 0U && (us < PWM_SAFE_MIN_US || us > PWM_SAFE_MAX_US)) { return 0; }
        if (ch == 1U && (us < ARM_SAFE_MIN_US || us > ARM_SAFE_MAX_US)) { return 0; }
        if (ntok == 4) {
            if (!parse_u16(tok[3], &ms) || ms < MOVE_MIN_MS || ms > MOVE_MAX_MS) {
                return 0;
            }
        }
        out->kind = CLI_PWM;
        out->sub = ch;
        out->v0 = us;
        out->v1 = ms;
        return 1;
    }

    if (ieq(tok[0], "BUS") && ntok == 4) {
        uint16_t id = 0U, pos = 0U, ms = 0U;
        if (!parse_u16(tok[1], &id) || !parse_u16(tok[2], &pos) || !parse_u16(tok[3], &ms)) {
            return 0;
        }
        if (id < 1U || id > 3U || !sorter_bus_pos_safe((uint8_t)id, pos)) {
            return 0;
        }
        if (ms < SORTER_BUS_MIN_MS || ms > BUS_MAX_DURATION_MS) {
            return 0;
        }
        out->kind = CLI_BUS;
        out->sub = (uint8_t)id;
        out->v0 = pos;
        out->v1 = ms;
        return 1;
    }

    if (ieq(tok[0], "GOTO") && (ntok == 2 || ntok == 3)) {
        uint16_t ms = 1400U;
        if (!parse_pose_name(tok[1], &pidx)) { return 0; }
        if (ntok == 3) {
            if (!parse_u16(tok[2], &ms) || ms < SORTER_BUS_MIN_MS || ms > BUS_MAX_DURATION_MS) {
                return 0;
            }
        }
        out->kind = CLI_GOTO;
        out->sub = (uint8_t)pidx;
        out->v0 = ms;
        return 1;
    }

    if (ieq(tok[0], "SETPOSE") && ntok == 7) {
        ArmPose ptest;
        if (!parse_pose_name(tok[1], &pidx)) { return 0; }
        if (!parse_u16(tok[2], &ptest.base_us) ||
            !parse_u16(tok[3], &ptest.arm_us) ||
            !parse_u16(tok[4], &ptest.id1) ||
            !parse_u16(tok[5], &ptest.id2) ||
            !parse_u16(tok[6], &ptest.id3)) {
            return 0;
        }
        if (!pose_is_safe(&ptest)) {
            return 0;
        }
        out->kind = CLI_SETPOSE;
        out->sub = (uint8_t)pidx;
        out->v0 = ptest.base_us;
        out->v1 = ptest.arm_us;
        out->v2 = ptest.id1;
        out->v3 = ptest.id2;
        out->v4 = ptest.id3;
        return 1;
    }

    if (ieq(tok[0], "SETREACH") && ntok == 6) {
        ReachPoint rp;
        if (!parse_reach_name(tok[1], &ridx)) { return 0; }
        if (!parse_u16(tok[2], &rp.cy) ||
            !parse_u16(tok[3], &rp.arm_us) ||
            !parse_u16(tok[4], &rp.id1) ||
            !parse_u16(tok[5], &rp.id2)) {
            return 0;
        }
        if (!reach_point_is_safe(&rp)) {
            return 0;
        }
        out->kind = CLI_SETREACH;
        out->sub = (uint8_t)ridx;
        out->v0 = rp.cy;
        out->v1 = rp.arm_us;
        out->v2 = rp.id1;
        out->v3 = rp.id2;
        return 1;
    }

    if (ieq(tok[0], "VISCFG") && ntok == 5) {
        uint16_t cx = 0U, tol = 0U, smin = 0U, smax = 0U;
        if (!parse_u16(tok[1], &cx) || !parse_u16(tok[2], &tol) ||
            !parse_u16(tok[3], &smin) || !parse_u16(tok[4], &smax)) {
            return 0;
        }
        if (cx < 120U || cx > 520U || tol < 5U || tol > 80U) { return 0; }
        if (smin < PWM_SAFE_MIN_US || smax > PWM_SAFE_MAX_US || smin > smax) { return 0; }
        out->kind = CLI_VISCFG;
        out->v0 = cx;
        out->v1 = tol;
        out->v2 = smin;
        out->v3 = smax;
        return 1;
    }

    if (ieq(tok[0], "TOFGATE") && ntok == 3) {
        uint16_t mn = 0U, mx = 0U;
        if (!parse_u16(tok[1], &mn) || !parse_u16(tok[2], &mx)) {
            return 0;
        }
        if (mn > mx || mx > 2000U) {
            return 0;
        }
        out->kind = CLI_TOFGATE;
        out->v0 = mn;
        out->v1 = mx;
        return 1;
    }

    return 0;
}

uint16_t lerp_u16(uint16_t from, uint16_t to, uint32_t step, uint32_t total)
{
    int32_t diff;
    uint32_t u;
    uint32_t w;
    int32_t delta;
    if (total == 0U || step >= total) {
        return to;
    }
    if (step == 0U) {
        return from;
    }
    /* Pure-integer Smoothstep S-curve: u in [0..256] (Q8), w = (3*u^2 - 2*u^3) in [0..1024] (Q10).
     * Gentle start/stop acceleration eliminates mechanical whip & residual servo jitter. */
    u = (step * 256U + (total / 2U)) / total;
    if (u > 256U) {
        u = 256U;
    }
    w = (u * u * (768U - 2U * u)) >> 14;
    diff = (int32_t)to - (int32_t)from;
    if (diff >= 0) {
        delta = (int32_t)(((uint32_t)diff * w + 512U) >> 10);
    } else {
        delta = -(int32_t)(((uint32_t)(-diff) * w + 512U) >> 10);
    }
    return (uint16_t)((int32_t)from + delta);
}

int tof_passes_gate(uint16_t gate_min, uint16_t gate_max, uint8_t tof_valid, uint16_t mm)
{
    if (gate_max == 0U) {
        return 1;
    }
    if (tof_valid == 0U) {
        return 0;
    }
    return (mm >= gate_min && mm <= gate_max) ? 1 : 0;
}
