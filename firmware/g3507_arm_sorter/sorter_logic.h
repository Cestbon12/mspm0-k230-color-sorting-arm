#ifndef SORTER_LOGIC_H
#define SORTER_LOGIC_H

#include <stddef.h>
#include <stdint.h>

enum {
    SORTER_LINE_CAP = 96U,
    K230_LINE_CAP = 128U,
    PWM_PERIOD_US = 20000U,
    PWM_SAFE_MIN_US = 550U,
    PWM_SAFE_MAX_US = 2450U,
    WORK_BASE_MIN_US = 1490U,
    WORK_BASE_MAX_US = 2010U,
    ARM_SAFE_MIN_US = 900U,
    ARM_SAFE_MAX_US = 2250U,
    LOOKUP_CY_MIN = 260U,
    LOOKUP_CY_NEAR = 380U,
    MOVE_MIN_MS = 220U,
    MOVE_MAX_MS = 5000U,
    SORTER_BUS_MIN_MS = 350U,
    K230_STABLE_REQUIRED = 4U,
    K230_FRESH_MS = 1000U,
    REACH_POINT_COUNT = 3U
};

typedef enum {
    COLOR_NONE = 0,
    COLOR_RED = 1,
    COLOR_GREEN = 2,
    COLOR_BLUE = 3
} SortColor;

typedef enum {
    POSE_READY = 0,
    POSE_PICK = 1,
    POSE_LIFT = 2,
    POSE_RED = 3,
    POSE_GREEN = 4,
    POSE_BLUE = 5,
    POSE_COUNT = 6
} PoseIndex;

typedef enum {
    REACH_NEAR = 0,
    REACH_MID = 1,
    REACH_FAR = 2
} ReachIndex;

typedef struct {
    uint16_t base_us;
    uint16_t arm_us;
    uint16_t id1;
    uint16_t id2;
    uint16_t id3;
} ArmPose;

typedef struct {
    uint16_t cy;      /* K230 vertical pixel at READY scan height (NEAR > MID > FAR) */
    uint16_t arm_us;
    uint16_t id1;
    uint16_t id2;
} ReachPoint;

typedef struct {
    uint16_t cx_target;
    uint16_t cx_tol;
    uint16_t scan_min;
    uint16_t scan_max;
} VisionConfig;

typedef struct {
    uint32_t seq;
    int16_t cx[3];
    int16_t cy[3];
    uint16_t px[3];
    SortColor dominant;
    uint32_t last_rx_ms;
    uint32_t frames_ok;
    uint32_t frames_bad;
    SortColor stable_candidate;
    uint8_t stable_count;
    uint8_t col_streak[3];
    SortColor stable_color;
} K230State;

typedef struct {
    char buf[SORTER_LINE_CAP];
    size_t len;
    uint8_t overflow;
} LineBuf;

typedef struct {
    char buf[K230_LINE_CAP];
    size_t len;
    uint8_t in_frame;
} K230LineBuf;

typedef enum {
    CLI_INVALID = 0,
    CLI_PING,
    CLI_HELP,
    CLI_STATUS,
    CLI_SENSORS,
    CLI_POSES,
    CLI_REACH,
    CLI_ENABLE,
    CLI_DISABLE,
    CLI_ESTOP,
    CLI_READALL,
    CLI_PWM,
    CLI_BUS,
    CLI_UNLOAD,
    CLI_GOTO,
    CLI_SETPOSE,
    CLI_SETREACH,
    CLI_VISCFG,
    CLI_SORT,
    CLI_FIND,
    CLI_AUTO,
    CLI_TOFGATE
} CliKind;

typedef struct {
    CliKind kind;
    uint8_t sub;       /* 0=BASE/ALL/NEAR, 1=ARM/MID, 2=FAR, bus id 1..3, pose idx, auto 0/1, color */
    uint16_t v0;
    uint16_t v1;
    uint16_t v2;
    uint16_t v3;
    uint16_t v4;
} CliCmd;

const char *color_name(SortColor c);
const char *pose_name(PoseIndex idx);
const char *reach_name(ReachIndex idx);
void poses_load_defaults(ArmPose poses[POSE_COUNT]);
void reach_load_defaults(ReachPoint tbl[REACH_POINT_COUNT]);
void viscfg_load_defaults(VisionConfig *cfg);

int sorter_bus_pos_safe(uint8_t id, uint16_t pos);
size_t sorter_build_move_cmd(uint8_t id, uint16_t pos, uint16_t duration_ms, uint8_t out[10]);
int pose_is_safe(const ArmPose *p);
int reach_point_is_safe(const ReachPoint *rp);

/* Piecewise-linearly solves (arm_us, id1, id2) from K230 cy using NEAR/MID/FAR table. */
int reach_solve_from_cy(
    const ReachPoint tbl[REACH_POINT_COUNT],
    int16_t cy,
    uint16_t base_us,
    uint16_t grip_id3,
    ArmPose *out);

/* Direct fallback reach solver from High+Wide LOOKUP cy_up when target sits past READY top edge. */
int reach_solve_from_lookup_cy(
    const ReachPoint tbl[REACH_POINT_COUNT],
    int16_t cy_up,
    uint16_t base_us,
    uint16_t grip_id3,
    ArmPose *out);

/* Applies bounded adaptive forward/backward retry offset when re-attempting the same block spot. */
int reach_apply_retry_offset(ArmPose *pose, uint8_t retry_idx);

/* Computes one of 4 non-colliding 2x2 drop slots within a color's drop zone. */
int drop_pose_for_slot(const ArmPose *base_drop, uint8_t slot, ArmPose *out);

/* Computes bounded proportional Base PWM adjustment to center K230 cx onto cx_target. */
int16_t compute_base_align_delta(int16_t cx, uint16_t cx_target, uint16_t cx_tol);

void k230_state_reset(K230State *st);
void k230_line_reset(K230LineBuf *lb);
int k230_line_push(K230LineBuf *lb, uint8_t byte);
int k230_parse_frame(const char *frame, uint32_t now_ms, K230State *st);
SortColor k230_get_ready_color(const K230State *st, uint32_t now_ms);

void line_reset(LineBuf *lb);
int line_push(LineBuf *lb, uint8_t byte);
int cli_parse(const char *text, CliCmd *out);

/* Smoothstep S-curve interpolation (u' = 3u^2 - 2u^3) for anti-jitter PWM servo ramps. */
uint16_t lerp_u16(uint16_t from, uint16_t to, uint32_t step, uint32_t total);
int tof_passes_gate(uint16_t gate_min, uint16_t gate_max, uint8_t tof_valid, uint16_t mm);

#endif
