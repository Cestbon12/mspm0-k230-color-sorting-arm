#ifndef PWM_CONTROL_H
#define PWM_CONTROL_H

#include <stddef.h>
#include <stdint.h>

enum {
    PWM_PERIOD_US = 20000U,
    PWM_MIN_US = 600U,
    PWM_MAX_US = 2400U,
    PWM_LEASE_MS = 3000U,
    PWM_LINE_CAP = 64U
};

typedef enum {
    PWM_CMD_INVALID = 0,
    PWM_CMD_PING,
    PWM_CMD_HELP,
    PWM_CMD_STATUS,
    PWM_CMD_PINCHECK,
    PWM_CMD_ALL_OFF,
    PWM_CMD_BASE_SET,
    PWM_CMD_BASE_OFF,
    PWM_CMD_JOINT2_SET,
    PWM_CMD_JOINT2_OFF
} PwmCmdKind;

typedef struct {
    uint8_t active;
    uint16_t pulse_us;
    uint32_t last_cmd_ms;
} PwmChannelState;

typedef struct {
    char buf[PWM_LINE_CAP];
    size_t len;
    uint8_t overflow;
} PwmLine;

void pwm_channel_init(PwmChannelState *ch);
int pwm_channel_set(PwmChannelState *ch, uint16_t pulse_us, uint32_t now_ms);
void pwm_channel_off(PwmChannelState *ch);
int pwm_channel_check_expire(PwmChannelState *ch, uint32_t now_ms);
uint32_t pwm_channel_remaining_ms(const PwmChannelState *ch, uint32_t now_ms);

void pwm_line_reset(PwmLine *line);
/* Returns: 0 = accumulating, 1 = complete line in line->buf, -1 = overflowed line discarded. */
int pwm_line_push(PwmLine *line, uint8_t byte);

PwmCmdKind pwm_parse_cmd(const char *text, uint16_t *out_us);

/* Minimal zero-stdio format helpers (all bounds-checked). */
size_t pwm_buf_append_str(char *dst, size_t cap, size_t pos, const char *s);
size_t pwm_buf_append_u32(char *dst, size_t cap, size_t pos, uint32_t v);

#endif
