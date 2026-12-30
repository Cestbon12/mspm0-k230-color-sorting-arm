#include "pwm_control.h"

#include <string.h>

static char to_upper_ascii(char c)
{
    if (c >= 'a' && c <= 'z') {
        return (char)(c - ('a' - 'A'));
    }
    return c;
}

static int str_ieq(const char *a, const char *b)
{
    size_t i = 0U;
    while (a[i] != '\0' && b[i] != '\0') {
        if (to_upper_ascii(a[i]) != to_upper_ascii(b[i])) {
            return 0;
        }
        ++i;
    }
    return (a[i] == '\0' && b[i] == '\0') ? 1 : 0;
}

static int parse_u16_strict(const char *s, uint16_t *out)
{
    uint32_t val = 0U;
    size_t digits = 0U;

    if (s == NULL || *s == '\0') {
        return 0;
    }
    while (*s != '\0') {
        if (*s < '0' || *s > '9') {
            return 0;
        }
        val = val * 10U + (uint32_t)(*s - '0');
        if (val > 65535U) {
            return 0;
        }
        ++digits;
        ++s;
    }
    if (digits == 0U) {
        return 0;
    }
    *out = (uint16_t)val;
    return 1;
}

void pwm_channel_init(PwmChannelState *ch)
{
    ch->active = 0U;
    ch->pulse_us = 0U;
    ch->last_cmd_ms = 0U;
}

int pwm_channel_set(PwmChannelState *ch, uint16_t pulse_us, uint32_t now_ms)
{
    if (pulse_us < PWM_MIN_US || pulse_us > PWM_MAX_US) {
        return 0;
    }
    ch->active = 1U;
    ch->pulse_us = pulse_us;
    ch->last_cmd_ms = now_ms;
    return 1;
}

void pwm_channel_off(PwmChannelState *ch)
{
    ch->active = 0U;
    ch->pulse_us = 0U;
    ch->last_cmd_ms = 0U;
}

int pwm_channel_check_expire(PwmChannelState *ch, uint32_t now_ms)
{
    if (ch->active == 0U) {
        return 0;
    }
    if ((uint32_t)(now_ms - ch->last_cmd_ms) >= PWM_LEASE_MS) {
        pwm_channel_off(ch);
        return 1;
    }
    return 0;
}

uint32_t pwm_channel_remaining_ms(const PwmChannelState *ch, uint32_t now_ms)
{
    uint32_t elapsed;
    if (ch->active == 0U) {
        return 0U;
    }
    elapsed = (uint32_t)(now_ms - ch->last_cmd_ms);
    if (elapsed >= PWM_LEASE_MS) {
        return 0U;
    }
    return (uint32_t)(PWM_LEASE_MS - elapsed);
}

void pwm_line_reset(PwmLine *line)
{
    line->len = 0U;
    line->overflow = 0U;
    line->buf[0] = '\0';
}

int pwm_line_push(PwmLine *line, uint8_t byte)
{
    if (byte == '\r' || byte == '\n') {
        if (line->overflow != 0U) {
            pwm_line_reset(line);
            return -1;
        }
        if (line->len == 0U) {
            return 0;
        }
        line->buf[line->len] = '\0';
        return 1;
    }
    if (line->overflow != 0U) {
        return 0;
    }
    if (line->len + 1U >= PWM_LINE_CAP) {
        line->overflow = 1U;
        line->len = 0U;
        line->buf[0] = '\0';
        return 0;
    }
    line->buf[line->len++] = (char)byte;
    return 0;
}

static const char *skip_spaces(const char *s)
{
    while (*s == ' ' || *s == '\t') {
        ++s;
    }
    return s;
}

PwmCmdKind pwm_parse_cmd(const char *text, uint16_t *out_us)
{
    char tok1[16];
    char tok2[16];
    size_t n1 = 0U;
    size_t n2 = 0U;
    const char *p;
    uint16_t val = 0U;

    if (out_us != NULL) {
        *out_us = 0U;
    }
    if (text == NULL) {
        return PWM_CMD_INVALID;
    }

    p = skip_spaces(text);
    while (*p != '\0' && *p != ' ' && *p != '\t') {
        if (n1 + 1U >= sizeof(tok1)) {
            return PWM_CMD_INVALID;
        }
        tok1[n1++] = *p++;
    }
    tok1[n1] = '\0';
    if (n1 == 0U) {
        return PWM_CMD_INVALID;
    }

    p = skip_spaces(p);
    while (*p != '\0' && *p != ' ' && *p != '\t') {
        if (n2 + 1U >= sizeof(tok2)) {
            return PWM_CMD_INVALID;
        }
        tok2[n2++] = *p++;
    }
    tok2[n2] = '\0';

    p = skip_spaces(p);
    if (*p != '\0') {
        return PWM_CMD_INVALID;
    }

    if (n2 == 0U) {
        if (str_ieq(tok1, "PING")) { return PWM_CMD_PING; }
        if (str_ieq(tok1, "HELP")) { return PWM_CMD_HELP; }
        if (str_ieq(tok1, "STATUS")) { return PWM_CMD_STATUS; }
        if (str_ieq(tok1, "PINCHECK")) { return PWM_CMD_PINCHECK; }
        if (str_ieq(tok1, "OFF")) { return PWM_CMD_ALL_OFF; }
        return PWM_CMD_INVALID;
    }

    if (str_ieq(tok1, "BASE")) {
        if (str_ieq(tok2, "OFF")) { return PWM_CMD_BASE_OFF; }
        if (parse_u16_strict(tok2, &val) && val >= PWM_MIN_US && val <= PWM_MAX_US) {
            if (out_us != NULL) { *out_us = val; }
            return PWM_CMD_BASE_SET;
        }
        return PWM_CMD_INVALID;
    }

    if (str_ieq(tok1, "JOINT2")) {
        if (str_ieq(tok2, "OFF")) { return PWM_CMD_JOINT2_OFF; }
        if (parse_u16_strict(tok2, &val) && val >= PWM_MIN_US && val <= PWM_MAX_US) {
            if (out_us != NULL) { *out_us = val; }
            return PWM_CMD_JOINT2_SET;
        }
        return PWM_CMD_INVALID;
    }

    return PWM_CMD_INVALID;
}

size_t pwm_buf_append_str(char *dst, size_t cap, size_t pos, const char *s)
{
    if (dst == NULL || cap == 0U || s == NULL) {
        return pos;
    }
    while (*s != '\0' && pos + 1U < cap) {
        dst[pos++] = *s++;
    }
    if (pos < cap) {
        dst[pos] = '\0';
    }
    return pos;
}

size_t pwm_buf_append_u32(char *dst, size_t cap, size_t pos, uint32_t v)
{
    char rev[12];
    size_t n = 0U;

    if (v == 0U) {
        return pwm_buf_append_str(dst, cap, pos, "0");
    }
    while (v > 0U && n < sizeof(rev)) {
        rev[n++] = (char)('0' + (v % 10U));
        v /= 10U;
    }
    while (n > 0U && pos + 1U < cap) {
        dst[pos++] = rev[--n];
    }
    if (pos < cap) {
        dst[pos] = '\0';
    }
    return pos;
}
