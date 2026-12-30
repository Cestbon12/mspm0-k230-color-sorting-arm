#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "../firmware/g3507_pwm_test/pwm_control.h"

int main(void)
{
    PwmChannelState ch;
    PwmLine line;
    uint16_t us = 0U;
    char buf[32];
    size_t p;

    /* 1. Command parser tests */
    assert(pwm_parse_cmd("PING", &us) == PWM_CMD_PING);
    assert(pwm_parse_cmd("  ping  ", &us) == PWM_CMD_PING);
    assert(pwm_parse_cmd("HELP", &us) == PWM_CMD_HELP);
    assert(pwm_parse_cmd("STATUS", &us) == PWM_CMD_STATUS);
    assert(pwm_parse_cmd("PINCHECK", &us) == PWM_CMD_PINCHECK);
    assert(pwm_parse_cmd("OFF", &us) == PWM_CMD_ALL_OFF);
    assert(pwm_parse_cmd("BASE OFF", &us) == PWM_CMD_BASE_OFF);
    assert(pwm_parse_cmd("JOINT2 off", &us) == PWM_CMD_JOINT2_OFF);

    assert(pwm_parse_cmd("BASE 600", &us) == PWM_CMD_BASE_SET && us == 600U);
    assert(pwm_parse_cmd("BASE 1500", &us) == PWM_CMD_BASE_SET && us == 1500U);
    assert(pwm_parse_cmd("BASE 2400", &us) == PWM_CMD_BASE_SET && us == 2400U);
    assert(pwm_parse_cmd("JOINT2 1450", &us) == PWM_CMD_JOINT2_SET && us == 1450U);

    /* Reject out-of-range, negative, garbage, extra tokens */
    assert(pwm_parse_cmd("BASE 599", &us) == PWM_CMD_INVALID);
    assert(pwm_parse_cmd("BASE 2401", &us) == PWM_CMD_INVALID);
    assert(pwm_parse_cmd("JOINT2 0", &us) == PWM_CMD_INVALID);
    assert(pwm_parse_cmd("JOINT2 -100", &us) == PWM_CMD_INVALID);
    assert(pwm_parse_cmd("BASE 1500 extra", &us) == PWM_CMD_INVALID);
    assert(pwm_parse_cmd("BASE 1500ms", &us) == PWM_CMD_INVALID);
    assert(pwm_parse_cmd("PING 1", &us) == PWM_CMD_INVALID);
    assert(pwm_parse_cmd("", &us) == PWM_CMD_INVALID);

    /* 2. Channel state & uint32_t wrap-around lease expiration tests */
    pwm_channel_init(&ch);
    assert(ch.active == 0U && ch.pulse_us == 0U);
    assert(pwm_channel_set(&ch, 599U, 100U) == 0 && ch.active == 0U);
    assert(pwm_channel_set(&ch, 2401U, 100U) == 0 && ch.active == 0U);

    assert(pwm_channel_set(&ch, 1500U, 0xFFFFFF00UL) == 1);
    assert(ch.active == 1U && ch.pulse_us == 1500U);
    assert(pwm_channel_check_expire(&ch, 0xFFFFFFFFUL) == 0);
    assert(pwm_channel_remaining_ms(&ch, 0xFFFFFF00UL + 1000UL) == 2000U);
    assert(pwm_channel_check_expire(&ch, (uint32_t)(0xFFFFFF00UL + 2999UL)) == 0);
    assert(pwm_channel_check_expire(&ch, (uint32_t)(0xFFFFFF00UL + 3000UL)) == 1);
    assert(ch.active == 0U && ch.pulse_us == 0U);
    assert(pwm_channel_remaining_ms(&ch, 10000U) == 0U);

    /* 3. Line accumulator & overflow boundary tests */
    pwm_line_reset(&line);
    assert(pwm_line_push(&line, '\r') == 0);
    assert(pwm_line_push(&line, '\n') == 0);
    for (p = 0U; p < PWM_LINE_CAP + 10U; ++p) {
        assert(pwm_line_push(&line, 'A') == 0);
    }
    assert(pwm_line_push(&line, '\n') == -1);
    assert(pwm_line_push(&line, 'O') == 0);
    assert(pwm_line_push(&line, 'F') == 0);
    assert(pwm_line_push(&line, 'F') == 0);
    assert(pwm_line_push(&line, '\r') == 1);
    assert(strcmp(line.buf, "OFF") == 0);

    /* 4. Zero-stdio buffer formatting bounds check */
    p = 0U;
    p = pwm_buf_append_str(buf, 10U, p, "VAL=");
    p = pwm_buf_append_u32(buf, 10U, p, 123456789U);
    assert(p == 9U);
    assert(strcmp(buf, "VAL=12345") == 0);

    printf("ALL g3507_pwm_test unit tests PASSED.\n");
    return 0;
}
