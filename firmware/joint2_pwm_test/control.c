#include "control.h"
#include <string.h>
Joint2Command Joint2_Parse(const char *line, uint16_t *pulse_us)
{
    unsigned value = 0, digits = 0;
    const char *p;
    if (!line || !pulse_us) return JOINT2_INVALID;
    if (!strcmp(line, "PING")) return JOINT2_PING;
    if (!strcmp(line, "HELP")) return JOINT2_HELP;
    if (!strcmp(line, "STATUS")) return JOINT2_STATUS;
    if (!strcmp(line, "OFF")) return JOINT2_OFF;
    if (strncmp(line, "JOINT2 ", 7)) return JOINT2_INVALID;
    p = line + 7;
    while (*p >= '0' && *p <= '9') {
        if (++digits > 4) return JOINT2_INVALID;
        value = value * 10U + (unsigned)(*p++ - '0');
    }
    if (!digits || *p || value < JOINT2_PWM_MIN_US || value > JOINT2_PWM_MAX_US) return JOINT2_INVALID;
    *pulse_us = (uint16_t)value;
    return JOINT2_SET;
}
int Joint2_Set(Joint2Control *s, uint16_t pulse_us, uint32_t now)
{
    if (!s || pulse_us < JOINT2_PWM_MIN_US || pulse_us > JOINT2_PWM_MAX_US) return 0;
    s->active = 1; s->pulse_us = pulse_us; s->last_set_ms = now;
    return 1;
}
void Joint2_Off(Joint2Control *s)
{
    if (s) { s->active = 0; s->pulse_us = 0; }
}
int Joint2_Expire(Joint2Control *s, uint32_t now)
{
    if (s && s->active && (uint32_t)(now - s->last_set_ms) >= JOINT2_PWM_LEASE_MS) {
        Joint2_Off(s); return 1;
    }
    return 0;
}
