#include "control.h"
#include <string.h>
BaseCommand Base_Parse(const char *line, uint16_t *pulse_us)
{
    unsigned value = 0, digits = 0;
    const char *p;
    if (!line || !pulse_us) return BASE_INVALID;
    if (!strcmp(line, "PING")) return BASE_PING;
    if (!strcmp(line, "HELP")) return BASE_HELP;
    if (!strcmp(line, "STATUS")) return BASE_STATUS;
    if (!strcmp(line, "OFF")) return BASE_OFF;
    if (strncmp(line, "BASE ", 5)) return BASE_INVALID;
    p = line + 5;
    while (*p >= '0' && *p <= '9') {
        if (++digits > 4) return BASE_INVALID;
        value = value * 10U + (unsigned)(*p++ - '0');
    }
    if (!digits || *p || value < BASE_PWM_MIN_US || value > BASE_PWM_MAX_US) return BASE_INVALID;
    *pulse_us = (uint16_t)value;
    return BASE_SET;
}
int Base_Set(BaseControl *s, uint16_t pulse_us, uint32_t now)
{
    if (!s || pulse_us < BASE_PWM_MIN_US || pulse_us > BASE_PWM_MAX_US) return 0;
    s->active = 1; s->pulse_us = pulse_us; s->last_set_ms = now;
    return 1;
}
void Base_Off(BaseControl *s)
{
    if (s) { s->active = 0; s->pulse_us = 0; }
}
int Base_Expire(BaseControl *s, uint32_t now)
{
    if (s && s->active && (uint32_t)(now - s->last_set_ms) >= BASE_PWM_LEASE_MS) {
        Base_Off(s); return 1;
    }
    return 0;
}
