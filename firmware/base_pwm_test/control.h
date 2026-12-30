#ifndef BASE_PWM_CONTROL_H
#define BASE_PWM_CONTROL_H
#include <stdint.h>
#define BASE_PWM_MIN_US 1450U
#define BASE_PWM_MAX_US 1550U
#define BASE_PWM_PERIOD_US 20000U
#define BASE_PWM_LEASE_MS 2000UL
typedef enum { BASE_INVALID, BASE_PING, BASE_HELP, BASE_STATUS, BASE_OFF, BASE_SET } BaseCommand;
typedef struct { uint8_t active; uint16_t pulse_us; uint32_t last_set_ms; } BaseControl;
BaseCommand Base_Parse(const char *line, uint16_t *pulse_us);
int Base_Set(BaseControl *state, uint16_t pulse_us, uint32_t now);
void Base_Off(BaseControl *state);
int Base_Expire(BaseControl *state, uint32_t now);
#endif
