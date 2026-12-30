#ifndef JOINT2_PWM_CONTROL_H
#define JOINT2_PWM_CONTROL_H
#include <stdint.h>
#define JOINT2_PWM_MIN_US 1450U
#define JOINT2_PWM_MAX_US 1550U
#define JOINT2_PWM_PERIOD_US 20000U
#define JOINT2_PWM_LEASE_MS 2000UL
typedef enum { JOINT2_INVALID, JOINT2_PING, JOINT2_HELP, JOINT2_STATUS, JOINT2_OFF, JOINT2_SET } Joint2Command;
typedef struct { uint8_t active; uint16_t pulse_us; uint32_t last_set_ms; } Joint2Control;
Joint2Command Joint2_Parse(const char *line, uint16_t *pulse_us);
int Joint2_Set(Joint2Control *state, uint16_t pulse_us, uint32_t now);
void Joint2_Off(Joint2Control *state);
int Joint2_Expire(Joint2Control *state, uint32_t now);
#endif
