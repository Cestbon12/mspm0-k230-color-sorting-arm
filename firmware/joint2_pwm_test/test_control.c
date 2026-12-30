#include "control.h"
#include <stdio.h>
#include <stdlib.h>
static unsigned checks;
#define CHECK(x) do { ++checks; if (!(x)) { printf("FAIL line %d\n", __LINE__); exit(1); } } while (0)
int main(void)
{
    Joint2Control s = {0}; uint16_t us = 999;
    const char *bad[] = {"", "JOINT2", "JOINT2 ", "JOINT2 -1", "JOINT2 +1500", "JOINT2 1449", "JOINT2 1551", "JOINT2 1500x", "JOINT2 1500 1", "JOINT2 999999999999", "JOINT2  1500", "OFF 1", "PWM 1500 1500", "MOVE 1 500 1000", "BASE 1500"};
    unsigned i;
    CHECK(!s.active); CHECK(Joint2_Parse("PING", &us) == JOINT2_PING);
    CHECK(Joint2_Parse("HELP", &us) == JOINT2_HELP); CHECK(Joint2_Parse("STATUS", &us) == JOINT2_STATUS);
    CHECK(Joint2_Parse("OFF", &us) == JOINT2_OFF);
    for (i = 0; i < sizeof(bad)/sizeof(bad[0]); ++i) CHECK(Joint2_Parse(bad[i], &us) == JOINT2_INVALID);
    CHECK(Joint2_Parse("JOINT2 1450", &us) == JOINT2_SET && us == 1450);
    CHECK(Joint2_Parse("JOINT2 1550", &us) == JOINT2_SET && us == 1550);
    CHECK(!Joint2_Set(&s, 1449, 0)); CHECK(!s.active);
    CHECK(Joint2_Set(&s, 1500, 100)); CHECK(s.active && s.pulse_us == 1500);
    CHECK(!Joint2_Expire(&s, 2099)); CHECK(Joint2_Expire(&s, 2100)); CHECK(!s.active && !s.pulse_us);
    CHECK(!Joint2_Expire(&s, 2101)); CHECK(Joint2_Set(&s, 1510, 3000));
    CHECK(Joint2_Set(&s, 1520, 4000)); CHECK(!Joint2_Expire(&s, 5999));
    Joint2_Off(&s); CHECK(!s.active); CHECK(!Joint2_Expire(&s, 6000));
    CHECK(Joint2_Set(&s, 1500, 0xfffffff0U)); CHECK(!Joint2_Expire(&s, 0x7bfU)); CHECK(Joint2_Expire(&s, 0x7c0U));
    puts("PASS: joint2 PWM strict commands, pulse bounds, lease refresh/off and millisecond wraparound");
    printf("%u checks\n", checks); return 0;
}
