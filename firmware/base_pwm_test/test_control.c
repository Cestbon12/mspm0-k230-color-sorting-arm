#include "control.h"
#include <stdio.h>
#include <stdlib.h>
static unsigned checks;
#define CHECK(x) do { ++checks; if (!(x)) { printf("FAIL line %d\n", __LINE__); exit(1); } } while (0)
int main(void)
{
    BaseControl s = {0}; uint16_t us = 999;
    const char *bad[] = {"", "BASE", "BASE ", "BASE -1", "BASE +1500", "BASE 1449", "BASE 1551", "BASE 1500x", "BASE 1500 1", "BASE 999999999999", "BASE  1500", "OFF 1", "PWM 1500 1500", "MOVE 1 500 1000"};
    unsigned i;
    CHECK(!s.active); CHECK(Base_Parse("PING", &us) == BASE_PING);
    CHECK(Base_Parse("HELP", &us) == BASE_HELP); CHECK(Base_Parse("STATUS", &us) == BASE_STATUS);
    CHECK(Base_Parse("OFF", &us) == BASE_OFF);
    for (i = 0; i < sizeof(bad)/sizeof(bad[0]); ++i) CHECK(Base_Parse(bad[i], &us) == BASE_INVALID);
    CHECK(Base_Parse("BASE 1450", &us) == BASE_SET && us == 1450);
    CHECK(Base_Parse("BASE 1550", &us) == BASE_SET && us == 1550);
    CHECK(!Base_Set(&s, 1449, 0)); CHECK(!s.active);
    CHECK(Base_Set(&s, 1500, 100)); CHECK(s.active && s.pulse_us == 1500);
    CHECK(!Base_Expire(&s, 2099)); CHECK(Base_Expire(&s, 2100)); CHECK(!s.active && !s.pulse_us);
    CHECK(!Base_Expire(&s, 2101)); CHECK(Base_Set(&s, 1510, 3000));
    CHECK(Base_Set(&s, 1520, 4000)); CHECK(!Base_Expire(&s, 5999));
    Base_Off(&s); CHECK(!s.active); CHECK(!Base_Expire(&s, 6000));
    CHECK(Base_Set(&s, 1500, 0xfffffff0U)); CHECK(!Base_Expire(&s, 0x7bfU)); CHECK(Base_Expire(&s, 0x7c0U));
    puts("PASS: base PWM strict commands, pulse bounds, lease refresh/off and millisecond wraparound");
    printf("%u checks\n", checks); return 0;
}
