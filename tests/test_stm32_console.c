#include "board.h"
#include "hiwonder_bus.h"
#include "k230_protocol.h"
#include "robot_stm32.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

/* Feed virtual serial ports into the same command loop that runs on the F103. */
static uint32_t now;
static unsigned active_axis, successful_pulses, bus_writes;
static uint16_t last_width;
static uint8_t query[BUS_PACKET_MAX];
static unsigned query_length;
static char output[2048];
static const uint8_t *input[2];
static unsigned remaining[2];
static int lost_input;

uint32_t Board_Millis(void) { return now; }
unsigned Stm32_ActivePWM(void) { return active_axis; }
void Board_PWMOff(void) { active_axis = 0; }

int Board_PWM(uint16_t base, uint16_t second)
{
    unsigned axis = base ? 1U : 2U;
    assert((base == 0) != (second == 0));
    if (active_axis && active_axis != axis) return 0;
    active_axis = axis;
    last_width = base ? base : second;
    ++successful_pulses;
    return 1;
}

int Board_Read(unsigned port, uint8_t *byte)
{
    assert(port <= PORT_BUS);
    if (port == PORT_DEBUG && lost_input) { lost_input = 0; return -1; }
    if (!remaining[port]) return 0;
    --remaining[port];
    *byte = *input[port]++;
    return 1;
}

int Board_Write(unsigned port, const uint8_t *data, unsigned length)
{
    assert(port == PORT_BUS && length <= sizeof(query));
    memcpy(query, data, length);
    query_length = length;
    ++bus_writes;
    return 1;
}

void Board_Print(const char *msg)
{
    assert(strlen(output) + strlen(msg) < sizeof(output));
    strcat(output, msg);
}

static void feed(unsigned port, const void *bytes, unsigned n)
{
    assert(!remaining[port]);
    input[port] = (const uint8_t *)bytes;
    remaining[port] = n;
    output[0] = 0;
    do { Stm32Console_Poll(); } while (remaining[port]);
}

static void command(const char *text, const char *expected)
{
    feed(PORT_DEBUG, text, (unsigned)strlen(text));
    assert(strstr(output, expected));
}

int main(void)
{
    static const uint8_t wanted[] = {0x55,0x55,1,3,0x1c,0xdf};
    static const char vision[] = "@T,42,90,90,320,240,5120,180,260,4800,150,300,4300*52\r\n";
    uint8_t frame[BUS_PACKET_MAX], position[2] = {0xf4,1};
    unsigned i, n;
    K230_Init();
    Stm32Console_Init();
    assert(strstr(output, "PWM OFF") && !successful_pulses && !bus_writes);
    command("PING\r\n", "PONG STM32F103C8T6");
    command("STATUS\n", "target=NONE");
    for (i = 0; i < sizeof(vision)-1U; ++i) K230_IRQHandler((uint8_t)vision[i]);
    command("STATUS\n", "target=RED");
    assert(strstr(output,"TARGET x=320 y=240 pixels=5120"));
    now = K230_TIMEOUT_MS;
    command("STATUS\n", "online=0");
    command("BASE 1500\n", "ARM first");
    command("ARM\n", "ARMED");
    command("BASE 1449\n", "ERR pulse range");
    command("JOINT2 +1500\n", "ERR pulse range");
    assert(successful_pulses == 0);
    command("BASE 1450\n", "OK BASE PA6");
    assert(last_width == 1450 && active_axis == 1);
    command("JOINT2 1550\n", "another PWM joint");
    command("START RED\n", "send OFF");
    command("OFF\n", "PWM OFF");
    command("ARM\n", "ARMED");
    command("JOINT2 1550\n", "OK JOINT2 PA7");
    assert(last_width == 1550 && active_axis == 2);
    now += STM32_ARM_WINDOW_MS;
    command("JOINT2 1500\n", "ARM first");
    assert(active_axis == 0 && successful_pulses == 2);
    command("START GREEN\n","DRY START");
    command("ARM\n", "return dry run to IDLE");
    command("STOP\n","DRY STOP");
    command("RESET\n","DRY RESET");
    command("ARM\n","ARMED");
    lost_input = 1;
    command("BASE 1500\nSTATUS\n", "armed=0 pwm=0");
    assert(successful_pulses == 2 && !bus_writes);
    command("READ 254\n", "0..253");
    command("READ 1\n", "");
    assert(bus_writes == 1 && query_length == sizeof(wanted));
    assert(!memcmp(query, wanted, sizeof(wanted)));
    command("READ 2\n","read pending");
    feed(PORT_BUS, query, query_length);
    assert(!strstr(output, "POSITION"));
    n = Bus_Build(frame, 2, BUS_POS_READ, position, 2);
    feed(PORT_BUS, frame, n);
    assert(!strstr(output, "POSITION"));
    n = Bus_Build(frame, 1, BUS_POS_READ, position, 2);
    ++frame[n-1];
    feed(PORT_BUS, frame, n);
    assert(!strstr(output, "POSITION"));
    --frame[n-1];
    feed(PORT_BUS, frame, n);
    assert(strstr(output, "POSITION id=1 raw=500"));
    command("READ 0\n", "");
    now += 100;
    command("PING\n", "position timeout");
    assert(successful_pulses == 2 && bus_writes == 2);
    puts("STM32 console: vision, commands, arming, signaling loss, dry run and unicast replies passed.");
    return 0;
}
