#include "board.h"
#include "hiwonder_bus.h"
#include "k230_protocol.h"
#include "robot_console.h"
#include "robot_stm32.h"
#include <stdio.h>
#include <string.h>

#define NO_BUS_REQUEST 255U
static RobotConsole robot;
static BusParser bus;
static uint8_t pending_id, armed;
static uint32_t read_ms, arm_ms, report_ms;
static char line[64];
static unsigned used;
static uint8_t discard;

static void print_event(void *context, const char *text)
{
    (void)context;
    Board_Print(text);
}

static void disarm(void)
{
    Board_PWMOff();
    armed = 0;
}

static void status(void)
{
    char text[164];
    uint32_t now = Board_Millis();
    int8_t target = K230_PickTarget(now);
    snprintf(text, sizeof(text),
        "STATUS ms=%lu online=%u seq=%u target=%s ok=%lu bad=%lu drop=%lu armed=%u pwm=%u\r\n",
        (unsigned long)now, (unsigned)K230_Online(now), (unsigned)g_vision.seq,
        K230_ColorName((uint8_t)target), (unsigned long)g_vision.frames_ok,
        (unsigned long)g_vision.frames_bad, (unsigned long)g_vision.rx_dropped,
        (unsigned)armed, Stm32_ActivePWM());
    Board_Print(text);
    if (target >= 0) {
        const K230_Slot *slot = &g_vision.slot[(unsigned)target];
        snprintf(text, sizeof(text), "TARGET x=%d y=%d pixels=%lu\r\n",
                 (int)slot->cx, (int)slot->cy, (unsigned long)slot->px);
        Board_Print(text);
    }
}

static int number(const char *p, unsigned max, unsigned *out)
{
    unsigned n = 0;
    if (!*p) return 0;
    while (*p) {
        if (*p < '0' || *p > '9') return 0;
        n = n * 10U + (unsigned)(*p++ - '0');
        if (n > max) return 0;
    }
    *out = n;
    return 1;
}

static void test_pwm(unsigned axis, const char *arg)
{
    unsigned width;
    if (!armed) { Board_Print("ERR send ARM first\r\n"); return; }
    if (!number(arg, STM32_PWM_MAX_US, &width) || width < STM32_PWM_MIN_US) {
        Board_Print("ERR pulse range 1450..1550 us\r\n");
        return;
    }
    if (!Board_PWM(axis == 1U ? (uint16_t)width : 0U, axis == 2U ? (uint16_t)width : 0U)) {
        Board_Print("ERR another PWM joint is active; OFF then ARM\r\n");
        return;
    }
    arm_ms = Board_Millis();
    Board_Print(axis == 1U ? "OK BASE PA6\r\n" : "OK JOINT2 PA7\r\n");
}

static void read_position(const char *arg)
{
    uint8_t frame[BUS_PACKET_MAX];
    unsigned id;
    uint8_t len;
    if (!number(arg, 253U, &id)) { Board_Print("ERR use one servo ID 0..253\r\n"); return; }
    if (pending_id != NO_BUS_REQUEST) { Board_Print("ERR read pending\r\n"); return; }
    len = Bus_Build(frame, (uint8_t)id, BUS_POS_READ, 0, 0);
    if (!Board_Write(PORT_BUS, frame, len)) { Board_Print("ERR bus TX\r\n"); return; }
    pending_id = (uint8_t)id;
    read_ms = Board_Millis();
}

static void command(const char *s)
{
    if (!strcmp(s, "PING")) Board_Print("PONG STM32F103C8T6\r\n");
    else if (!strcmp(s, "STATUS")) status();
    else if (!strcmp(s, "OFF") || !strcmp(s, "DISARM")) {
        disarm();
        Board_Print("OK DISARMED PWM OFF\r\n");
    } else if (!strcmp(s, "ARM")) {
        if (robot.flow.state != WF_IDLE) { Board_Print("ERR return dry run to IDLE first\r\n"); return; }
        armed = 1;
        arm_ms = Board_Millis();
        Board_Print("ARMED 10s; PWM starts only on a joint command\r\n");
    } else if (!strncmp(s, "BASE ", 5)) test_pwm(1, s + 5);
    else if (!strncmp(s, "JOINT2 ", 7)) test_pwm(2, s + 7);
    else if (!strncmp(s, "READ ", 5)) read_position(s + 5);
    else if (!strcmp(s, "JOINTS")) {
        Board_Print("BASE=TIM3_CH1 PA6; JOINT2=TIM3_CH2 PA7; UPPER1..3=BusLinker (IDs unconfirmed)\r\n");
    } else if (!strcmp(s, "POSES")) {
        Board_Print("READY APPROACH GRIP LIFT PLACE_RED PLACE_GREEN PLACE_BLUE RELEASE: UNCALIBRATED\r\n");
    } else if (!strcmp(s, "HELP")) {
        Board_Print("PING STATUS JOINTS POSES | ARM | BASE us | JOINT2 us | OFF | READ id\r\n");
        Board_Print("PWM one joint: 1450..1550 us, 2s per command. Bus: unicast position query only.\r\n");
        RobotConsole_Help(&robot);
    } else if (RobotConsole_IsCommand(s)) {
        if (armed && strcmp(s, "FLOW")) { Board_Print("ERR send OFF before dry run\r\n"); return; }
        (void)RobotConsole_Command(&robot, s, Board_Millis());
    } else Board_Print("ERR unknown command; send HELP\r\n");
}

static void poll_debug(void)
{
    unsigned budget;
    int result;
    uint8_t b;
    for (budget = 0; budget < sizeof(line); ++budget) {
        result = Board_Read(PORT_DEBUG, &b);
        if (!result) break;
        if (result < 0) { used = 0; discard = 1; disarm(); continue; }
        if (b == '\n' || b == '\r') {
            if (!discard && used) { line[used] = 0; command(line); }
            used = 0; discard = 0;
        } else if (!discard) {
            if (b < 32 || b > 126 || used >= sizeof(line) - 1U) { used = 0; discard = 1; }
            else line[used++] = (char)b;
        }
    }
}

static void poll_bus(void)
{
    uint8_t b;
    int result;
    unsigned budget;
    uint32_t now = Board_Millis();
    if (pending_id != NO_BUS_REQUEST && (uint32_t)(now - read_ms) >= 100U) {
        pending_id = NO_BUS_REQUEST;
        Board_Print("ERR position timeout\r\n");
    }
    for (budget = 0; budget < 128U; ++budget) {
        result = Board_Read(PORT_BUS, &b);
        if (!result) break;
        if (result < 0) { bus.used = 0; continue; }
        if (Bus_Feed(&bus, b, now) && bus.id == pending_id &&
            bus.command == BUS_POS_READ && bus.parameter_count == 2) {
            char text[60];
            int16_t pos = (int16_t)((uint16_t)bus.parameters[0] | ((uint16_t)bus.parameters[1] << 8));
            snprintf(text, sizeof(text), "POSITION id=%u raw=%d\r\n", (unsigned)bus.id, (int)pos);
            pending_id = NO_BUS_REQUEST;
            Board_Print(text);
        }
    }
}

void Stm32Console_Init(void)
{
    armed = 0;
    pending_id = NO_BUS_REQUEST;
    RobotConsole_Init(&robot, print_event, 0);
    Board_Print("STM32F103C8T6 robot bench v1 | UART 115200 8N1 | PWM OFF\r\n");
    Board_Print("USART1=console USART2=K230 USART3=BusLinker. Send HELP.\r\n");
}

void Stm32Console_Poll(void)
{
    uint32_t now = Board_Millis();
    if (armed && (uint32_t)(now - arm_ms) >= STM32_ARM_WINDOW_MS) disarm();
    K230_Poll(now);
    poll_bus();
    poll_debug();
    Workflow_Poll(&robot.flow, Board_Millis());
    if ((uint32_t)(now - report_ms) >= 1000U) { report_ms = now; status(); }
}
