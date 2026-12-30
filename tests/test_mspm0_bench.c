#include <assert.h>
#include <setjmp.h>

/* Run the target application loop against virtual GPIO and UART entry points. */
#define main RunMspm0Bench
#include "../firmware/src/main.c"
#undef main

static jmp_buf end_of_simulation;
static uint32_t sim_time;
static unsigned boot_count, pwm_off_calls;
static char transcript[4096];
static const char *input;

void Board_Init(void) { ++boot_count; }
uint32_t Board_Millis(void) { return sim_time; }
void Board_PWMOff(void) { ++pwm_off_calls; }

int Board_PWM(uint16_t base, uint16_t second)
{
    (void)base;
    (void)second;
    assert(0 && "The first-boot application requested active PWM.");
    return 0;
}

int Board_Write(unsigned port, const uint8_t *data, unsigned length)
{
    (void)port;
    (void)data;
    (void)length;
    assert(0 && "The first-boot application attempted a BusLinker write.");
    return 0;
}

void Board_Print(const char *text)
{
    size_t used = strlen(transcript);
    assert(used + strlen(text) < sizeof(transcript));
    strcpy(transcript + used, text);
}

static void enqueue_vision_frame(void)
{
    char body[80], wire[96];
    unsigned checksum = 0;
    const char *target = sim_time <= 200 ? "-1,-1,0" : "320,240,5120";
    int count = snprintf(body, sizeof(body), "T,%u,90,90,%s,-1,-1,0,-1,-1,0",
                         (unsigned)(sim_time / 100), target);
    for (int i = 0; i < count; ++i) checksum ^= (uint8_t)body[i];
    count = snprintf(wire, sizeof(wire), "@%s*%02X\r\n", body, checksum);
    for (int i = 0; i < count; ++i) K230_IRQHandler((uint8_t)wire[i]);
}

int Board_Read(unsigned port, uint8_t *byte)
{
    if (port == PORT_DEBUG) {
        if (!*input) return 0;
        *byte = (uint8_t)*input++;
        return 1;
    }
    assert(port == PORT_BUS);
    sim_time += 100;
    if (sim_time <= 500) enqueue_vision_frame();
    if (sim_time == 500) input = "FLOW\r\nSTART VISION\r\n";
    if (sim_time == 600) input = "START VISION\r\n";
    if (sim_time == 7600) input = "RESET\r\nSTART VISION\r\nDISARM\r\n";
    if (sim_time == 7700) longjmp(end_of_simulation, 1);
    return 0;
}

int main(void)
{
    input = "PING\r\nSTATUS\r\nARM\r\nPWM 1500 1500\r\nREAD 1\r\nMOVE 1 500 1000\r\nSTART VISION\r\n";
    if (setjmp(end_of_simulation) == 0) RunMspm0Bench();
    assert(boot_count == 1 && pwm_off_calls == 1);
    assert(strstr(transcript, "robot bench v2.3"));
    assert(strstr(transcript, "PONG MSPM0G3507"));
    assert(strstr(transcript, "motion=0 armed=0 bus=0"));
    assert(strstr(transcript, "ERR motion disabled"));
    assert(strstr(transcript, "ERR not armed"));
    assert(strstr(transcript, "ERR bus protocol/wiring not confirmed"));
    assert(strstr(transcript, "ERR motion/bus locked"));
    assert(strstr(transcript, "ERR DRY VISION_NOT_READY"));
    assert(strstr(transcript, "VISION ready=1 color=RED empty=2 stable=3"));
    assert(strstr(transcript, "DRY DONE state=DONE color=RED bin=LEFT"));
    assert(strstr(transcript, "DRY RESET state=IDLE"));
    puts("PASS: MSPM0 application loop and virtual UART, no PWM requests or BusLinker writes");
    return 0;
}
