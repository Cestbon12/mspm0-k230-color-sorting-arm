/* Single PB19 PWM bench. No K230/UART3/bus initialization or motion sequence. */
#include "control.h"
#include <ti/driverlib/dl_uart_main.h>
#include <ti/driverlib/dl_gpio.h>
#include <ti/driverlib/dl_timerg.h>
#include <ti/driverlib/m0p/dl_sysctl.h>
#include <stdio.h>
#include <string.h>

static volatile uint32_t ticks;
static Joint2Control control;
static uint32_t rx_errors, invalid_lines;
static char line[32];
static unsigned used;
static uint8_t discard_line;

void SysTick_Handler(void) { ++ticks; }
static void power_wait(void) { volatile unsigned i; for (i = 0; i < 128; ++i) __NOP(); }
static void pwm_off(void)
{
    /* Reconnect PB19 to a low GPIO even if the counter stops in a high phase. */
    DL_GPIO_clearPins(GPIOB, DL_GPIO_PIN_19);
    DL_GPIO_initDigitalOutput(IOMUX_PINCM45);
    DL_GPIO_enableOutput(GPIOB, DL_GPIO_PIN_19);
    DL_Timer_stopCounter(TIMG8);
    Joint2_Off(&control);
}
static void pwm_set(uint16_t us)
{
    uint8_t starting = !control.active;
    if (us < JOINT2_PWM_MIN_US || us > JOINT2_PWM_MAX_US) return;
    if (starting) {
        DL_Timer_stopCounter(TIMG8);
        DL_Timer_setCaptCompUpdateMethod(TIMG8, DL_TIMER_CC_UPDATE_METHOD_IMMEDIATE, DL_TIMER_CC_1_INDEX);
    }
    /* 1MHz down-counting: LOAD=19999 HIGH; down compare=19999-us LOW. */
    DL_Timer_setCaptureCompareValue(TIMG8, JOINT2_PWM_PERIOD_US - 1U - us, DL_TIMER_CC_1_INDEX);
    if (starting) {
        DL_Timer_setCaptCompUpdateMethod(TIMG8, DL_TIMER_CC_UPDATE_METHOD_ZERO_EVT, DL_TIMER_CC_1_INDEX);
        /* Start from zero while GPIO is held low: next reload starts a full pulse. */
        DL_Timer_setTimerCount(TIMG8, 0);
        DL_GPIO_initPeripheralOutputFunction(IOMUX_PINCM45, IOMUX_PINCM45_PF_TIMG8_CCP1);
        DL_Timer_startCounter(TIMG8);
    }
    (void)Joint2_Set(&control, us, ticks);
}
static void print(const char *text)
{
    uint32_t start = ticks;
    while (*text) {
        while (DL_UART_isTXFIFOFull(UART0)) {
            if ((uint32_t)(ticks - start) >= 50U) return;
        }
        DL_UART_transmitData(UART0, (uint8_t)*text++);
    }
}
static void status(void)
{
    char out[180];
    snprintf(out, sizeof(out), "JOINT2PWM status=%s pin=PB19 us=%u lease_ms=2000 bus=0 k230=0 ms=%lu errors=%lu invalid=%lu\r\n",
        control.active ? "ON" : "OFF", (unsigned)control.pulse_us, (unsigned long)ticks,
        (unsigned long)rx_errors, (unsigned long)invalid_lines);
    print(out);
}
static void execute(const char *text)
{
    uint16_t pulse_us = 0;
    switch (Joint2_Parse(text, &pulse_us)) {
        case JOINT2_PING: print("PONG MSPM0G3507 JOINT2PWM\r\n"); break;
        case JOINT2_HELP:
            print("PING HELP STATUS | JOINT2 1450..1550 | OFF\r\n");
            print("PB19 only; no automatic PWM. Lease 2000ms. 1500us is NOT a calibrated safe pose.\r\n"); break;
        case JOINT2_STATUS: status(); break;
        case JOINT2_OFF: pwm_off(); print("JOINT2 OFF GPIO_LOW (not a power cut)\r\n"); break;
        case JOINT2_SET: pwm_set(pulse_us); print("JOINT2 ACCEPTED\r\n"); status(); break;
        default: ++invalid_lines; print("ERR command/range; send HELP\r\n"); break;
    }
}
static void init(void)
{
    const DL_UART_ClockConfig clock = {DL_UART_CLOCK_BUSCLK, DL_UART_CLOCK_DIVIDE_RATIO_1};
    const DL_UART_Config serial = {DL_UART_MODE_NORMAL, DL_UART_DIRECTION_TX_RX,
        DL_UART_FLOW_CONTROL_NONE, DL_UART_PARITY_NONE, DL_UART_WORD_LENGTH_8_BITS, DL_UART_STOP_BITS_ONE};
    const DL_Timer_ClockConfig timer_clock = {DL_TIMER_CLOCK_BUSCLK, DL_TIMER_CLOCK_DIVIDE_1, 31};
    const DL_Timer_PWMConfig pwm = {JOINT2_PWM_PERIOD_US, DL_TIMER_PWM_MODE_EDGE_ALIGN, false, DL_TIMER_STOP};
    DL_SYSCTL_setMCLKDivider(DL_SYSCTL_MCLK_DIVIDER_DISABLE);
    DL_SYSCTL_setSYSOSCFreq(DL_SYSCTL_SYSOSC_FREQ_BASE);
    DL_SYSCTL_setULPCLKDivider(DL_SYSCTL_ULPCLK_DIV_1);
    DL_GPIO_reset(GPIOA); DL_GPIO_reset(GPIOB);
    DL_GPIO_enablePower(GPIOA); DL_GPIO_enablePower(GPIOB);
    DL_UART_reset(UART0); DL_UART_enablePower(UART0);
    DL_Timer_reset(TIMG8); DL_Timer_enablePower(TIMG8); power_wait();
    DL_Timer_setClockConfig(TIMG8, &timer_clock);
    DL_TimerG_initPWMMode(TIMG8, &pwm);
    DL_Timer_setCCPDirection(TIMG8, DL_TIMER_CC1_OUTPUT);
    DL_Timer_enableClock(TIMG8);
    pwm_off();
    /* Debug UART PA10/PA11, plus PB19 above; PA19/SWD and other servo IOMUX untouched. */
    DL_GPIO_initPeripheralOutputFunction(IOMUX_PINCM21, IOMUX_PINCM21_PF_UART0_TX);
    DL_GPIO_initPeripheralInputFunction(IOMUX_PINCM22, IOMUX_PINCM22_PF_UART0_RX);
    DL_UART_setClockConfig(UART0, &clock); DL_UART_init(UART0, &serial);
    DL_UART_setOversampling(UART0, DL_UART_OVERSAMPLING_RATE_16X);
    DL_UART_setBaudRateDivisor(UART0, 17, 23);
    DL_UART_enableFIFOs(UART0); DL_UART_enable(UART0);
    SysTick_Config(32000000UL / 1000U);
}
int main(void)
{
    uint32_t last_report = 0;
    init();
    print("MSPM0G3507 JOINT2_PWM_TEST v1 | PB19 only | startup PWM OFF\r\n");
    status();
    for (;;) {
        if (Joint2_Expire(&control, ticks)) { pwm_off(); print("JOINT2 LEASE_EXPIRED GPIO_LOW\r\n"); }
        if (!DL_UART_isRXFIFOEmpty(UART0)) {
            uint32_t data = UART0->RXDATA;
            if (data & (DL_UART_ERROR_OVERRUN | DL_UART_ERROR_BREAK | DL_UART_ERROR_PARITY | DL_UART_ERROR_FRAMING)) {
                ++rx_errors; used = 0; discard_line = 1;
            } else {
                uint8_t b = (uint8_t)data;
                if (b == '\n') {
                    if (!discard_line && used) { line[used] = 0; execute(line); }
                    discard_line = 0; used = 0;
                } else if (b != '\r' && !discard_line) {
                    if (b < 32 || b > 126 || used >= sizeof(line) - 1) { used = 0; discard_line = 1; ++invalid_lines; }
                    else line[used++] = (char)b;
                }
            }
        }
        if ((uint32_t)(ticks - last_report) >= 1000U) { last_report = ticks; status(); }
    }
}
