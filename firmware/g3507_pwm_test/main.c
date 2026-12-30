/*
 * MSPM0G3507 Dual-Channel Safe PWM Test Firmware (v1.0)
 *
 * Verified pinout on new MSPM0G3507 core board + TI mspm0g350x.h:
 *   - UART0 (PC CH340 USB): PA10 = TX (PINCM21 PF2), PA11 = RX (PINCM22 PF2, pull-up)
 *   - Base Rotation PWM:    PB18 (PINCM44 PF5 = TIMA1_CCP1), 50 Hz (20000 us)
 *   - Joint 2 Pitch PWM:    PB19 (PINCM45 PF4 = TIMG8_CCP1), 50 Hz (20000 us)
 *   - Untouched / reserved: PA18 (BSL), PA19/PA20 (SWD), PA25/PA26 (unused),
 *                           PA8/PA9 (K230), all other GPIOs left at reset high-Z.
 *
 * Clock: Internal 32 MHz SYSOSC (MCLK = 32 MHz for TIMA1, ULPCLK = 32 MHz for TIMG8 & UART0).
 * Timer tick: prescale=31 (div 32) -> exact 1.000 MHz (1 us/tick).
 * Safety:
 *   - Startup forces PB18 and PB19 to GPIO LOW with both TIMA1 and TIMG8 stopped.
 *   - Zero automatic PWM on boot; explicit BASE/JOINT2 <600..2400> command required.
 *   - Independent 3000 ms auto-OFF lease per channel; OFF immediately forces GPIO LOW.
 *   - PINCHECK runs read-only pull-up/pull-down electrical sanity check on PB18/PB19
 *     when both channels are OFF, catching expansion-board shorts before plugging servos.
 *   - Zero stdio/snprintf, zero dynamic memory, bounded hardware waits.
 */

#include "pwm_control.h"

#include <ti/driverlib/dl_gpio.h>
#include <ti/driverlib/dl_timera.h>
#include <ti/driverlib/dl_timerg.h>
#include <ti/driverlib/dl_uart_main.h>
#include <ti/driverlib/m0p/dl_sysctl.h>

enum {
    CPU_HZ = 32000000UL,
    RX_RING_SIZE = 256U,      /* Natural uint8_t wraparound. */
    ISR_FIFO_DRAIN_MAX = 16U, /* 4x hardware RX FIFO depth; bounds ISR runtime. */
    TX_TIMEOUT_MS = 50U,
    TX_SPIN_CAP = 200000UL,
    TX_BUF_CAP = 192U
};

typedef struct {
    volatile uint8_t data[RX_RING_SIZE];
    volatile uint8_t head;
    volatile uint8_t tail;
    volatile uint8_t gap;
    volatile uint32_t hw_errors;
    volatile uint32_t sw_drops;
} UartRing;

static volatile uint32_t g_ticks_ms;
static UartRing g_u0_rx;
static PwmLine g_pc_line;
static char g_tx_buf[TX_BUF_CAP];
static PwmChannelState g_base;
static PwmChannelState g_joint2;
static uint32_t g_bad_cmds;

static const uint32_t UART_ERR_INT_MASK =
    DL_UART_INTERRUPT_OVERRUN_ERROR |
    DL_UART_INTERRUPT_BREAK_ERROR |
    DL_UART_INTERRUPT_PARITY_ERROR |
    DL_UART_INTERRUPT_FRAMING_ERROR;

static const uint32_t UART_RXDATA_ERR_MASK =
    DL_UART_ERROR_OVERRUN |
    DL_UART_ERROR_BREAK |
    DL_UART_ERROR_PARITY |
    DL_UART_ERROR_FRAMING;

static void short_delay(uint32_t loops)
{
    volatile uint32_t i;
    for (i = 0U; i < loops; ++i) {
        __NOP();
    }
}

void SysTick_Handler(void)
{
    ++g_ticks_ms;
}

void UART0_IRQHandler(void)
{
    uint32_t err = DL_UART_getRawInterruptStatus(UART0, UART_ERR_INT_MASK);
    unsigned count = 0U;

    DL_UART_clearInterruptStatus(UART0, err | DL_UART_INTERRUPT_RX);
    if (err != 0U) {
        ++g_u0_rx.hw_errors;
        g_u0_rx.gap = 1U;
    }

    while (!DL_UART_isRXFIFOEmpty(UART0) && count < ISR_FIFO_DRAIN_MAX) {
        uint32_t word = UART0->RXDATA;
        ++count;
        if ((word & UART_RXDATA_ERR_MASK) != 0U) {
            ++g_u0_rx.hw_errors;
            g_u0_rx.gap = 1U;
        } else {
            uint8_t next = (uint8_t)(g_u0_rx.head + 1U);
            if (next == g_u0_rx.tail) {
                ++g_u0_rx.sw_drops;
                g_u0_rx.gap = 1U;
            } else {
                g_u0_rx.data[g_u0_rx.head] = (uint8_t)(word & 0xFFU);
                g_u0_rx.head = next;
            }
        }
    }
}

static int ring_pop(UartRing *ring, uint8_t *out)
{
    uint32_t primask = __get_PRIMASK();
    int rc = 0;

    __disable_irq();
    if (ring->gap != 0U) {
        ring->tail = ring->head;
        ring->gap = 0U;
        rc = -1;
    } else if (ring->tail != ring->head) {
        *out = ring->data[ring->tail];
        ring->tail = (uint8_t)(ring->tail + 1U);
        rc = 1;
    }
    __set_PRIMASK(primask);
    return rc;
}

static void uart0_write_str(const char *s)
{
    uint32_t start = g_ticks_ms;
    while (*s != '\0') {
        uint32_t spins = 0U;
        while (DL_UART_isTXFIFOFull(UART0)) {
            if ((uint32_t)(g_ticks_ms - start) >= TX_TIMEOUT_MS || ++spins >= TX_SPIN_CAP) {
                return;
            }
        }
        DL_UART_transmitData(UART0, (uint8_t)*s++);
    }
}

static void base_hw_off(void)
{
    DL_GPIO_clearPins(GPIOB, DL_GPIO_PIN_18);
    DL_GPIO_initDigitalOutput(IOMUX_PINCM44);
    DL_GPIO_enableOutput(GPIOB, DL_GPIO_PIN_18);
    DL_Timer_stopCounter(TIMA1);
    pwm_channel_off(&g_base);
}

static void joint2_hw_off(void)
{
    DL_GPIO_clearPins(GPIOB, DL_GPIO_PIN_19);
    DL_GPIO_initDigitalOutput(IOMUX_PINCM45);
    DL_GPIO_enableOutput(GPIOB, DL_GPIO_PIN_19);
    DL_Timer_stopCounter(TIMG8);
    pwm_channel_off(&g_joint2);
}

static int base_hw_set(uint16_t us)
{
    uint8_t starting = (g_base.active == 0U) ? 1U : 0U;
    if (us < PWM_MIN_US || us > PWM_MAX_US) {
        return 0;
    }
    if (starting != 0U) {
        DL_Timer_stopCounter(TIMA1);
        DL_Timer_setCaptCompUpdateMethod(
            TIMA1, DL_TIMER_CC_UPDATE_METHOD_IMMEDIATE, DL_TIMER_CC_1_INDEX);
    }
    /* Edge-aligned down-counting at 1 MHz: LOAD=19999 -> HIGH, CC=19999-us -> LOW. */
    DL_Timer_setCaptureCompareValue(TIMA1, PWM_PERIOD_US - 1U - us, DL_TIMER_CC_1_INDEX);
    if (starting != 0U) {
        DL_Timer_setCaptCompUpdateMethod(
            TIMA1, DL_TIMER_CC_UPDATE_METHOD_ZERO_EVT, DL_TIMER_CC_1_INDEX);
        DL_Timer_setCaptureCompareOutCtl(
            TIMA1, DL_TIMER_CC_OCTL_INIT_VAL_LOW, DL_TIMER_CC_OCTL_INV_OUT_DISABLED,
            DL_TIMER_CC_OCTL_SRC_FUNCVAL, DL_TIMER_CC_1_INDEX);
        DL_Timer_setTimerCount(TIMA1, 0U);
        DL_GPIO_initPeripheralOutputFunction(IOMUX_PINCM44, IOMUX_PINCM44_PF_TIMA1_CCP1);
        DL_Timer_startCounter(TIMA1);
    }
    return pwm_channel_set(&g_base, us, g_ticks_ms);
}

static int joint2_hw_set(uint16_t us)
{
    uint8_t starting = (g_joint2.active == 0U) ? 1U : 0U;
    if (us < PWM_MIN_US || us > PWM_MAX_US) {
        return 0;
    }
    if (starting != 0U) {
        DL_Timer_stopCounter(TIMG8);
        DL_Timer_setCaptCompUpdateMethod(
            TIMG8, DL_TIMER_CC_UPDATE_METHOD_IMMEDIATE, DL_TIMER_CC_1_INDEX);
    }
    DL_Timer_setCaptureCompareValue(TIMG8, PWM_PERIOD_US - 1U - us, DL_TIMER_CC_1_INDEX);
    if (starting != 0U) {
        DL_Timer_setCaptCompUpdateMethod(
            TIMG8, DL_TIMER_CC_UPDATE_METHOD_ZERO_EVT, DL_TIMER_CC_1_INDEX);
        DL_Timer_setCaptureCompareOutCtl(
            TIMG8, DL_TIMER_CC_OCTL_INIT_VAL_LOW, DL_TIMER_CC_OCTL_INV_OUT_DISABLED,
            DL_TIMER_CC_OCTL_SRC_FUNCVAL, DL_TIMER_CC_1_INDEX);
        DL_Timer_setTimerCount(TIMG8, 0U);
        DL_GPIO_initPeripheralOutputFunction(IOMUX_PINCM45, IOMUX_PINCM45_PF_TIMG8_CCP1);
        DL_Timer_startCounter(TIMG8);
    }
    return pwm_channel_set(&g_joint2, us, g_ticks_ms);
}

static void print_status(void)
{
    uint32_t now = g_ticks_ms;
    size_t p = 0U;

    p = pwm_buf_append_str(g_tx_buf, sizeof(g_tx_buf), p, "STATUS base_pb18=");
    p = pwm_buf_append_str(g_tx_buf, sizeof(g_tx_buf), p, g_base.active ? "ON" : "OFF");
    p = pwm_buf_append_str(g_tx_buf, sizeof(g_tx_buf), p, "(");
    p = pwm_buf_append_u32(g_tx_buf, sizeof(g_tx_buf), p, g_base.pulse_us);
    p = pwm_buf_append_str(g_tx_buf, sizeof(g_tx_buf), p, "us,rem=");
    p = pwm_buf_append_u32(g_tx_buf, sizeof(g_tx_buf), p, pwm_channel_remaining_ms(&g_base, now));
    p = pwm_buf_append_str(g_tx_buf, sizeof(g_tx_buf), p, "ms) j2_pb19=");
    p = pwm_buf_append_str(g_tx_buf, sizeof(g_tx_buf), p, g_joint2.active ? "ON" : "OFF");
    p = pwm_buf_append_str(g_tx_buf, sizeof(g_tx_buf), p, "(");
    p = pwm_buf_append_u32(g_tx_buf, sizeof(g_tx_buf), p, g_joint2.pulse_us);
    p = pwm_buf_append_str(g_tx_buf, sizeof(g_tx_buf), p, "us,rem=");
    p = pwm_buf_append_u32(g_tx_buf, sizeof(g_tx_buf), p, pwm_channel_remaining_ms(&g_joint2, now));
    p = pwm_buf_append_str(g_tx_buf, sizeof(g_tx_buf), p, "ms) ms=");
    p = pwm_buf_append_u32(g_tx_buf, sizeof(g_tx_buf), p, now);
    p = pwm_buf_append_str(g_tx_buf, sizeof(g_tx_buf), p, " err=");
    p = pwm_buf_append_u32(g_tx_buf, sizeof(g_tx_buf), p, g_u0_rx.hw_errors);
    p = pwm_buf_append_str(g_tx_buf, sizeof(g_tx_buf), p, " drop=");
    p = pwm_buf_append_u32(g_tx_buf, sizeof(g_tx_buf), p, g_u0_rx.sw_drops);
    p = pwm_buf_append_str(g_tx_buf, sizeof(g_tx_buf), p, " bad=");
    p = pwm_buf_append_u32(g_tx_buf, sizeof(g_tx_buf), p, g_bad_cmds);
    p = pwm_buf_append_str(g_tx_buf, sizeof(g_tx_buf), p, "\r\n");
    uart0_write_str(g_tx_buf);
}

static void check_one_pin(uint32_t pincm, uint32_t pin_mask, uint32_t *pu, uint32_t *pd)
{
    DL_GPIO_disableOutput(GPIOB, pin_mask);
    DL_GPIO_initDigitalInputFeatures(
        pincm,
        DL_GPIO_INVERSION_DISABLE,
        DL_GPIO_RESISTOR_PULL_UP,
        DL_GPIO_HYSTERESIS_DISABLE,
        DL_GPIO_WAKEUP_DISABLE);
    short_delay(4096U);
    *pu = (DL_GPIO_readPins(GPIOB, pin_mask) != 0U) ? 1U : 0U;

    DL_GPIO_initDigitalInputFeatures(
        pincm,
        DL_GPIO_INVERSION_DISABLE,
        DL_GPIO_RESISTOR_PULL_DOWN,
        DL_GPIO_HYSTERESIS_DISABLE,
        DL_GPIO_WAKEUP_DISABLE);
    short_delay(4096U);
    *pd = (DL_GPIO_readPins(GPIOB, pin_mask) != 0U) ? 1U : 0U;
}

static void run_pincheck(void)
{
    uint32_t b18_pu = 0U, b18_pd = 0U;
    uint32_t b19_pu = 0U, b19_pd = 0U;
    size_t p = 0U;

    if (g_base.active != 0U || g_joint2.active != 0U) {
        uart0_write_str("ERR PINCHECK requires both PWM channels OFF\r\n");
        return;
    }

    check_one_pin(IOMUX_PINCM44, DL_GPIO_PIN_18, &b18_pu, &b18_pd);
    base_hw_off();
    check_one_pin(IOMUX_PINCM45, DL_GPIO_PIN_19, &b19_pu, &b19_pd);
    joint2_hw_off();

    p = pwm_buf_append_str(g_tx_buf, sizeof(g_tx_buf), p, "PINCHECK PB18(PU=");
    p = pwm_buf_append_u32(g_tx_buf, sizeof(g_tx_buf), p, b18_pu);
    p = pwm_buf_append_str(g_tx_buf, sizeof(g_tx_buf), p, ",PD=");
    p = pwm_buf_append_u32(g_tx_buf, sizeof(g_tx_buf), p, b18_pd);
    p = pwm_buf_append_str(g_tx_buf, sizeof(g_tx_buf), p, ") PB19(PU=");
    p = pwm_buf_append_u32(g_tx_buf, sizeof(g_tx_buf), p, b19_pu);
    p = pwm_buf_append_str(g_tx_buf, sizeof(g_tx_buf), p, ",PD=");
    p = pwm_buf_append_u32(g_tx_buf, sizeof(g_tx_buf), p, b19_pd);
    p = pwm_buf_append_str(g_tx_buf, sizeof(g_tx_buf), p, ") expected=(PU=1,PD=0 when unplugged)\r\n");
    uart0_write_str(g_tx_buf);
}

static void handle_command(const char *line)
{
    uint16_t us = 0U;
    switch (pwm_parse_cmd(line, &us)) {
        case PWM_CMD_PING:
            uart0_write_str("PONG MSPM0G3507 PWM_TEST v1.0\r\n");
            break;
        case PWM_CMD_HELP:
            uart0_write_str("CMDS: PING | STATUS | PINCHECK | BASE <600..2400|OFF> | JOINT2 <600..2400|OFF> | OFF\r\n");
            uart0_write_str("SAFE: PB18(TIMA1_CCP1) & PB19(TIMG8_CCP1), 50Hz, startup GPIO_LOW, 3000ms auto-OFF lease.\r\n");
            break;
        case PWM_CMD_STATUS:
            print_status();
            break;
        case PWM_CMD_PINCHECK:
            run_pincheck();
            break;
        case PWM_CMD_ALL_OFF:
            base_hw_off();
            joint2_hw_off();
            uart0_write_str("OK ALL_OFF GPIO_LOW\r\n");
            print_status();
            break;
        case PWM_CMD_BASE_OFF:
            base_hw_off();
            uart0_write_str("OK BASE_OFF GPIO_LOW\r\n");
            print_status();
            break;
        case PWM_CMD_JOINT2_OFF:
            joint2_hw_off();
            uart0_write_str("OK JOINT2_OFF GPIO_LOW\r\n");
            print_status();
            break;
        case PWM_CMD_BASE_SET:
            (void)base_hw_set(us);
            uart0_write_str("OK BASE_SET\r\n");
            print_status();
            break;
        case PWM_CMD_JOINT2_SET:
            (void)joint2_hw_set(us);
            uart0_write_str("OK JOINT2_SET\r\n");
            print_status();
            break;
        default:
            ++g_bad_cmds;
            uart0_write_str("ERR bad cmd or range (600..2400); send HELP\r\n");
            break;
    }
}

static void hw_init(void)
{
    const DL_UART_ClockConfig u0_clk = {
        DL_UART_CLOCK_BUSCLK,
        DL_UART_CLOCK_DIVIDE_RATIO_1
    };
    const DL_UART_Config u0_cfg = {
        DL_UART_MODE_NORMAL,
        DL_UART_DIRECTION_TX_RX,
        DL_UART_FLOW_CONTROL_NONE,
        DL_UART_PARITY_NONE,
        DL_UART_WORD_LENGTH_8_BITS,
        DL_UART_STOP_BITS_ONE
    };
    const DL_Timer_ClockConfig tim_clk = {
        DL_TIMER_CLOCK_BUSCLK,
        DL_TIMER_CLOCK_DIVIDE_1,
        31U /* 32 MHz / (31 + 1) = 1.000 MHz (1 us/tick) */
    };
    const DL_Timer_PWMConfig pwm_cfg = {
        PWM_PERIOD_US,
        DL_TIMER_PWM_MODE_EDGE_ALIGN,
        false,
        DL_TIMER_STOP
    };

    /* 32 MHz SYSOSC -> MCLK = 32 MHz, ULPCLK = 32 MHz */
    DL_SYSCTL_setMCLKDivider(DL_SYSCTL_MCLK_DIVIDER_DISABLE);
    DL_SYSCTL_setSYSOSCFreq(DL_SYSCTL_SYSOSC_FREQ_BASE);
    DL_SYSCTL_setULPCLKDivider(DL_SYSCTL_ULPCLK_DIV_1);

    DL_GPIO_reset(GPIOA);
    DL_GPIO_reset(GPIOB);
    DL_GPIO_enablePower(GPIOA);
    DL_GPIO_enablePower(GPIOB);

    DL_UART_reset(UART0);
    DL_UART_enablePower(UART0);

    DL_Timer_reset(TIMA1);
    DL_Timer_enablePower(TIMA1);
    DL_Timer_reset(TIMG8);
    DL_Timer_enablePower(TIMG8);
    short_delay(128U);

    /* Configure TIMA1 (PB18) and TIMG8 (PB19), keeping both stopped and pins GPIO LOW. */
    DL_Timer_setClockConfig(TIMA1, &tim_clk);
    DL_TimerA_initPWMMode(TIMA1, &pwm_cfg);
    DL_Timer_setCCPDirection(TIMA1, DL_TIMER_CC1_OUTPUT);
    DL_Timer_enableClock(TIMA1);

    DL_Timer_setClockConfig(TIMG8, &tim_clk);
    DL_TimerG_initPWMMode(TIMG8, &pwm_cfg);
    DL_Timer_setCCPDirection(TIMG8, DL_TIMER_CC1_OUTPUT);
    DL_Timer_enableClock(TIMG8);

    base_hw_off();
    joint2_hw_off();

    /* UART0 on PA10 (TX) / PA11 (RX with pull-up). PA18/PA19/PA20/PA25/PA26 untouched. */
    DL_GPIO_initPeripheralOutputFunction(IOMUX_PINCM21, IOMUX_PINCM21_PF_UART0_TX);
    DL_GPIO_initPeripheralInputFunctionFeatures(
        IOMUX_PINCM22,
        IOMUX_PINCM22_PF_UART0_RX,
        DL_GPIO_INVERSION_DISABLE,
        DL_GPIO_RESISTOR_PULL_UP,
        DL_GPIO_HYSTERESIS_DISABLE,
        DL_GPIO_WAKEUP_DISABLE);

    DL_UART_setClockConfig(UART0, &u0_clk);
    DL_UART_init(UART0, &u0_cfg);
    DL_UART_setOversampling(UART0, DL_UART_OVERSAMPLING_RATE_16X);
    DL_UART_setBaudRateDivisor(UART0, 17U, 23U); /* 115200 @ 32 MHz */
    DL_UART_enableFIFOs(UART0);
    DL_UART_setRXFIFOThreshold(UART0, DL_UART_RX_FIFO_LEVEL_ONE_ENTRY);
    DL_UART_clearInterruptStatus(UART0, UART_ERR_INT_MASK | DL_UART_INTERRUPT_RX);
    DL_UART_enableInterrupt(UART0, UART_ERR_INT_MASK | DL_UART_INTERRUPT_RX);
    DL_UART_enable(UART0);

    pwm_line_reset(&g_pc_line);
    SysTick_Config(CPU_HZ / 1000U);
    NVIC_SetPriority(UART0_INT_IRQn, 1U);
    NVIC_ClearPendingIRQ(UART0_INT_IRQn);
    NVIC_EnableIRQ(UART0_INT_IRQn);
}

int main(void)
{
    hw_init();
    uart0_write_str("\r\nMSPM0G3507 PWM_TEST v1.0 | PB18=BASE PB19=JOINT2 | startup GPIO_LOW\r\n");
    print_status();

    for (;;) {
        uint8_t byte = 0U;
        unsigned budget = 0U;

        if (pwm_channel_check_expire(&g_base, g_ticks_ms) != 0) {
            base_hw_off();
            uart0_write_str("EVT BASE_LEASE_EXPIRED GPIO_LOW\r\n");
        }
        if (pwm_channel_check_expire(&g_joint2, g_ticks_ms) != 0) {
            joint2_hw_off();
            uart0_write_str("EVT JOINT2_LEASE_EXPIRED GPIO_LOW\r\n");
        }

        while (budget < 64U) {
            int rc = ring_pop(&g_u0_rx, &byte);
            int lrc;
            if (rc == 0) {
                break;
            }
            ++budget;
            if (rc < 0) {
                pwm_line_reset(&g_pc_line);
                continue;
            }
            lrc = pwm_line_push(&g_pc_line, byte);
            if (lrc > 0) {
                handle_command(g_pc_line.buf);
                pwm_line_reset(&g_pc_line);
            } else if (lrc < 0) {
                ++g_bad_cmds;
                uart0_write_str("ERR line too long\r\n");
            }
        }
    }
}
