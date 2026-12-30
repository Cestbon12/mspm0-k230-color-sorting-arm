/*
 * MSPM0G3507 Autonomous Tabletop Scan + Visual-Servo + 3-Point Reach Arm Sorter (v2.17)
 *
 * Full hardware-verified zero-conflict pinout (new MSPM0G3507 core board):
 *   - UART0 (PC USB-C CH340, COM8): PA10 = TX (PINCM21 PF2), PA11 = RX (PINCM22 PF2, PU)
 *   - UART1 (K230 Vision):          PA8  = TX (PINCM19 PF2), PA9  = RX (PINCM20 PF2, PU)
 *   - UART3 (Bus Servos ID 1/2/3):  PB2  = TX-HD (PINCM15 PF2, Hi-Z when idle), PB3 = RX (PINCM16 PF2, PU)
 *   - PWM Base Rotation (25kg):     PB18 = TIMA1_CCP1 (PINCM44 PF5, 50 Hz edge-aligned)
 *   - PWM Lower Arm Pitch (25kg):   PA12 = TIMG0_CCP0 (PINCM34 PF4, 50 Hz edge-aligned)
 *   - ToF Laser (VL53L0X 0x29):     PA15 = SCL (PINCM37 OD), PA16 = SDA (PINCM38 OD)
 *   - Reserved / untouched:         PA18 (BSL), PA19/PA20 (SWD), PA25/PA26 (damaged), PB19, PB17.
 *
 * New in v2.0:
 *   - High-point autonomous tabletop pan sweep across [scan_min..scan_max] looking for R/G/B blocks.
 *   - Closed-loop Base visual centering using K230 cx -> cx_target +/- cx_tol.
 *   - 3-point NEAR/MID/FAR cy -> (arm_us, id1, id2) piecewise-linear reach interpolation for
 *     grasping blocks placed anywhere on the tabletop, tunable live via SETREACH / VISCFG.
 *   - FIND runs one full Scan -> Center -> Solve -> Pick -> High-Lift -> Drop -> Return cycle;
 *     AUTO ON runs FIND continuously with ESTOP checked every 10 ms.
 */

#include "sorter_logic.h"
#include "../g3507_bus_test/bus_protocol.h"
#include "../g3507_tof_test/tof_driver.h"

#include <ti/driverlib/dl_gpio.h>
#include <ti/driverlib/dl_timera.h>
#include <ti/driverlib/dl_timerg.h>
#include <ti/driverlib/dl_uart_main.h>
#include <ti/driverlib/m0p/dl_sysctl.h>

enum {
    CPU_HZ = 32000000UL,
    RX_RING_SIZE = 256U,
    ISR_FIFO_DRAIN_MAX = 16U,
    TX_TIMEOUT_MS = 50U,
    TX_SPIN_CAP = 200000UL,
    BUS_REPLY_TIMEOUT_MS = 120U,
    I2C_HALF_BIT_LOOPS = 42U,
    I2C_STRETCH_SPIN_CAP = 20000U,
    TX_BUF_CAP = 240U,
    AUTO_COOLDOWN_MS = 180U,
    AUTO_IDLE_WATCH_MS = 600U,
    SCAN_STEP_US = 150U,
    SCAN_MAX_STOPS = 12U,
    ALIGN_MAX_ITERS = 10U,
    LOOKUP_ID2_OFFSET = 75U,
    LOOKUP_ARM_DELTA = 120U,
    LOOKUP_ID1_DELTA = 30U
};

#define TOF_SCL_PINCM   IOMUX_PINCM37
#define TOF_SDA_PINCM   IOMUX_PINCM38
#define TOF_SCL_MASK    DL_GPIO_PIN_15
#define TOF_SDA_MASK    DL_GPIO_PIN_16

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
static UartRing g_u1_rx;
static UartRing g_u3_rx;
static LineBuf g_pc_line;
static K230LineBuf g_k230_line;
static K230State g_k230;
static BusRxParser g_bus_parser;
static TofDevice g_tof;
static ArmPose g_poses[POSE_COUNT];
static ReachPoint g_reach[REACH_POINT_COUNT];
static VisionConfig g_viscfg;
static char g_tx_buf[TX_BUF_CAP];

static uint8_t g_enabled;
static uint8_t g_auto_mode;
static uint8_t g_abort_req;
static uint8_t g_bus_on;
static uint8_t g_i2c_on;
static uint8_t g_base_on;
static uint8_t g_arm_on;
static uint16_t g_base_us = 1600U;
static uint16_t g_arm_us = 1650U;
static uint16_t g_tof_gate_min;
static uint16_t g_tof_gate_max;
static uint32_t g_auto_cooldown_until;
static uint32_t g_sort_count;
static uint32_t g_bad_cmds;
static uint8_t g_align_fail_streak;
static SortColor g_last_pick_color;
static uint16_t g_last_pick_base;
static int16_t g_last_pick_cy;
static uint8_t g_same_spot_retry;
static uint8_t g_drop_slot[3];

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

static void delay_ms(uint32_t ms)
{
    uint32_t start = g_ticks_ms;
    uint32_t spins = 0U;
    while ((uint32_t)(g_ticks_ms - start) < ms && ++spins < 600000UL) {
        __NOP();
    }
}

void SysTick_Handler(void) { ++g_ticks_ms; }

static void uart_isr_drain(UART_Regs *u, UartRing *ring, uint8_t flush_on_err)
{
    uint32_t err = DL_UART_getRawInterruptStatus(u, UART_ERR_INT_MASK);
    unsigned count = 0U;

    DL_UART_clearInterruptStatus(u, err | DL_UART_INTERRUPT_RX);
    if (err != 0U) {
        ++ring->hw_errors;
        if (flush_on_err != 0U) { ring->gap = 1U; }
    }

    while (!DL_UART_isRXFIFOEmpty(u) && count < ISR_FIFO_DRAIN_MAX) {
        uint32_t word = u->RXDATA;
        ++count;
        if ((word & UART_RXDATA_ERR_MASK) != 0U) {
            ++ring->hw_errors;
            if (flush_on_err != 0U) { ring->gap = 1U; }
        } else {
            uint8_t next = (uint8_t)(ring->head + 1U);
            if (next == ring->tail) {
                ++ring->sw_drops;
                ring->gap = 1U;
            } else {
                ring->data[ring->head] = (uint8_t)(word & 0xFFU);
                ring->head = next;
            }
        }
    }
}

void UART0_IRQHandler(void) { uart_isr_drain(UART0, &g_u0_rx, 1U); }
void UART1_IRQHandler(void) { uart_isr_drain(UART1, &g_u1_rx, 1U); }
void UART3_IRQHandler(void) { uart_isr_drain(UART3, &g_u3_rx, 0U); }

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

static void ring_flush(UartRing *ring)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    ring->tail = ring->head;
    ring->gap = 0U;
    __set_PRIMASK(primask);
}

static void u0_str(const char *s)
{
    uint32_t start = g_ticks_ms;
    while (*s != '\0') {
        uint32_t spins = 0U;
        while (DL_UART_isTXFIFOFull(UART0)) {
            if ((uint32_t)(g_ticks_ms - start) >= TX_TIMEOUT_MS || ++spins >= TX_SPIN_CAP) {
                return;
            }
        }
        DL_UART_transmitData(UART0, (uint8_t)(*s++));
    }
}

/* ==================== Dual-Channel PWM: PB18 (TIMA1_CCP1) & PA12 (TIMG0_CCP0) ==================== */

static void base_pwm_off(void)
{
    DL_GPIO_clearPins(GPIOB, DL_GPIO_PIN_18);
    DL_GPIO_initDigitalOutput(IOMUX_PINCM44);
    DL_GPIO_enableOutput(GPIOB, DL_GPIO_PIN_18);
    DL_Timer_stopCounter(TIMA1);
    g_base_on = 0U;
}

static void arm_pwm_off(void)
{
    DL_GPIO_clearPins(GPIOA, DL_GPIO_PIN_12);
    DL_GPIO_initDigitalOutput(IOMUX_PINCM34);
    DL_GPIO_enableOutput(GPIOA, DL_GPIO_PIN_12);
    DL_Timer_stopCounter(TIMG0);
    g_arm_on = 0U;
}

static int base_pwm_set(uint16_t us)
{
    uint8_t starting = (g_base_on == 0U) ? 1U : 0U;
    if (us < PWM_SAFE_MIN_US || us > PWM_SAFE_MAX_US) { return 0; }
    if (starting != 0U) {
        DL_Timer_stopCounter(TIMA1);
        DL_Timer_setCaptCompUpdateMethod(TIMA1, DL_TIMER_CC_UPDATE_METHOD_IMMEDIATE, DL_TIMER_CC_1_INDEX);
    }
    DL_Timer_setCaptureCompareValue(TIMA1, PWM_PERIOD_US - 1U - us, DL_TIMER_CC_1_INDEX);
    if (starting != 0U) {
        DL_Timer_setCaptCompUpdateMethod(TIMA1, DL_TIMER_CC_UPDATE_METHOD_ZERO_EVT, DL_TIMER_CC_1_INDEX);
        DL_Timer_setCaptureCompareOutCtl(
            TIMA1, DL_TIMER_CC_OCTL_INIT_VAL_LOW, DL_TIMER_CC_OCTL_INV_OUT_DISABLED,
            DL_TIMER_CC_OCTL_SRC_FUNCVAL, DL_TIMER_CC_1_INDEX);
        DL_Timer_setTimerCount(TIMA1, 0U);
        DL_GPIO_initPeripheralOutputFunction(IOMUX_PINCM44, IOMUX_PINCM44_PF_TIMA1_CCP1);
        DL_Timer_startCounter(TIMA1);
        g_base_on = 1U;
    }
    g_base_us = us;
    return 1;
}

static int arm_pwm_set(uint16_t us)
{
    uint8_t starting = (g_arm_on == 0U) ? 1U : 0U;
    if (us < ARM_SAFE_MIN_US || us > ARM_SAFE_MAX_US) { return 0; }
    if (starting != 0U) {
        DL_Timer_stopCounter(TIMG0);
        DL_Timer_setCaptCompUpdateMethod(TIMG0, DL_TIMER_CC_UPDATE_METHOD_IMMEDIATE, DL_TIMER_CC_0_INDEX);
    }
    DL_Timer_setCaptureCompareValue(TIMG0, PWM_PERIOD_US - 1U - us, DL_TIMER_CC_0_INDEX);
    if (starting != 0U) {
        DL_Timer_setCaptCompUpdateMethod(TIMG0, DL_TIMER_CC_UPDATE_METHOD_ZERO_EVT, DL_TIMER_CC_0_INDEX);
        DL_Timer_setCaptureCompareOutCtl(
            TIMG0, DL_TIMER_CC_OCTL_INIT_VAL_LOW, DL_TIMER_CC_OCTL_INV_OUT_DISABLED,
            DL_TIMER_CC_OCTL_SRC_FUNCVAL, DL_TIMER_CC_0_INDEX);
        DL_Timer_setTimerCount(TIMG0, 0U);
        DL_GPIO_initPeripheralOutputFunction(IOMUX_PINCM34, IOMUX_PINCM34_PF_TIMG0_CCP0);
        DL_Timer_startCounter(TIMG0);
        g_arm_on = 1U;
    }
    g_arm_us = us;
    return 1;
}

/* ==================== UART3 Half-Duplex Bus Servos (PB2=TX-HD, PB3=RX) ==================== */

static void bus_hw_off(void)
{
    if (g_bus_on != 0U) {
        NVIC_DisableIRQ(UART3_INT_IRQn);
        DL_UART_disable(UART3);
    }
    IOMUX->SECCFG.PINCM[IOMUX_PINCM15] = IOMUX_PINCM15_PF_UNCONNECTED;
    IOMUX->SECCFG.PINCM[IOMUX_PINCM16] = IOMUX_PINCM16_PF_UNCONNECTED;
    g_bus_on = 0U;
}

static void bus_hw_on(void)
{
    const DL_UART_ClockConfig clk = {DL_UART_CLOCK_BUSCLK, DL_UART_CLOCK_DIVIDE_RATIO_1};
    const DL_UART_Config cfg = {
        DL_UART_MODE_NORMAL, DL_UART_DIRECTION_TX_RX, DL_UART_FLOW_CONTROL_NONE,
        DL_UART_PARITY_NONE, DL_UART_WORD_LENGTH_8_BITS, DL_UART_STOP_BITS_ONE
    };

    NVIC_DisableIRQ(UART3_INT_IRQn);
    DL_UART_reset(UART3);
    DL_UART_enablePower(UART3);
    short_delay(128U);

    IOMUX->SECCFG.PINCM[IOMUX_PINCM15] = IOMUX_PINCM15_PF_UNCONNECTED;
    DL_GPIO_initPeripheralInputFunctionFeatures(
        IOMUX_PINCM16, IOMUX_PINCM16_PF_UART3_RX, DL_GPIO_INVERSION_DISABLE,
        DL_GPIO_RESISTOR_PULL_UP, DL_GPIO_HYSTERESIS_DISABLE, DL_GPIO_WAKEUP_DISABLE);

    DL_UART_setClockConfig(UART3, &clk);
    DL_UART_init(UART3, &cfg);
    DL_UART_setOversampling(UART3, DL_UART_OVERSAMPLING_RATE_16X);
    DL_UART_setBaudRateDivisor(UART3, 17U, 23U);
    DL_UART_enableFIFOs(UART3);
    DL_UART_setRXFIFOThreshold(UART3, DL_UART_RX_FIFO_LEVEL_ONE_ENTRY);
    DL_UART_clearInterruptStatus(UART3, UART_ERR_INT_MASK | DL_UART_INTERRUPT_RX | DL_UART_INTERRUPT_EOT_DONE);
    DL_UART_enableInterrupt(UART3, UART_ERR_INT_MASK | DL_UART_INTERRUPT_RX);
    DL_UART_enable(UART3);

    ring_flush(&g_u3_rx);
    bus_parser_reset(&g_bus_parser);
    NVIC_SetPriority(UART3_INT_IRQn, 0U);
    NVIC_ClearPendingIRQ(UART3_INT_IRQn);
    NVIC_EnableIRQ(UART3_INT_IRQn);
    g_bus_on = 1U;
}

static int bus_tx_hd(const uint8_t *data, size_t len)
{
    uint32_t start;
    uint32_t spins;
    size_t i;
    int ok = 1;

    if (g_bus_on == 0U || data == NULL || len == 0U) { return 0; }
    DL_GPIO_initPeripheralOutputFunction(IOMUX_PINCM15, IOMUX_PINCM15_PF_UART3_TX);
    short_delay(32U);

    start = g_ticks_ms;
    for (i = 0U; i < len; ++i) {
        spins = 0U;
        while (DL_UART_isTXFIFOFull(UART3)) {
            if ((uint32_t)(g_ticks_ms - start) >= TX_TIMEOUT_MS || ++spins >= TX_SPIN_CAP) {
                ok = 0; break;
            }
        }
        if (!ok) { break; }
        if (i + 1U == len) {
            uint32_t primask = __get_PRIMASK();
            __disable_irq();
            DL_UART_transmitData(UART3, data[i]);
            DL_UART_clearInterruptStatus(UART3, DL_UART_INTERRUPT_EOT_DONE);
            __set_PRIMASK(primask);
        } else {
            DL_UART_transmitData(UART3, data[i]);
        }
    }
    if (ok) {
        spins = 0U;
        while (DL_UART_getRawInterruptStatus(UART3, DL_UART_INTERRUPT_EOT_DONE) == 0U) {
            if ((uint32_t)(g_ticks_ms - start) >= TX_TIMEOUT_MS || ++spins >= TX_SPIN_CAP) {
                ok = 0; break;
            }
        }
    }
    IOMUX->SECCFG.PINCM[IOMUX_PINCM15] = IOMUX_PINCM15_PF_UNCONNECTED;
    DL_UART_clearInterruptStatus(UART3, DL_UART_INTERRUPT_EOT_DONE);
    return ok;
}

static int bus_query_once(uint8_t id, uint8_t cmd, BusReply *reply)
{
    uint8_t pkt[6];
    size_t n;
    uint32_t start;
    uint32_t spins = 0U;

    if (g_bus_on == 0U) { return 0; }
    n = bus_build_read_cmd(id, cmd, pkt);
    if (n == 0U) { return 0; }
    ring_flush(&g_u3_rx);
    g_bus_parser.len = 0U;
    if (!bus_tx_hd(pkt, n)) { return 0; }
    start = g_ticks_ms;
    while ((uint32_t)(g_ticks_ms - start) < BUS_REPLY_TIMEOUT_MS && ++spins < 800000UL) {
        uint8_t b = 0U;
        if (ring_pop(&g_u3_rx, &b) > 0) {
            if (bus_parser_feed(&g_bus_parser, b, id, cmd, reply)) { return 1; }
        }
    }
    return 0;
}

static int bus_query(uint8_t id, uint8_t cmd, BusReply *reply)
{
    if (bus_query_once(id, cmd, reply)) { return 1; }
    delay_ms(6U);
    return bus_query_once(id, cmd, reply);
}

static int bus_check_health(uint8_t id)
{
    BusReply r;
    if (!bus_query(id, BUS_CMD_POS_READ, &r) || r.param_len != 2U) { return 0; }
    delay_ms(4U);
    if (!bus_query(id, BUS_CMD_VIN_READ, &r) || r.param_len != 2U) { return 0; }
    if (bus_decode_u16_le(r.params) < 5300U) { return 0; } /* Allow heavy clamp droop down to 5.3V (servo rated 5.0V) */
    delay_ms(4U);
    if (!bus_query(id, BUS_CMD_TEMP_READ, &r) || r.param_len != 1U) { return 0; }
    if (r.params[0] > BUS_MAX_TEMP_C) { return 0; }
    return 1;
}

static int bus_move_safe(uint8_t id, uint16_t pos, uint16_t ms)
{
    uint8_t pkt[10];
    size_t n;
    if (!bus_check_health(id)) { return 0; }
    n = sorter_build_move_cmd(id, pos, ms, pkt);
    if (n == 0U) { return 0; }
    return bus_tx_hd(pkt, n);
}

static int bus_unload_one(uint8_t id)
{
    uint8_t pkt[7];
    size_t n = bus_build_unload_cmd(id, pkt);
    if (n == 0U || g_bus_on == 0U) { return 0; }
    return bus_tx_hd(pkt, n);
}

/* ==================== Open-Drain I2C for VL53L0X (PA15=SCL, PA16=SDA) ==================== */

static void scl_low(void)  { DL_GPIO_enableOutput(GPIOA, TOF_SCL_MASK); }
static void sda_low(void)  { DL_GPIO_enableOutput(GPIOA, TOF_SDA_MASK); }
static void sda_high(void) { DL_GPIO_disableOutput(GPIOA, TOF_SDA_MASK); }
static uint8_t sda_read(void) { return (DL_GPIO_readPins(GPIOA, TOF_SDA_MASK) != 0U) ? 1U : 0U; }

static int scl_high(void)
{
    uint32_t spins = 0U;
    DL_GPIO_disableOutput(GPIOA, TOF_SCL_MASK);
    while (DL_GPIO_readPins(GPIOA, TOF_SCL_MASK) == 0U) {
        if (++spins >= I2C_STRETCH_SPIN_CAP) { return 0; }
    }
    return 1;
}

static void i2c_half(void) { short_delay(I2C_HALF_BIT_LOOPS); }
static void i2c_stop(void) { sda_low(); i2c_half(); (void)scl_high(); i2c_half(); sda_high(); i2c_half(); }
static int i2c_start(void) {
    sda_high(); if (!scl_high()) { return 0; }
    i2c_half(); sda_low(); i2c_half(); scl_low(); i2c_half(); return 1;
}

static int i2c_wr_byte(uint8_t b)
{
    uint8_t mask;
    uint8_t nack;
    for (mask = 0x80U; mask != 0U; mask >>= 1) {
        if ((b & mask) != 0U) { sda_high(); } else { sda_low(); }
        i2c_half(); if (!scl_high()) { return 0; } i2c_half(); scl_low();
    }
    sda_high(); i2c_half(); if (!scl_high()) { return 0; } i2c_half();
    nack = sda_read(); scl_low(); i2c_half();
    return (nack == 0U) ? 1 : 0;
}

static int i2c_rd_byte(uint8_t *out, uint8_t send_ack)
{
    uint8_t b = 0U;
    unsigned i;
    sda_high();
    for (i = 0U; i < 8U; ++i) {
        b <<= 1; i2c_half(); if (!scl_high()) { return 0; } i2c_half();
        if (sda_read() != 0U) { b |= 1U; }
        scl_low();
    }
    if (send_ack != 0U) { sda_low(); } else { sda_high(); }
    i2c_half(); if (!scl_high()) { sda_high(); return 0; } i2c_half();
    scl_low(); sda_high(); i2c_half();
    *out = b; return 1;
}

static void i2c_hw_off(void)
{
    DL_GPIO_disableOutput(GPIOA, TOF_SCL_MASK | TOF_SDA_MASK);
    IOMUX->SECCFG.PINCM[TOF_SCL_PINCM] = IOMUX_PINCM37_PF_UNCONNECTED;
    IOMUX->SECCFG.PINCM[TOF_SDA_PINCM] = IOMUX_PINCM38_PF_UNCONNECTED;
    g_i2c_on = 0U;
}

static void i2c_hw_on(void)
{
    unsigned i;
    DL_GPIO_disableOutput(GPIOA, TOF_SCL_MASK | TOF_SDA_MASK);
    DL_GPIO_clearPins(GPIOA, TOF_SCL_MASK | TOF_SDA_MASK);
    DL_GPIO_initDigitalInputFeatures(
        TOF_SCL_PINCM, DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_PULL_UP,
        DL_GPIO_HYSTERESIS_DISABLE, DL_GPIO_WAKEUP_DISABLE);
    DL_GPIO_initDigitalInputFeatures(
        TOF_SDA_PINCM, DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_PULL_UP,
        DL_GPIO_HYSTERESIS_DISABLE, DL_GPIO_WAKEUP_DISABLE);
    short_delay(512U);
    sda_high();
    for (i = 0U; i < 9U; ++i) {
        (void)scl_high(); i2c_half();
        if (sda_read() != 0U) { break; }
        scl_low(); i2c_half();
    }
    i2c_stop();
    g_i2c_on = 1U;
}

static int ops_probe(void *ctx, uint8_t addr7)
{
    int ok; (void)ctx;
    if (g_i2c_on == 0U || !i2c_start()) { i2c_stop(); return 0; }
    ok = i2c_wr_byte((uint8_t)(addr7 << 1)); i2c_stop(); return ok;
}
static int ops_wr(uint8_t a, const uint8_t *h, size_t hl, const uint8_t *d, size_t l)
{
    size_t i;
    if (g_i2c_on == 0U || !i2c_start() || !i2c_wr_byte((uint8_t)(a << 1))) { i2c_stop(); return 0; }
    for (i = 0U; i < hl; ++i) { if (!i2c_wr_byte(h[i])) { i2c_stop(); return 0; } }
    for (i = 0U; i < l; ++i)  { if (!i2c_wr_byte(d[i])) { i2c_stop(); return 0; } }
    i2c_stop(); return 1;
}
static int ops_rd(uint8_t a, const uint8_t *h, size_t hl, uint8_t *d, size_t l)
{
    size_t i;
    if (g_i2c_on == 0U || l == 0U || !i2c_start() || !i2c_wr_byte((uint8_t)(a << 1))) { i2c_stop(); return 0; }
    for (i = 0U; i < hl; ++i) { if (!i2c_wr_byte(h[i])) { i2c_stop(); return 0; } }
    if (!i2c_start() || !i2c_wr_byte((uint8_t)((a << 1) | 1U))) { i2c_stop(); return 0; }
    for (i = 0U; i < l; ++i) { if (!i2c_rd_byte(&d[i], (i + 1U < l) ? 1U : 0U)) { i2c_stop(); return 0; } }
    i2c_stop(); return 1;
}
static int ops_wr8(void *c, uint8_t a, uint8_t r, const uint8_t *d, size_t l) { (void)c; return ops_wr(a, &r, 1U, d, l); }
static int ops_rd8(void *c, uint8_t a, uint8_t r, uint8_t *d, size_t l)       { (void)c; return ops_rd(a, &r, 1U, d, l); }
static int ops_wr16(void *c, uint8_t a, uint16_t r, const uint8_t *d, size_t l) {
    uint8_t h[2] = {(uint8_t)(r >> 8), (uint8_t)(r & 0xFFU)}; (void)c; return ops_wr(a, h, 2U, d, l);
}
static int ops_rd16(void *c, uint8_t a, uint16_t r, uint8_t *d, size_t l) {
    uint8_t h[2] = {(uint8_t)(r >> 8), (uint8_t)(r & 0xFFU)}; (void)c; return ops_rd(a, h, 2U, d, l);
}
static void ops_delay(void *c, uint32_t ms) { (void)c; delay_ms(ms); }
static uint32_t ops_ms(void *c) { (void)c; return g_ticks_ms; }

static void tof_init_struct(void)
{
    TofI2cOps ops = {NULL, ops_probe, ops_wr8, ops_rd8, ops_wr16, ops_rd16, ops_delay, ops_ms};
    tof_device_reset(&g_tof, &ops, TOF_I2C_ADDR_DEFAULT);
}

/* ==================== Emergency Abort & Motion Helpers ==================== */

static void do_estop(void)
{
    g_auto_mode = 0U;
    g_abort_req = 1U;
    g_align_fail_streak = 0U;
    g_last_pick_color = COLOR_NONE;
    g_same_spot_retry = 0U;
    g_drop_slot[0] = 0U; g_drop_slot[1] = 0U; g_drop_slot[2] = 0U;
    base_pwm_off();
    arm_pwm_off();
    if (g_bus_on != 0U) {
        (void)bus_unload_one(1U); delay_ms(3U);
        (void)bus_unload_one(2U); delay_ms(3U);
        (void)bus_unload_one(3U);
    }
    bus_hw_off();
    i2c_hw_off();
    tof_init_struct();
    g_enabled = 0U;
}

static void pump_k230(void)
{
    uint8_t b = 0U;
    unsigned budget = 0U;
    while (budget < 64U) {
        int rc = ring_pop(&g_u1_rx, &b);
        if (rc == 0) { break; }
        ++budget;
        if (rc < 0) { k230_line_reset(&g_k230_line); continue; }
        if (k230_line_push(&g_k230_line, b) > 0) {
            (void)k230_parse_frame(g_k230_line.buf, g_ticks_ms, &g_k230);
            k230_line_reset(&g_k230_line);
        }
    }
}

static int check_pc_abort(void)
{
    uint8_t b = 0U;
    unsigned budget = 0U;
    while (budget < 32U) {
        int rc = ring_pop(&g_u0_rx, &b);
        int lrc;
        if (rc == 0) { break; }
        ++budget;
        if (rc < 0) { line_reset(&g_pc_line); continue; }
        lrc = line_push(&g_pc_line, b);
        if (lrc > 0) {
            CliCmd cmd;
            if (cli_parse(g_pc_line.buf, &cmd) &&
                (cmd.kind == CLI_ESTOP || cmd.kind == CLI_DISABLE ||
                 (cmd.kind == CLI_AUTO && cmd.sub == 0U))) {
                do_estop();
                u0_str("EVT ABORTED_BY_USER\r\n");
                line_reset(&g_pc_line);
                return 1;
            }
            line_reset(&g_pc_line);
        }
    }
    return (g_abort_req != 0U) ? 1 : 0;
}

static int wait_ms_abortable(uint32_t ms)
{
    uint32_t start = g_ticks_ms;
    uint32_t max_iters = (ms / 10U) + 50U;
    uint32_t iter = 0U;
    while ((uint32_t)(g_ticks_ms - start) < ms && iter < max_iters) {
        pump_k230();
        if (check_pc_abort()) { return 0; }
        delay_ms(10U);
        ++iter;
    }
    return 1;
}

static int move_pwm_smooth(uint8_t move_base, uint16_t tgt_base,
                           uint8_t move_arm, uint16_t tgt_arm, uint16_t ms)
{
    uint16_t start_base = g_base_us;
    uint16_t start_arm = g_arm_us;
    uint32_t steps;
    uint32_t s;

    if (move_base != 0U && g_base_on == 0U) {
        /* Engage gently at last known base angle (default 1600us) instead of snapping to target */
        (void)base_pwm_set(start_base);
        if (!wait_ms_abortable(100U)) { return 0; }
    }
    if (move_arm != 0U && g_arm_on == 0U) {
        /* Engage near natural resting/propped posture (1450us, no downward slam!) then S-curve lift slowly */
        start_arm = 1450U;
        (void)arm_pwm_set(start_arm);
        if (!wait_ms_abortable(120U)) { return 0; }
        if (ms < 2200U) { ms = 2200U; }
    }
    steps = (ms >= 20U) ? (uint32_t)(ms / 20U) : 1U;
    for (s = 1U; s <= steps; ++s) {
        if (move_base != 0U) { (void)base_pwm_set(lerp_u16(start_base, tgt_base, s, steps)); }
        if (move_arm != 0U)  { (void)arm_pwm_set(lerp_u16(start_arm, tgt_arm, s, steps)); }
        if (!wait_ms_abortable(20U)) { return 0; }
    }
    return 1;
}

static int move_full_pose(const ArmPose *p, uint8_t move_base, uint8_t move_arm,
                          uint8_t move_id3, uint16_t ms)
{
    if (!bus_move_safe(1U, p->id1, ms)) { u0_str("ERR ID1 move pre-check failed\r\n"); return 0; }
    delay_ms(4U);
    if (!bus_move_safe(2U, p->id2, ms)) { u0_str("ERR ID2 move pre-check failed\r\n"); return 0; }
    if (move_id3 != 0U) {
        delay_ms(4U);
        if (!bus_move_safe(3U, p->id3, ms)) { u0_str("ERR ID3 move pre-check failed\r\n"); return 0; }
    }
    if (move_base != 0U || move_arm != 0U) {
        if (!move_pwm_smooth(move_base, p->base_us, move_arm, p->arm_us, ms)) { return 0; }
    } else {
        if (!wait_ms_abortable(ms)) { return 0; }
    }
    return wait_ms_abortable(60U);
}

static int execute_pick_and_place(const ArmPose *pick_pose, SortColor color)
{
    PoseIndex drop_idx;
    ArmPose pick_open;
    ArmPose lift_here;
    ArmPose drop_closed;
    ArmPose lift_drop;

    if (color == COLOR_RED)        { drop_idx = POSE_RED; }
    else if (color == COLOR_GREEN) { drop_idx = POSE_GREEN; }
    else if (color == COLOR_BLUE)  { drop_idx = POSE_BLUE; }
    else { return 0; }

    /* 1. Ensure gripper is wide-open & unloaded before lowering (double-sent for EMI immunity) */
    if (!bus_move_safe(3U, g_poses[POSE_READY].id3, 360U)) { return 0; }
    if (!wait_ms_abortable(50U)) { return 0; }
    (void)bus_move_safe(3U, g_poses[POSE_READY].id3, 350U);
    if (!wait_ms_abortable(160U)) { return 0; }
    (void)bus_unload_one(3U);

    /* 2a. Hover vertically ~4-5 cm above block with jaws already level & wide open (avoids knocking tilted blocks) */
    pick_open = *pick_pose;
    pick_open.id3 = g_poses[POSE_READY].id3;
    {
        ArmPose pre_pick = pick_open;
        pre_pick.arm_us = (pick_open.arm_us > (ARM_SAFE_MIN_US + 200U))
                          ? (uint16_t)(pick_open.arm_us - 200U)
                          : ARM_SAFE_MIN_US;
        if (pose_is_safe(&pre_pick)) {
            if (!move_full_pose(&pre_pick, 1U, 1U, 0U, 520U)) { return 0; }
        }
    }

    /* 2b. Drop straight down vertically onto block waist keeping jaws wide open & unloaded */
    if (!move_full_pose(&pick_open, 0U, 1U, 0U, 500U)) { return 0; }

    /* 3. Close gripper firmly (double-sent for EMI immunity) */
    if (!bus_move_safe(3U, pick_pose->id3, 380U)) { u0_str("ERR gripper close failed\r\n"); return 0; }
    if (!wait_ms_abortable(60U)) { return 0; }
    (void)bus_move_safe(3U, pick_pose->id3, 350U);
    if (!wait_ms_abortable(400U)) { return 0; }

    /* 4. Lift HIGH straight up at pick_pose.base_us keeping gripper CLOSED */
    lift_here = g_poses[POSE_LIFT];
    lift_here.base_us = pick_pose->base_us;
    if (!move_full_pose(&lift_here, 0U, 1U, 0U, 650U)) { return 0; }

    /* 5. Compute non-colliding 2x2 drop slot for this color & rotate Base smoothly */
    {
        uint8_t cidx = (uint8_t)((int)color - 1);
        uint8_t slot = (cidx < 3U) ? g_drop_slot[cidx] : 0U;
        size_t p = 0U;
        if (!drop_pose_for_slot(&g_poses[drop_idx], slot, &drop_closed)) {
            drop_closed = g_poses[drop_idx];
        }
        p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, "EVT DROP_SLOT color=");
        p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, color_name(color));
        p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " slot=");
        p = bus_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, slot);
        p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " base=");
        p = bus_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, drop_closed.base_us);
        p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " arm=");
        p = bus_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, drop_closed.arm_us);
        p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, "\r\n");
        u0_str(g_tx_buf);

        if (!move_pwm_smooth(1U, drop_closed.base_us, 0U, 0U, 720U)) { return 0; }
        if (!wait_ms_abortable(40U)) { return 0; }

        /* 6. Lower smoothly to drop slot keeping gripper CLOSED */
        if (!move_full_pose(&drop_closed, 0U, 1U, 0U, 650U)) { return 0; }

        /* 7. Open gripper wide + unload ID 3 (double-sent for EMI immunity; 380ms > 350ms move) */
        if (!bus_move_safe(3U, g_poses[drop_idx].id3, 360U)) { u0_str("ERR gripper open failed\r\n"); return 0; }
        if (!wait_ms_abortable(60U)) { return 0; }
        (void)bus_move_safe(3U, g_poses[drop_idx].id3, 350U);
        if (!wait_ms_abortable(380U)) { return 0; }
        (void)bus_unload_one(3U);

        /* 8. Lift straight up at drop slot */
        lift_drop = g_poses[POSE_LIFT];
        lift_drop.base_us = drop_closed.base_us;
        if (!move_full_pose(&lift_drop, 0U, 1U, 0U, 560U)) { return 0; }

        if (cidx < 3U) {
            g_drop_slot[cidx] = (uint8_t)((slot + 1U) & 3U);
        }
    }

    /* 9. Return smoothly to READY scan height (gripper open & unloaded) */
    if (!move_full_pose(&g_poses[POSE_READY], 1U, 1U, 0U, 620U)) { return 0; }

    ++g_sort_count;
    u0_str("EVT SORT_DONE color=");
    u0_str(color_name(color));
    u0_str("\r\n");
    return 1;
}

static int run_fixed_sort(SortColor color)
{
    if (g_enabled == 0U) { u0_str("ERR send ENABLE first\r\n"); return 0; }
    g_abort_req = 0U;
    u0_str("EVT SORT_START color=");
    u0_str(color_name(color));
    u0_str("\r\n");
    if (!move_full_pose(&g_poses[POSE_READY], 1U, 1U, 1U, 2000U)) { return 0; }
    return execute_pick_and_place(&g_poses[POSE_PICK], color);
}

/* ==================== High-Point Scan + Visual Centering + Dynamic Reach ==================== */

static int wait_for_fresh_color_xy(SortColor color, uint32_t wait_ms, int16_t *cx_out, int16_t *cy_out)
{
    uint32_t prev_ok = g_k230.frames_ok;
    uint32_t start = g_ticks_ms;
    int idx = (int)color - 1;
    if (idx < 0 || idx > 2) { return 0; }

    while ((uint32_t)(g_ticks_ms - start) < wait_ms) {
        if (!wait_ms_abortable(40U)) { return 0; }
        if (g_k230.frames_ok >= prev_ok + 2U && g_k230.px[idx] > 0U && g_k230.cx[idx] >= 0) {
            *cx_out = g_k230.cx[idx];
            *cy_out = g_k230.cy[idx];
            return 1;
        }
    }
    return 0;
}

static SortColor sample_stationary_color(uint32_t settle_ms, uint32_t observe_ms)
{
    /* Wait for mechanical vibration to stop FIRST, then discard motion frames and sample fresh steady frames. */
    if (!wait_ms_abortable(settle_ms)) { return COLOR_NONE; }
    g_k230.stable_color = COLOR_NONE;
    g_k230.stable_count = 0U;
    g_k230.col_streak[0] = 0U; g_k230.col_streak[1] = 0U; g_k230.col_streak[2] = 0U;
    if (!wait_ms_abortable(observe_ms)) { return COLOR_NONE; }
    return k230_get_ready_color(&g_k230, g_ticks_ms);
}

static SortColor scan_sweep_current_head(const char *evt_prefix, uint8_t rounds)
{
    uint16_t scan_base;
    uint16_t stops[SCAN_MAX_STOPS];
    unsigned nstops = 0U;
    unsigned r, i;
    SortColor col;

    /* Check stationary current position first before sweeping (400ms guarantees >=4 frames at ~75ms/frame) */
    col = sample_stationary_color(100U, 400U);
    if (col != COLOR_NONE || g_abort_req != 0U) {
        return col;
    }

    for (scan_base = g_viscfg.scan_min; scan_base <= g_viscfg.scan_max && nstops < SCAN_MAX_STOPS;
         scan_base = (uint16_t)(scan_base + SCAN_STEP_US)) {
        stops[nstops++] = scan_base;
    }
    if (nstops == 0U || stops[nstops - 1U] < g_viscfg.scan_max) {
        if (nstops < SCAN_MAX_STOPS) { stops[nstops++] = g_viscfg.scan_max; }
    }

    for (r = 0U; r < (unsigned)rounds; ++r) {
        for (i = 0U; i < nstops; ++i) {
            /* Alternate forward (min->max) and reverse (max->min) across rounds for smooth continuous sweep */
            uint16_t tgt = ((r & 1U) == 0U) ? stops[i] : stops[nstops - 1U - i];
            size_t p = 0U;
            p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, evt_prefix);
            p = bus_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, tgt);
            p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, "\r\n");
            u0_str(g_tx_buf);

            if (!move_pwm_smooth(1U, tgt, 0U, 0U, 360U)) { return COLOR_NONE; }
            col = sample_stationary_color(100U, 400U);
            if (col != COLOR_NONE || g_abort_req != 0U) {
                return col;
            }
        }
    }
    return COLOR_NONE;
}

static SortColor scan_high_point_for_target(uint8_t *used_lookup)
{
    SortColor col;

    *used_lookup = 0U;

    /* Move cleanly to high READY scan height (gripper wide-open & unloaded). */
    if (!move_full_pose(&g_poses[POSE_READY], 0U, 1U, 1U, 560U)) { return COLOR_NONE; }
    (void)bus_unload_one(3U);

    if (g_base_on == 0U || g_base_us < g_viscfg.scan_min || g_base_us > g_viscfg.scan_max) {
        if (!move_pwm_smooth(1U, g_poses[POSE_READY].base_us, 0U, 0U, 520U)) { return COLOR_NONE; }
    }

    /* Stage 1: Standard calibrated READY scan for 2 full rounds (skip straight to look-up if stuck on edge ghost twice) */
    if (g_align_fail_streak < 2U) {
        col = scan_sweep_current_head("EVT SCAN base=", 2U);
        if (col != COLOR_NONE || g_abort_req != 0U) {
            return col;
        }
    } else {
        u0_str("EVT SKIP_EDGE_GHOST -> LOOKUP\r\n");
        g_align_fail_streak = 0U;
    }

    /* Stage 2: Nothing after 2 full rounds in standard yellow box -> lift taller & pitch head UP (+75 on ID2) to widen FOV! */
    {
        ArmPose lookup = g_poses[POSE_READY];
        lookup.base_us = g_base_us;
        lookup.arm_us = (lookup.arm_us > (ARM_SAFE_MIN_US + LOOKUP_ARM_DELTA))
                        ? (uint16_t)(lookup.arm_us - LOOKUP_ARM_DELTA)
                        : ARM_SAFE_MIN_US;
        lookup.id1 = (lookup.id1 + LOOKUP_ID1_DELTA <= 650U)
                     ? (uint16_t)(lookup.id1 + LOOKUP_ID1_DELTA)
                     : 650U;
        lookup.id2 = (lookup.id2 + LOOKUP_ID2_OFFSET <= 380U)
                     ? (uint16_t)(lookup.id2 + LOOKUP_ID2_OFFSET)
                     : 380U;
        if (!pose_is_safe(&lookup)) {
            return COLOR_NONE;
        }
        u0_str("EVT LOOKUP high+wide FOV (arm-120 id1+30 id2+75)\r\n");
        if (!move_full_pose(&lookup, 0U, 1U, 0U, 500U)) { return COLOR_NONE; }
    }

    col = scan_sweep_current_head("EVT SCAN_UP base=", 1U);
    if (col != COLOR_NONE) {
        *used_lookup = 1U;
        return col;
    }

    /* Nothing found even while looking high & wide -> return smoothly to calibrated READY height/head */
    (void)move_full_pose(&g_poses[POSE_READY], 0U, 1U, 0U, 500U);
    return COLOR_NONE;
}

static int align_base_to_target(SortColor color, int16_t *cy_out)
{
    unsigned iter;
    int16_t cx = -1, cy = -1;

    for (iter = 1U; iter <= ALIGN_MAX_ITERS; ++iter) {
        int16_t delta;
        int32_t next_base;
        size_t p = 0U;

        if (!wait_for_fresh_color_xy(color, 1200U, &cx, &cy)) {
            u0_str("ERR ALIGN lost target\r\n");
            return 0;
        }
        delta = compute_base_align_delta(cx, g_viscfg.cx_target, g_viscfg.cx_tol);

        p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, "EVT ALIGN iter=");
        p = bus_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, iter);
        p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " color=");
        p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, color_name(color));
        p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " cx=");
        p = bus_buf_i32(g_tx_buf, sizeof(g_tx_buf), p, cx);
        p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " cy=");
        p = bus_buf_i32(g_tx_buf, sizeof(g_tx_buf), p, cy);
        p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " base=");
        p = bus_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, g_base_us);
        p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " dbase=");
        p = bus_buf_i32(g_tx_buf, sizeof(g_tx_buf), p, delta);
        p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, "\r\n");
        u0_str(g_tx_buf);

        if (delta == 0) {
            *cy_out = cy;
            return 1;
        }
        /* Pre-reject blocks clearly sitting in drop zones before rotating toward them */
        {
            int32_t est_base = (int32_t)g_base_us - (((int32_t)cx - (int32_t)g_viscfg.cx_target) * 55) / 100;
            if (est_base < (int32_t)WORK_BASE_MIN_US - 30 || est_base > (int32_t)WORK_BASE_MAX_US + 30) {
                u0_str("ERR ALIGN drop-zone target ignored\r\n");
                return 0;
            }
        }
        next_base = (int32_t)g_base_us + (int32_t)delta;
        if (next_base < (int32_t)WORK_BASE_MIN_US) { next_base = (int32_t)WORK_BASE_MIN_US; }
        if (next_base > (int32_t)WORK_BASE_MAX_US) { next_base = (int32_t)WORK_BASE_MAX_US; }
        if ((uint16_t)next_base == g_base_us) {
            int32_t err = (int32_t)cx - (int32_t)g_viscfg.cx_target;
            if (err >= -24 && err <= 24) {
                *cy_out = cy;
                return 1;
            }
            u0_str("ERR ALIGN outside work zone\r\n");
            return 0;
        }
        if (!move_pwm_smooth(1U, (uint16_t)next_base, 0U, 0U, 230U)) { return 0; }
        if (!wait_ms_abortable(120U)) { return 0; }
    }

    /* Only proceed after ALIGN_MAX_ITERS if target is genuinely near center (prevents blind air-grabs) */
    if (wait_for_fresh_color_xy(color, 600U, &cx, &cy)) {
        int32_t err = (int32_t)cx - (int32_t)g_viscfg.cx_target;
        if (err >= -24 && err <= 24) {
            *cy_out = cy;
            return 1;
        }
    }
    u0_str("ERR ALIGN not centered\r\n");
    return 0;
}

static int run_find_and_sort(void)
{
    SortColor col;
    uint8_t used_lookup = 0U;
    int16_t cy = -1;
    ArmPose dyn_pick;
    size_t p = 0U;

    if (g_enabled == 0U) { u0_str("ERR send ENABLE first\r\n"); return 0; }
    g_abort_req = 0U;

    col = scan_high_point_for_target(&used_lookup);
    if (col == COLOR_NONE) {
        if (g_abort_req == 0U) {
            u0_str("EVT FIND_NONE (watching)\r\n");
        }
        return 0;
    }

    if (!align_base_to_target(col, &cy)) {
        if (g_align_fail_streak < 250U) { ++g_align_fail_streak; }
        if (used_lookup != 0U) {
            (void)move_full_pose(&g_poses[POSE_READY], 0U, 1U, 0U, 500U);
        }
        return 0;
    }

    /* If spotted while looking high & wide, try calibrated READY first; if just past top edge, solve directly from cy_up! */
    {
        uint8_t solved_direct = 0U;
        if (used_lookup != 0U) {
            int16_t cy_up = cy;
            uint16_t base_up = g_base_us;
            u0_str("EVT LOOKDOWN_REACQUIRE\r\n");
            if (!move_full_pose(&g_poses[POSE_READY], 0U, 1U, 0U, 500U)) { return 0; }
            if (!wait_ms_abortable(110U)) { return 0; }
            g_k230.stable_color = COLOR_NONE;
            g_k230.stable_count = 0U;
            g_k230.col_streak[0] = 0U; g_k230.col_streak[1] = 0U; g_k230.col_streak[2] = 0U;
            if (!align_base_to_target(col, &cy)) {
                if (reach_solve_from_lookup_cy(g_reach, cy_up, base_up, g_poses[POSE_PICK].id3, &dyn_pick)) {
                    solved_direct = 1U;
                    cy = cy_up;
                    u0_str("EVT LOOKUP_DIRECT_FALLBACK\r\n");
                } else {
                    u0_str("EVT LOOKUP_OUT_OF_REACH\r\n");
                    return 0;
                }
            }
        }
        g_align_fail_streak = 0U;

        if (solved_direct == 0U &&
            !reach_solve_from_cy(g_reach, cy, g_base_us, g_poses[POSE_PICK].id3, &dyn_pick)) {
            u0_str("ERR REACH_SOLVE out of safe bounds\r\n");
            return 0;
        }
    }

    /* Adaptive same-spot retry: if retrying same color & spot, sweep forward/backward instead of repeating identical pose */
    {
        int32_t db = (int32_t)dyn_pick.base_us - (int32_t)g_last_pick_base;
        int32_t dy = (int32_t)cy - (int32_t)g_last_pick_cy;
        if (db < 0) { db = -db; }
        if (dy < 0) { dy = -dy; }
        if (g_last_pick_color == col && db <= 50 && dy <= 35) {
            g_same_spot_retry = (uint8_t)((g_same_spot_retry + 1U) % 5U);
        } else {
            g_same_spot_retry = 0U;
        }
        g_last_pick_color = col;
        g_last_pick_base = dyn_pick.base_us;
        g_last_pick_cy = cy;
        if (g_same_spot_retry != 0U) {
            (void)reach_apply_retry_offset(&dyn_pick, g_same_spot_retry);
            p = 0U;
            p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, "EVT RETRY_SWEEP step=");
            p = bus_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, g_same_spot_retry);
            p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, "\r\n");
            u0_str(g_tx_buf);
            p = 0U;
        }
    }

    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, "EVT SOLVED color=");
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, color_name(col));
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " cy=");
    p = bus_buf_i32(g_tx_buf, sizeof(g_tx_buf), p, cy);
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " -> base=");
    p = bus_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, dyn_pick.base_us);
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " arm=");
    p = bus_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, dyn_pick.arm_us);
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " id1=");
    p = bus_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, dyn_pick.id1);
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " id2=");
    p = bus_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, dyn_pick.id2);
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " id3=");
    p = bus_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, dyn_pick.id3);
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, "\r\n");
    u0_str(g_tx_buf);

    return execute_pick_and_place(&dyn_pick, col);
}

/* ==================== Status / Telemetry Printing ==================== */

static void print_status(void)
{
    size_t p = 0U;
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, "STATUS en=");
    p = bus_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, g_enabled);
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " auto=");
    p = bus_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, g_auto_mode);
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " base=");
    p = bus_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, g_base_us);
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, g_base_on ? "(ON)" : "(OFF)");
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " arm=");
    p = bus_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, g_arm_us);
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, g_arm_on ? "(ON)" : "(OFF)");
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " bus=");
    p = bus_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, g_bus_on);
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " tof=");
    p = bus_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, g_tof.initialized);
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " sorts=");
    p = bus_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, g_sort_count);
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " k230_ok=");
    p = bus_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, g_k230.frames_ok);
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, "\r\n");
    u0_str(g_tx_buf);
}

static void print_sensors(void)
{
    size_t p = 0U;
    TofReading tr = {0U, 0xFFU, 0U};
    int tof_ok = 0;

    if (g_tof.initialized != 0U) {
        tof_ok = tof_read_mm(&g_tof, &tr);
    }
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, "SENSORS dom=");
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, color_name(g_k230.dominant));
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " R(");
    p = bus_buf_i32(g_tx_buf, sizeof(g_tx_buf), p, g_k230.cx[0]);
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, ",");
    p = bus_buf_i32(g_tx_buf, sizeof(g_tx_buf), p, g_k230.cy[0]);
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, ",");
    p = bus_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, g_k230.px[0]);
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, ") G(");
    p = bus_buf_i32(g_tx_buf, sizeof(g_tx_buf), p, g_k230.cx[1]);
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, ",");
    p = bus_buf_i32(g_tx_buf, sizeof(g_tx_buf), p, g_k230.cy[1]);
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, ",");
    p = bus_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, g_k230.px[1]);
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, ") B(");
    p = bus_buf_i32(g_tx_buf, sizeof(g_tx_buf), p, g_k230.cx[2]);
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, ",");
    p = bus_buf_i32(g_tx_buf, sizeof(g_tx_buf), p, g_k230.cy[2]);
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, ",");
    p = bus_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, g_k230.px[2]);
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, ") tof=");
    if (tof_ok) {
        p = bus_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, tr.mm);
        p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, tr.valid ? "V" : "I");
    } else {
        p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, "NA");
    }
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, "\r\n");
    u0_str(g_tx_buf);
}

static void print_poses(void)
{
    int i;
    for (i = 0; i < POSE_COUNT; ++i) {
        size_t p = 0U;
        p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, "POSE ");
        p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, pose_name((PoseIndex)i));
        p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " base=");
        p = bus_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, g_poses[i].base_us);
        p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " arm=");
        p = bus_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, g_poses[i].arm_us);
        p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " id1=");
        p = bus_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, g_poses[i].id1);
        p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " id2=");
        p = bus_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, g_poses[i].id2);
        p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " id3=");
        p = bus_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, g_poses[i].id3);
        p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, "\r\n");
        u0_str(g_tx_buf);
    }
}

static void print_reach(void)
{
    int i;
    size_t p = 0U;
    for (i = 0; i < (int)REACH_POINT_COUNT; ++i) {
        p = 0U;
        p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, "REACH ");
        p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, reach_name((ReachIndex)i));
        p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " cy=");
        p = bus_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, g_reach[i].cy);
        p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " arm=");
        p = bus_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, g_reach[i].arm_us);
        p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " id1=");
        p = bus_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, g_reach[i].id1);
        p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " id2=");
        p = bus_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, g_reach[i].id2);
        p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, "\r\n");
        u0_str(g_tx_buf);
    }
    p = 0U;
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, "VISCFG cx_tgt=");
    p = bus_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, g_viscfg.cx_target);
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " tol=");
    p = bus_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, g_viscfg.cx_tol);
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " scan=[");
    p = bus_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, g_viscfg.scan_min);
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, "..");
    p = bus_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, g_viscfg.scan_max);
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, "]\r\n");
    u0_str(g_tx_buf);
}

static void do_readall(void)
{
    uint8_t id;
    if (g_bus_on == 0U) { u0_str("ERR send ENABLE first\r\n"); return; }
    for (id = 1U; id <= 3U; ++id) {
        BusReply rp, rv, rt;
        int op = bus_query(id, BUS_CMD_POS_READ, &rp);
        int ov, ot;
        size_t p = 0U;
        delay_ms(4U); ov = bus_query(id, BUS_CMD_VIN_READ, &rv);
        delay_ms(4U); ot = bus_query(id, BUS_CMD_TEMP_READ, &rt);

        p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, "SERVO ID=");
        p = bus_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, id);
        p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " pos=");
        if (op && rp.param_len == 2U) {
            p = bus_buf_i32(g_tx_buf, sizeof(g_tx_buf), p, (int32_t)bus_decode_i16_le(rp.params));
        } else { p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, "NA"); }
        p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " vin=");
        if (ov && rv.param_len == 2U) {
            p = bus_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, bus_decode_u16_le(rv.params));
        } else { p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, "NA"); }
        p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " temp=");
        if (ot && rt.param_len == 1U) {
            p = bus_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, rt.params[0]);
        } else { p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, "NA"); }
        p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, "\r\n");
        u0_str(g_tx_buf);
    }
    print_sensors();
}

static void do_enable(void)
{
    int tof_ok;
    g_abort_req = 0U;
    bus_hw_on();
    i2c_hw_on();
    tof_init_struct();
    tof_ok = tof_detect_and_init(&g_tof);
    g_enabled = 1U;
    u0_str(tof_ok ? "OK ENABLED (bus=ON, tof=VL53L0X, pwm=STANDBY)\r\n"
                  : "OK ENABLED (bus=ON, tof=NA, pwm=STANDBY)\r\n");
    do_readall();
}

static void handle_cli(const char *text)
{
    CliCmd cmd;
    if (!cli_parse(text, &cmd)) {
        ++g_bad_cmds;
        u0_str("ERR bad cmd/range; send HELP\r\n");
        return;
    }

    switch (cmd.kind) {
        case CLI_PING:
            u0_str("PONG MSPM0G3507 ARM_SORTER v2.17\r\n");
            break;
        case CLI_HELP:
            u0_str("CMDS: ENABLE | DISABLE | ESTOP | STATUS | SENSORS | READALL | POSES | REACH\r\n");
            u0_str("MOVE: PWM <BASE|ARM> <us> [ms] | BUS <1..3> <pos> <ms> | UNLOAD <1..3|ALL>\r\n");
            u0_str("CAL : GOTO <pose> [ms] | SETPOSE <p> <b a 1 2 3> | SETREACH <NEAR|MID|FAR> <cy a 1 2>\r\n");
            u0_str("AUTO: VISCFG <cx tol min max> | FIND | SORT <R|G|B> | AUTO <ON|OFF>\r\n");
            break;
        case CLI_STATUS:  print_status(); break;
        case CLI_SENSORS: print_sensors(); break;
        case CLI_POSES:   print_poses(); break;
        case CLI_REACH:   print_reach(); break;
        case CLI_ENABLE:  do_enable(); break;
        case CLI_DISABLE:
        case CLI_ESTOP:
            do_estop();
            u0_str("OK SAFE_IDLE (PWM LOW, BUS UNLOADED & OFF)\r\n");
            break;
        case CLI_READALL:
            do_readall();
            break;
        case CLI_PWM:
            if (g_enabled == 0U) { u0_str("ERR send ENABLE first\r\n"); break; }
            g_abort_req = 0U;
            if (move_pwm_smooth(cmd.sub == 0U ? 1U : 0U, cmd.v0,
                                cmd.sub == 1U ? 1U : 0U, cmd.v0, cmd.v1)) {
                u0_str("OK PWM_DONE\r\n");
            }
            break;
        case CLI_BUS:
            if (g_enabled == 0U) { u0_str("ERR send ENABLE first\r\n"); break; }
            if (bus_move_safe(cmd.sub, cmd.v0, cmd.v1)) { u0_str("OK BUS_SENT\r\n"); }
            else { u0_str("ERR BUS pre-check/tx failed\r\n"); }
            break;
        case CLI_UNLOAD:
            if (g_bus_on == 0U) { u0_str("ERR send ENABLE first\r\n"); break; }
            if (cmd.sub == 0U) {
                (void)bus_unload_one(1U); delay_ms(3U);
                (void)bus_unload_one(2U); delay_ms(3U);
                (void)bus_unload_one(3U);
            } else {
                (void)bus_unload_one(cmd.sub);
            }
            u0_str("OK UNLOAD_SENT\r\n");
            break;
        case CLI_GOTO:
            if (g_enabled == 0U) { u0_str("ERR send ENABLE first\r\n"); break; }
            g_abort_req = 0U;
            if (move_full_pose(&g_poses[cmd.sub], 1U, 1U, 1U, cmd.v0)) {
                if (cmd.sub == POSE_READY || cmd.sub >= POSE_RED) { (void)bus_unload_one(3U); }
                u0_str("OK GOTO_DONE\r\n");
            }
            break;
        case CLI_SETPOSE:
            g_poses[cmd.sub] = (ArmPose){cmd.v0, cmd.v1, cmd.v2, cmd.v3, cmd.v4};
            u0_str("OK POSE_UPDATED\r\n");
            print_poses();
            break;
        case CLI_SETREACH:
            g_reach[cmd.sub] = (ReachPoint){cmd.v0, cmd.v1, cmd.v2, cmd.v3};
            u0_str("OK REACH_UPDATED\r\n");
            print_reach();
            break;
        case CLI_VISCFG:
            g_viscfg = (VisionConfig){cmd.v0, cmd.v1, cmd.v2, cmd.v3};
            u0_str("OK VISCFG_UPDATED\r\n");
            print_reach();
            break;
        case CLI_SORT:
            (void)run_fixed_sort((SortColor)cmd.sub);
            break;
        case CLI_FIND:
            (void)run_find_and_sort();
            break;
        case CLI_AUTO:
            if (cmd.sub != 0U && g_enabled == 0U) { u0_str("ERR send ENABLE first\r\n"); break; }
            g_auto_mode = cmd.sub;
            g_k230.stable_color = COLOR_NONE;
            g_k230.stable_count = 0U;
            g_k230.col_streak[0] = 0U; g_k230.col_streak[1] = 0U; g_k230.col_streak[2] = 0U;
            g_last_pick_color = COLOR_NONE;
            g_same_spot_retry = 0U;
            g_align_fail_streak = 0U;
            if (cmd.sub != 0U) {
                g_drop_slot[0] = 0U; g_drop_slot[1] = 0U; g_drop_slot[2] = 0U;
            }
            g_auto_cooldown_until = g_ticks_ms;
            u0_str(g_auto_mode ? "OK AUTO=ON (high-point scan + dynamic reach)\r\n" : "OK AUTO=OFF\r\n");
            break;
        case CLI_TOFGATE:
            g_tof_gate_min = cmd.v0;
            g_tof_gate_max = cmd.v1;
            u0_str("OK TOFGATE_SET\r\n");
            break;
        default:
            ++g_bad_cmds;
            u0_str("ERR unknown\r\n");
            break;
    }
}

static void hw_init(void)
{
    const DL_UART_ClockConfig u_clk = {DL_UART_CLOCK_BUSCLK, DL_UART_CLOCK_DIVIDE_RATIO_1};
    const DL_UART_Config u_cfg = {
        DL_UART_MODE_NORMAL, DL_UART_DIRECTION_TX_RX, DL_UART_FLOW_CONTROL_NONE,
        DL_UART_PARITY_NONE, DL_UART_WORD_LENGTH_8_BITS, DL_UART_STOP_BITS_ONE
    };
    const DL_Timer_ClockConfig tim_clk = {DL_TIMER_CLOCK_BUSCLK, DL_TIMER_CLOCK_DIVIDE_1, 31U};
    const DL_Timer_PWMConfig pwm_cfg = {PWM_PERIOD_US, DL_TIMER_PWM_MODE_EDGE_ALIGN, false, DL_TIMER_STOP};

    DL_SYSCTL_setMCLKDivider(DL_SYSCTL_MCLK_DIVIDER_DISABLE);
    DL_SYSCTL_setSYSOSCFreq(DL_SYSCTL_SYSOSC_FREQ_BASE);
    DL_SYSCTL_setULPCLKDivider(DL_SYSCTL_ULPCLK_DIV_1);

    DL_GPIO_reset(GPIOA); DL_GPIO_reset(GPIOB);
    DL_GPIO_enablePower(GPIOA); DL_GPIO_enablePower(GPIOB);

    DL_UART_reset(UART0); DL_UART_enablePower(UART0);
    DL_UART_reset(UART1); DL_UART_enablePower(UART1);
    DL_Timer_reset(TIMA1); DL_Timer_enablePower(TIMA1);
    DL_Timer_reset(TIMG0); DL_Timer_enablePower(TIMG0);
    short_delay(128U);

    DL_Timer_setClockConfig(TIMA1, &tim_clk);
    DL_TimerA_initPWMMode(TIMA1, &pwm_cfg);
    DL_Timer_setCCPDirection(TIMA1, DL_TIMER_CC1_OUTPUT);
    DL_Timer_enableClock(TIMA1);

    DL_Timer_setClockConfig(TIMG0, &tim_clk);
    DL_TimerG_initPWMMode(TIMG0, &pwm_cfg);
    DL_Timer_setCCPDirection(TIMG0, DL_TIMER_CC0_OUTPUT);
    DL_Timer_enableClock(TIMG0);

    base_pwm_off();
    arm_pwm_off();

    DL_GPIO_initPeripheralOutputFunction(IOMUX_PINCM21, IOMUX_PINCM21_PF_UART0_TX);
    DL_GPIO_initPeripheralInputFunctionFeatures(
        IOMUX_PINCM22, IOMUX_PINCM22_PF_UART0_RX, DL_GPIO_INVERSION_DISABLE,
        DL_GPIO_RESISTOR_PULL_UP, DL_GPIO_HYSTERESIS_DISABLE, DL_GPIO_WAKEUP_DISABLE);
    DL_UART_setClockConfig(UART0, &u_clk);
    DL_UART_init(UART0, &u_cfg);
    DL_UART_setOversampling(UART0, DL_UART_OVERSAMPLING_RATE_16X);
    DL_UART_setBaudRateDivisor(UART0, 17U, 23U);
    DL_UART_enableFIFOs(UART0);
    DL_UART_setRXFIFOThreshold(UART0, DL_UART_RX_FIFO_LEVEL_ONE_ENTRY);
    DL_UART_clearInterruptStatus(UART0, UART_ERR_INT_MASK | DL_UART_INTERRUPT_RX);
    DL_UART_enableInterrupt(UART0, UART_ERR_INT_MASK | DL_UART_INTERRUPT_RX);
    DL_UART_enable(UART0);

    DL_GPIO_initPeripheralOutputFunction(IOMUX_PINCM19, IOMUX_PINCM19_PF_UART1_TX);
    DL_GPIO_initPeripheralInputFunctionFeatures(
        IOMUX_PINCM20, IOMUX_PINCM20_PF_UART1_RX, DL_GPIO_INVERSION_DISABLE,
        DL_GPIO_RESISTOR_PULL_UP, DL_GPIO_HYSTERESIS_DISABLE, DL_GPIO_WAKEUP_DISABLE);
    DL_UART_setClockConfig(UART1, &u_clk);
    DL_UART_init(UART1, &u_cfg);
    DL_UART_setOversampling(UART1, DL_UART_OVERSAMPLING_RATE_16X);
    DL_UART_setBaudRateDivisor(UART1, 17U, 23U);
    DL_UART_enableFIFOs(UART1);
    DL_UART_setRXFIFOThreshold(UART1, DL_UART_RX_FIFO_LEVEL_ONE_ENTRY);
    DL_UART_clearInterruptStatus(UART1, UART_ERR_INT_MASK | DL_UART_INTERRUPT_RX);
    DL_UART_enableInterrupt(UART1, UART_ERR_INT_MASK | DL_UART_INTERRUPT_RX);
    DL_UART_enable(UART1);

    poses_load_defaults(g_poses);
    reach_load_defaults(g_reach);
    viscfg_load_defaults(&g_viscfg);
    line_reset(&g_pc_line);
    k230_line_reset(&g_k230_line);
    k230_state_reset(&g_k230);
    bus_parser_reset(&g_bus_parser);
    tof_init_struct();

    SysTick_Config(CPU_HZ / 1000U);
    NVIC_SetPriority(SysTick_IRQn, 2U);
    NVIC_SetPriority(UART0_INT_IRQn, 1U);
    NVIC_SetPriority(UART1_INT_IRQn, 1U);
    NVIC_ClearPendingIRQ(UART0_INT_IRQn);
    NVIC_ClearPendingIRQ(UART1_INT_IRQn);
    NVIC_EnableIRQ(UART0_INT_IRQn);
    NVIC_EnableIRQ(UART1_INT_IRQn);
}

int main(void)
{
    hw_init();
    u0_str("\r\nMSPM0G3507 ARM_SORTER v2.17 (BlueLockFix+Soft1450+SCurve) | SAFE IDLE | send ENABLE\r\n");
    print_status();

    for (;;) {
        uint8_t byte = 0U;
        unsigned budget = 0U;

        pump_k230();

        while (budget < 64U) {
            int rc = ring_pop(&g_u0_rx, &byte);
            int lrc;
            if (rc == 0) { break; }
            ++budget;
            if (rc < 0) { line_reset(&g_pc_line); continue; }
            lrc = line_push(&g_pc_line, byte);
            if (lrc > 0) {
                handle_cli(g_pc_line.buf);
                line_reset(&g_pc_line);
            } else if (lrc < 0) {
                ++g_bad_cmds;
                u0_str("ERR line too long\r\n");
            }
        }

        if (g_enabled != 0U && g_auto_mode != 0U &&
            (int32_t)(g_ticks_ms - g_auto_cooldown_until) >= 0) {
            if (run_find_and_sort()) {
                g_k230.stable_color = COLOR_NONE;
                g_k230.stable_count = 0U;
                g_k230.col_streak[0] = 0U; g_k230.col_streak[1] = 0U; g_k230.col_streak[2] = 0U;
                g_auto_cooldown_until = g_ticks_ms + AUTO_COOLDOWN_MS;
            } else if (g_abort_req != 0U) {
                g_auto_mode = 0U;
                u0_str("EVT AUTO_STOPPED\r\n");
            } else {
                /* Continuous AUTO mode: never self-stop on transient EMI or empty scan; keep watching! */
                g_auto_cooldown_until = g_ticks_ms + AUTO_IDLE_WATCH_MS;
            }
        }
    }
}
