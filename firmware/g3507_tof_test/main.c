/*
 * MSPM0G3507 ToF Laser Distance Sensor (VL53L0X / VL53L1X / VL6180X) Test Firmware (v1.0)
 *
 * Verified pinout on new MSPM0G3507 core board + TI mspm0g350x.h:
 *   - UART0 (PC CH340 USB):  PA10 = TX (PINCM21 PF2), PA11 = RX (PINCM22 PF2, pull-up)
 *   - True Open-Drain I2C:   PA15 = SCL (PINCM37, I2C1_SCL pin on expansion IIC header)
 *                            PA16 = SDA (PINCM38, I2C1_SDA pin on expansion IIC header)
 *                            Both OFF / high-Z at startup until explicit TOFON command!
 *                            NEVER drives push-pull HIGH (uses DOE toggle with DOUT=0 only).
 *   - Reserved / untouched:  PA8/PA9 (K230), PB2/PB3 (bus servos), PB18/PA12 (PWM servos),
 *                            PA18 (BSL), PA19/PA20 (SWD), PA25/PA26 (damaged), PB19.
 *
 * Clock: Internal 32 MHz SYSOSC -> MCLK = 32 MHz, ULPCLK = 32 MHz.
 * Safety:
 *   - Zero servo output, zero PWM, zero UART3 TX, zero I2C activity at boot.
 *   - Bounded hardware waits (clock-stretch timeout, UART TX timeout, ToF poll timeout).
 *   - Zero stdio/snprintf, zero heap.
 */

#include "tof_driver.h"

#include <ti/driverlib/dl_gpio.h>
#include <ti/driverlib/dl_uart_main.h>
#include <ti/driverlib/m0p/dl_sysctl.h>

enum {
    CPU_HZ = 32000000UL,
    RX_RING_SIZE = 128U,
    ISR_FIFO_DRAIN_MAX = 16U,
    TX_TIMEOUT_MS = 50U,
    TX_SPIN_CAP = 200000UL,
    I2C_HALF_BIT_LOOPS = 42U,     /* ~5 us @ 32 MHz -> ~100 kHz I2C */
    I2C_STRETCH_SPIN_CAP = 20000U,
    TX_BUF_CAP = 224U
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
static TofLine g_pc_line;
static TofDevice g_tof;
static char g_tx_buf[TX_BUF_CAP];
static uint8_t g_i2c_on;
static uint32_t g_i2c_txns;
static uint32_t g_i2c_nacks;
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

static void delay_ms(uint32_t ms)
{
    uint32_t start = g_ticks_ms;
    uint32_t spins = 0U;
    while ((uint32_t)(g_ticks_ms - start) < ms && ++spins < 400000UL) {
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
            uint8_t next = (uint8_t)((g_u0_rx.head + 1U) & (RX_RING_SIZE - 1U));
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
        ring->tail = (uint8_t)((ring->tail + 1U) & (RX_RING_SIZE - 1U));
        rc = 1;
    }
    __set_PRIMASK(primask);
    return rc;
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

/* ==================== True Open-Drain I2C on PA15 (SCL) / PA16 (SDA) ==================== */

static void scl_low(void)
{
    DL_GPIO_enableOutput(GPIOA, TOF_SCL_MASK);
}

static int scl_high(void)
{
    uint32_t spins = 0U;
    DL_GPIO_disableOutput(GPIOA, TOF_SCL_MASK);
    while (DL_GPIO_readPins(GPIOA, TOF_SCL_MASK) == 0U) {
        if (++spins >= I2C_STRETCH_SPIN_CAP) {
            return 0;
        }
    }
    return 1;
}

static void sda_low(void)
{
    DL_GPIO_enableOutput(GPIOA, TOF_SDA_MASK);
}

static void sda_high(void)
{
    DL_GPIO_disableOutput(GPIOA, TOF_SDA_MASK);
}

static uint8_t sda_read(void)
{
    return (DL_GPIO_readPins(GPIOA, TOF_SDA_MASK) != 0U) ? 1U : 0U;
}

static uint8_t scl_read(void)
{
    return (DL_GPIO_readPins(GPIOA, TOF_SCL_MASK) != 0U) ? 1U : 0U;
}

static void i2c_half_delay(void)
{
    short_delay(I2C_HALF_BIT_LOOPS);
}

static void i2c_stop(void)
{
    sda_low();
    i2c_half_delay();
    (void)scl_high();
    i2c_half_delay();
    sda_high();
    i2c_half_delay();
}

static int i2c_start(void)
{
    sda_high();
    if (!scl_high()) {
        return 0;
    }
    i2c_half_delay();
    sda_low();
    i2c_half_delay();
    scl_low();
    i2c_half_delay();
    return 1;
}

static int i2c_write_byte(uint8_t b)
{
    uint8_t mask;
    uint8_t nack;

    for (mask = 0x80U; mask != 0U; mask >>= 1) {
        if ((b & mask) != 0U) {
            sda_high();
        } else {
            sda_low();
        }
        i2c_half_delay();
        if (!scl_high()) {
            return 0;
        }
        i2c_half_delay();
        scl_low();
    }

    sda_high();
    i2c_half_delay();
    if (!scl_high()) {
        return 0;
    }
    i2c_half_delay();
    nack = sda_read();
    scl_low();
    i2c_half_delay();
    return (nack == 0U) ? 1 : 0;
}

static int i2c_read_byte(uint8_t *out, uint8_t send_ack)
{
    uint8_t b = 0U;
    unsigned i;

    sda_high();
    for (i = 0U; i < 8U; ++i) {
        b <<= 1;
        i2c_half_delay();
        if (!scl_high()) {
            return 0;
        }
        i2c_half_delay();
        if (sda_read() != 0U) {
            b |= 1U;
        }
        scl_low();
    }

    if (send_ack != 0U) {
        sda_low();
    } else {
        sda_high();
    }
    i2c_half_delay();
    if (!scl_high()) {
        sda_high();
        return 0;
    }
    i2c_half_delay();
    scl_low();
    sda_high();
    i2c_half_delay();
    *out = b;
    return 1;
}

static void i2c_bus_recover(void)
{
    unsigned i;
    sda_high();
    for (i = 0U; i < 9U; ++i) {
        (void)scl_high();
        i2c_half_delay();
        if (sda_read() != 0U) {
            break;
        }
        scl_low();
        i2c_half_delay();
    }
    i2c_stop();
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
    DL_GPIO_disableOutput(GPIOA, TOF_SCL_MASK | TOF_SDA_MASK);
    DL_GPIO_clearPins(GPIOA, TOF_SCL_MASK | TOF_SDA_MASK);

    DL_GPIO_initDigitalInputFeatures(
        TOF_SCL_PINCM, DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_PULL_UP,
        DL_GPIO_HYSTERESIS_DISABLE, DL_GPIO_WAKEUP_DISABLE);
    DL_GPIO_initDigitalInputFeatures(
        TOF_SDA_PINCM, DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_PULL_UP,
        DL_GPIO_HYSTERESIS_DISABLE, DL_GPIO_WAKEUP_DISABLE);
    short_delay(512U);
    i2c_bus_recover();
    g_i2c_on = 1U;
}

/* ==================== TofI2cOps callbacks ==================== */

static int ops_probe(void *ctx, uint8_t addr7)
{
    int ok;
    (void)ctx;
    if (g_i2c_on == 0U) {
        return 0;
    }
    ++g_i2c_txns;
    if (!i2c_start()) {
        ++g_i2c_nacks;
        i2c_stop();
        return 0;
    }
    ok = i2c_write_byte((uint8_t)(addr7 << 1));
    i2c_stop();
    if (!ok) {
        ++g_i2c_nacks;
    }
    return ok;
}

static int ops_write_reg(uint8_t addr7, const uint8_t *hdr, size_t hdr_len,
                         const uint8_t *data, size_t len)
{
    size_t i;
    if (g_i2c_on == 0U) {
        return 0;
    }
    ++g_i2c_txns;
    if (!i2c_start() || !i2c_write_byte((uint8_t)(addr7 << 1))) {
        ++g_i2c_nacks;
        i2c_stop();
        return 0;
    }
    for (i = 0U; i < hdr_len; ++i) {
        if (!i2c_write_byte(hdr[i])) {
            ++g_i2c_nacks;
            i2c_stop();
            return 0;
        }
    }
    for (i = 0U; i < len; ++i) {
        if (!i2c_write_byte(data[i])) {
            ++g_i2c_nacks;
            i2c_stop();
            return 0;
        }
    }
    i2c_stop();
    return 1;
}

static int ops_read_reg(uint8_t addr7, const uint8_t *hdr, size_t hdr_len,
                        uint8_t *data, size_t len)
{
    size_t i;
    if (g_i2c_on == 0U || len == 0U) {
        return 0;
    }
    ++g_i2c_txns;
    if (!i2c_start() || !i2c_write_byte((uint8_t)(addr7 << 1))) {
        ++g_i2c_nacks;
        i2c_stop();
        return 0;
    }
    for (i = 0U; i < hdr_len; ++i) {
        if (!i2c_write_byte(hdr[i])) {
            ++g_i2c_nacks;
            i2c_stop();
            return 0;
        }
    }
    /* Repeated START -> read phase */
    if (!i2c_start() || !i2c_write_byte((uint8_t)((addr7 << 1) | 1U))) {
        ++g_i2c_nacks;
        i2c_stop();
        return 0;
    }
    for (i = 0U; i < len; ++i) {
        uint8_t ack = (i + 1U < len) ? 1U : 0U;
        if (!i2c_read_byte(&data[i], ack)) {
            ++g_i2c_nacks;
            i2c_stop();
            return 0;
        }
    }
    i2c_stop();
    return 1;
}

static int ops_write_reg8(void *ctx, uint8_t addr7, uint8_t reg, const uint8_t *data, size_t len)
{
    (void)ctx;
    return ops_write_reg(addr7, &reg, 1U, data, len);
}

static int ops_read_reg8(void *ctx, uint8_t addr7, uint8_t reg, uint8_t *data, size_t len)
{
    (void)ctx;
    return ops_read_reg(addr7, &reg, 1U, data, len);
}

static int ops_write_reg16(void *ctx, uint8_t addr7, uint16_t reg, const uint8_t *data, size_t len)
{
    uint8_t hdr[2];
    (void)ctx;
    hdr[0] = (uint8_t)((reg >> 8) & 0xFFU);
    hdr[1] = (uint8_t)(reg & 0xFFU);
    return ops_write_reg(addr7, hdr, 2U, data, len);
}

static int ops_read_reg16(void *ctx, uint8_t addr7, uint16_t reg, uint8_t *data, size_t len)
{
    uint8_t hdr[2];
    (void)ctx;
    hdr[0] = (uint8_t)((reg >> 8) & 0xFFU);
    hdr[1] = (uint8_t)(reg & 0xFFU);
    return ops_read_reg(addr7, hdr, 2U, data, len);
}

static void ops_delay_ms(void *ctx, uint32_t ms)
{
    (void)ctx;
    delay_ms(ms);
}

static uint32_t ops_get_ms(void *ctx)
{
    (void)ctx;
    return g_ticks_ms;
}

static void init_tof_struct(void)
{
    TofI2cOps ops;
    ops.ctx = NULL;
    ops.probe = ops_probe;
    ops.write_reg8 = ops_write_reg8;
    ops.read_reg8 = ops_read_reg8;
    ops.write_reg16 = ops_write_reg16;
    ops.read_reg16 = ops_read_reg16;
    ops.delay_ms = ops_delay_ms;
    ops.get_ms = ops_get_ms;
    tof_device_reset(&g_tof, &ops, TOF_I2C_ADDR_DEFAULT);
}

/* ==================== CLI Commands ==================== */

static void print_status(void)
{
    size_t p = 0U;
    p = tof_buf_str(g_tx_buf, sizeof(g_tx_buf), p, "STATUS i2c=");
    p = tof_buf_str(g_tx_buf, sizeof(g_tx_buf), p, g_i2c_on ? "ON(PA15=SCL,PA16=SDA)" : "OFF");
    if (g_i2c_on != 0U) {
        p = tof_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " idle=(");
        p = tof_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, scl_read());
        p = tof_buf_str(g_tx_buf, sizeof(g_tx_buf), p, ",");
        p = tof_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, sda_read());
        p = tof_buf_str(g_tx_buf, sizeof(g_tx_buf), p, ")");
    }
    p = tof_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " chip=");
    p = tof_buf_str(g_tx_buf, sizeof(g_tx_buf), p, tof_chip_name(g_tof.chip));
    p = tof_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " init=");
    p = tof_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, g_tof.initialized);
    p = tof_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " ok=");
    p = tof_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, g_tof.read_ok);
    p = tof_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " fail=");
    p = tof_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, g_tof.read_fail);
    p = tof_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " last_mm=");
    p = tof_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, g_tof.last_mm);
    p = tof_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " u0err=");
    p = tof_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, g_u0_rx.hw_errors);
    p = tof_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " ms=");
    p = tof_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, g_ticks_ms);
    p = tof_buf_str(g_tx_buf, sizeof(g_tx_buf), p, "\r\n");
    u0_str(g_tx_buf);
}

static void do_scan(void)
{
    size_t p = 0U;
    uint8_t addr;
    unsigned found = 0U;

    if (g_i2c_on == 0U) {
        u0_str("ERR send TOFON first\r\n");
        return;
    }
    p = tof_buf_str(g_tx_buf, sizeof(g_tx_buf), p, "SCAN(SCL=");
    p = tof_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, scl_read());
    p = tof_buf_str(g_tx_buf, sizeof(g_tx_buf), p, ",SDA=");
    p = tof_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, sda_read());
    p = tof_buf_str(g_tx_buf, sizeof(g_tx_buf), p, "):");
    for (addr = 0x08U; addr <= 0x77U; ++addr) {
        if (ops_probe(NULL, addr)) {
            p = tof_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " 0x");
            p = tof_buf_hex2(g_tx_buf, sizeof(g_tx_buf), p, addr);
            ++found;
        }
    }
    if (found == 0U) {
        p = tof_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " NONE");
    }
    p = tof_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " count=");
    p = tof_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, found);
    p = tof_buf_str(g_tx_buf, sizeof(g_tx_buf), p, "\r\n");
    u0_str(g_tx_buf);
}

static void do_tofon(void)
{
    size_t p = 0U;
    int ok;

    i2c_hw_on();
    init_tof_struct();
    ok = tof_detect_and_init(&g_tof);

    p = tof_buf_str(g_tx_buf, sizeof(g_tx_buf), p, ok ? "OK TOFON " : "WARN TOFON ");
    p = tof_buf_str(g_tx_buf, sizeof(g_tx_buf), p, "idle=(");
    p = tof_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, scl_read());
    p = tof_buf_str(g_tx_buf, sizeof(g_tx_buf), p, ",");
    p = tof_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, sda_read());
    p = tof_buf_str(g_tx_buf, sizeof(g_tx_buf), p, ") chip=");
    p = tof_buf_str(g_tx_buf, sizeof(g_tx_buf), p, tof_chip_name(g_tof.chip));
    p = tof_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " id=");
    p = tof_buf_hex2(g_tx_buf, sizeof(g_tx_buf), p, g_tof.id_bytes[0]);
    p = tof_buf_str(g_tx_buf, sizeof(g_tx_buf), p, ":");
    p = tof_buf_hex2(g_tx_buf, sizeof(g_tx_buf), p, g_tof.id_bytes[1]);
    p = tof_buf_str(g_tx_buf, sizeof(g_tx_buf), p, ":");
    p = tof_buf_hex2(g_tx_buf, sizeof(g_tx_buf), p, g_tof.id_bytes[2]);
    p = tof_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " init=");
    p = tof_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, g_tof.initialized);
    p = tof_buf_str(g_tx_buf, sizeof(g_tx_buf), p, "\r\n");
    u0_str(g_tx_buf);
}

static void print_one_reading(uint8_t idx, const TofReading *r, int ok)
{
    size_t p = 0U;
    p = tof_buf_str(g_tx_buf, sizeof(g_tx_buf), p, "TOF");
    if (idx > 0U) {
        p = tof_buf_str(g_tx_buf, sizeof(g_tx_buf), p, "[");
        p = tof_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, idx);
        p = tof_buf_str(g_tx_buf, sizeof(g_tx_buf), p, "]");
    }
    p = tof_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " chip=");
    p = tof_buf_str(g_tx_buf, sizeof(g_tx_buf), p, tof_chip_name(g_tof.chip));
    if (ok) {
        p = tof_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " mm=");
        p = tof_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, r->mm);
        p = tof_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " status=");
        p = tof_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, r->status);
        p = tof_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " valid=");
        p = tof_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, r->valid);
    } else {
        p = tof_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " ERR read_failed");
    }
    p = tof_buf_str(g_tx_buf, sizeof(g_tx_buf), p, "\r\n");
    u0_str(g_tx_buf);
}

static void do_readn(uint8_t count)
{
    uint8_t i;
    uint32_t sum = 0U;
    uint32_t valid_cnt = 0U;
    uint16_t min_mm = 65535U;
    uint16_t max_mm = 0U;

    if (g_i2c_on == 0U || g_tof.initialized == 0U) {
        u0_str("ERR send TOFON and confirm init=1 first\r\n");
        return;
    }

    for (i = 1U; i <= count; ++i) {
        TofReading r;
        int ok = tof_read_mm(&g_tof, &r);
        print_one_reading((count > 1U) ? i : 0U, &r, ok);
        if (ok && r.valid != 0U) {
            sum += r.mm;
            ++valid_cnt;
            if (r.mm < min_mm) { min_mm = r.mm; }
            if (r.mm > max_mm) { max_mm = r.mm; }
        }
        if (i < count) {
            delay_ms(40U);
        }
    }

    if (count > 1U) {
        size_t p = 0U;
        p = tof_buf_str(g_tx_buf, sizeof(g_tx_buf), p, "SUMMARY valid=");
        p = tof_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, valid_cnt);
        p = tof_buf_str(g_tx_buf, sizeof(g_tx_buf), p, "/");
        p = tof_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, count);
        if (valid_cnt > 0U) {
            p = tof_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " min_mm=");
            p = tof_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, min_mm);
            p = tof_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " max_mm=");
            p = tof_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, max_mm);
            p = tof_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " avg_mm=");
            p = tof_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, sum / valid_cnt);
        }
        p = tof_buf_str(g_tx_buf, sizeof(g_tx_buf), p, "\r\n");
        u0_str(g_tx_buf);
    }
}

static void handle_line(const char *text)
{
    TofCliCmd cmd;
    if (!tof_parse_cli(text, &cmd)) {
        ++g_bad_cmds;
        u0_str("ERR invalid cmd; send HELP\r\n");
        return;
    }
    switch (cmd.kind) {
        case TOF_CLI_PING:
            u0_str("PONG MSPM0G3507 TOF_TEST v1.0\r\n");
            break;
        case TOF_CLI_HELP:
            u0_str("CMDS: PING | STATUS | TOFON | TOFOFF | SCAN | READ | READN <1..20>\r\n");
            break;
        case TOF_CLI_STATUS:
            print_status();
            break;
        case TOF_CLI_TOFON:
            do_tofon();
            break;
        case TOF_CLI_TOFOFF:
            i2c_hw_off();
            init_tof_struct();
            u0_str("OK TOFOFF PA15/PA16 high-Z\r\n");
            break;
        case TOF_CLI_SCAN:
            do_scan();
            break;
        case TOF_CLI_READ:
            do_readn(1U);
            break;
        case TOF_CLI_READN:
            do_readn(cmd.count);
            break;
        default:
            ++g_bad_cmds;
            u0_str("ERR unknown\r\n");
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

    DL_SYSCTL_setMCLKDivider(DL_SYSCTL_MCLK_DIVIDER_DISABLE);
    DL_SYSCTL_setSYSOSCFreq(DL_SYSCTL_SYSOSC_FREQ_BASE);
    DL_SYSCTL_setULPCLKDivider(DL_SYSCTL_ULPCLK_DIV_1);

    DL_GPIO_reset(GPIOA);
    DL_GPIO_enablePower(GPIOA);

    DL_UART_reset(UART0);
    DL_UART_enablePower(UART0);
    short_delay(128U);

    /* UART0 on PA10/PA11 only; PA15/PA16 remain OFF high-Z at startup. */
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

    tof_line_reset(&g_pc_line);
    init_tof_struct();
    g_i2c_on = 0U;

    SysTick_Config(CPU_HZ / 1000U);
    NVIC_SetPriority(SysTick_IRQn, 2U);
    NVIC_SetPriority(UART0_INT_IRQn, 1U);
    NVIC_ClearPendingIRQ(UART0_INT_IRQn);
    NVIC_EnableIRQ(UART0_INT_IRQn);
}

int main(void)
{
    hw_init();
    u0_str("\r\nMSPM0G3507 TOF_TEST v1.0 | PA15=SCL PA16=SDA OFF at startup | send TOFON\r\n");
    print_status();

    for (;;) {
        uint8_t byte = 0U;
        unsigned budget = 0U;
        while (budget < 64U) {
            int rc = ring_pop(&g_u0_rx, &byte);
            int lrc;
            if (rc == 0) {
                break;
            }
            ++budget;
            if (rc < 0) {
                tof_line_reset(&g_pc_line);
                continue;
            }
            lrc = tof_line_push(&g_pc_line, byte);
            if (lrc > 0) {
                handle_line(g_pc_line.buf);
                tof_line_reset(&g_pc_line);
            } else if (lrc < 0) {
                ++g_bad_cmds;
                u0_str("ERR line too long\r\n");
            }
        }
    }
}
