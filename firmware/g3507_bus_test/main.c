/*
 * MSPM0G3507 Half-Duplex Bus Servo UART3 + Candidate Pin Health Test Firmware (v1.1)
 *
 * Verified pinout on new MSPM0G3507 core board + TI mspm0g350x.h:
 *   - UART0 (PC CH340 USB):  PA10 = TX (PINCM21 PF2), PA11 = RX (PINCM22 PF2, pull-up)
 *   - UART3 (Single-wire half-duplex bus servos via BSS138 3.3V<->5V level shifter):
 *                            PB2 = TX (PINCM15 PF2, enabled ONLY during TX then Hi-Z!)
 *                            PB3 = RX (PINCM16 PF2, pull-up)
 *                            Both OFF / high-Z at startup until explicit BUSON command!
 *   - PINCHECK candidates (read-only PU/PD check when UART3 is OFF):
 *                            PB2, PB3, PA15 (TIMA0_CCP2), PB17 (TIMA0_CCP2),
 *                            PA12 (TIMG0_CCP0), PB18 (TIMA1_CCP1)
 *   - Reserved / untouched:  PA18 (BSL), PA19/PA20 (SWD), PA25/PA26 (damaged),
 *                            PB19 (external pull-up), PA8/PA9 (K230).
 *
 * Clock: Internal 32 MHz SYSOSC -> MCLK = 32 MHz (PD1: UART3), ULPCLK = 32 MHz (PD0: UART0).
 * Baud:  115200 8N1 (16x oversampling, IBRD=17, FBRD=23 -> ~115212 baud, +0.01% error).
 * Safety:
 *   - Zero bus TX, zero movement, zero PWM at boot.
 *   - Half-duplex TX enable: PB2 stays UNCONNECTED (Hi-Z) when idle/receiving so external
 *     5V bus servos can drive the shared S line cleanly via BSS138 without TX contention.
 *   - READ / READALL only send unicast CMD 28/27/26 for IDs 1..3.
 *   - MOVE checks live READ_POS, step <= 180, vin >= 5800 mV, temp <= 65 C, and safe per-ID bounds
 *     BEFORE transmitting CMD 1 SERVO_MOVE_TIME_WRITE.
 *   - Zero stdio/snprintf, zero heap, bounded hardware waits.
 */

#include "bus_protocol.h"

#include <ti/driverlib/dl_gpio.h>
#include <ti/driverlib/dl_uart_main.h>
#include <ti/driverlib/m0p/dl_sysctl.h>

enum {
    CPU_HZ = 32000000UL,
    RX_RING_SIZE = 256U,
    ISR_FIFO_DRAIN_MAX = 16U,
    TX_TIMEOUT_MS = 50U,
    TX_SPIN_CAP = 200000UL,
    BUS_REPLY_TIMEOUT_MS = 120U,
    TX_BUF_CAP = 224U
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
static UartRing g_u3_rx;
static BusLine g_pc_line;
static BusRxParser g_bus_parser;
static char g_tx_buf[TX_BUF_CAP];
static uint8_t g_bus_on;
static uint32_t g_tx_frames;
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

static void uart_isr_drain(UART_Regs *u, UartRing *ring, uint8_t flush_on_err)
{
    uint32_t err = DL_UART_getRawInterruptStatus(u, UART_ERR_INT_MASK);
    unsigned count = 0U;

    DL_UART_clearInterruptStatus(u, err | DL_UART_INTERRUPT_RX);
    if (err != 0U) {
        ++ring->hw_errors;
        if (flush_on_err != 0U) {
            ring->gap = 1U;
        }
    }

    while (!DL_UART_isRXFIFOEmpty(u) && count < ISR_FIFO_DRAIN_MAX) {
        uint32_t word = u->RXDATA;
        ++count;
        if ((word & UART_RXDATA_ERR_MASK) != 0U) {
            ++ring->hw_errors;
            if (flush_on_err != 0U) {
                ring->gap = 1U;
            }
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

void UART0_IRQHandler(void)
{
    uart_isr_drain(UART0, &g_u0_rx, 1U);
}

void UART3_IRQHandler(void)
{
    /* Binary 0x55 0x55 + checksum stream: drop only the bad byte, do not wipe queued replies. */
    uart_isr_drain(UART3, &g_u3_rx, 0U);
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

static void ring_flush(UartRing *ring)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    ring->tail = ring->head;
    ring->gap = 0U;
    __set_PRIMASK(primask);
}

static int uart_write_raw(UART_Regs *u, const uint8_t *data, size_t len)
{
    uint32_t start = g_ticks_ms;
    size_t i;
    for (i = 0U; i < len; ++i) {
        uint32_t spins = 0U;
        while (DL_UART_isTXFIFOFull(u)) {
            if ((uint32_t)(g_ticks_ms - start) >= TX_TIMEOUT_MS || ++spins >= TX_SPIN_CAP) {
                return 0;
            }
        }
        DL_UART_transmitData(u, data[i]);
    }
    return 1;
}

static void u0_str(const char *s)
{
    size_t len = 0U;
    while (s[len] != '\0') {
        ++len;
    }
    (void)uart_write_raw(UART0, (const uint8_t *)s, len);
}

static void bus_hw_off(void)
{
    if (g_bus_on != 0U) {
        NVIC_DisableIRQ(UART3_INT_IRQn);
        DL_UART_disable(UART3);
    }
    /* Return PB2 / PB3 to unconnected high-Z inputs. */
    IOMUX->SECCFG.PINCM[IOMUX_PINCM15] = IOMUX_PINCM15_PF_UNCONNECTED;
    IOMUX->SECCFG.PINCM[IOMUX_PINCM16] = IOMUX_PINCM16_PF_UNCONNECTED;
    g_bus_on = 0U;
}

static void bus_hw_on(void)
{
    const DL_UART_ClockConfig clk = {
        DL_UART_CLOCK_BUSCLK,
        DL_UART_CLOCK_DIVIDE_RATIO_1
    };
    const DL_UART_Config cfg = {
        DL_UART_MODE_NORMAL,
        DL_UART_DIRECTION_TX_RX,
        DL_UART_FLOW_CONTROL_NONE,
        DL_UART_PARITY_NONE,
        DL_UART_WORD_LENGTH_8_BITS,
        DL_UART_STOP_BITS_ONE
    };

    NVIC_DisableIRQ(UART3_INT_IRQn);
    DL_UART_reset(UART3);
    DL_UART_enablePower(UART3);
    short_delay(128U);

    /* Half-duplex: keep PB2 high-Z when idle/receiving; only drive during TX. */
    IOMUX->SECCFG.PINCM[IOMUX_PINCM15] = IOMUX_PINCM15_PF_UNCONNECTED;
    DL_GPIO_initPeripheralInputFunctionFeatures(
        IOMUX_PINCM16,
        IOMUX_PINCM16_PF_UART3_RX,
        DL_GPIO_INVERSION_DISABLE,
        DL_GPIO_RESISTOR_PULL_UP,
        DL_GPIO_HYSTERESIS_DISABLE,
        DL_GPIO_WAKEUP_DISABLE);

    DL_UART_setClockConfig(UART3, &clk);
    DL_UART_init(UART3, &cfg);
    DL_UART_setOversampling(UART3, DL_UART_OVERSAMPLING_RATE_16X);
    DL_UART_setBaudRateDivisor(UART3, 17U, 23U); /* 115200 @ 32 MHz MCLK */
    DL_UART_enableFIFOs(UART3);
    DL_UART_setRXFIFOThreshold(UART3, DL_UART_RX_FIFO_LEVEL_ONE_ENTRY);
    DL_UART_clearInterruptStatus(
        UART3, UART_ERR_INT_MASK | DL_UART_INTERRUPT_RX | DL_UART_INTERRUPT_EOT_DONE);
    DL_UART_enableInterrupt(UART3, UART_ERR_INT_MASK | DL_UART_INTERRUPT_RX);
    DL_UART_enable(UART3);

    ring_flush(&g_u3_rx);
    bus_parser_reset(&g_bus_parser);
    NVIC_SetPriority(UART3_INT_IRQn, 0U);
    NVIC_ClearPendingIRQ(UART3_INT_IRQn);
    NVIC_EnableIRQ(UART3_INT_IRQn);
    g_bus_on = 1U;
}

static int bus_uart3_tx_halfduplex(const uint8_t *data, size_t len)
{
    uint32_t start;
    uint32_t spins = 0U;
    size_t i;
    int ok = 1;

    if (g_bus_on == 0U || data == NULL || len == 0U) {
        return 0;
    }

    /* Connect PB2 to UART3_TX only while transmitting; UART3 TX idles HIGH so switch is glitch-free. */
    DL_GPIO_initPeripheralOutputFunction(IOMUX_PINCM15, IOMUX_PINCM15_PF_UART3_TX);
    short_delay(32U);

    start = g_ticks_ms;
    for (i = 0U; i < len; ++i) {
        spins = 0U;
        while (DL_UART_isTXFIFOFull(UART3)) {
            if ((uint32_t)(g_ticks_ms - start) >= TX_TIMEOUT_MS || ++spins >= TX_SPIN_CAP) {
                ok = 0;
                break;
            }
        }
        if (!ok) {
            break;
        }
        if (i + 1U == len) {
            /*
             * Atomically push the final byte and clear EOT_DONE. At 115200 baud the final byte
             * needs ~86.8 us (~2777 cycles) to leave the serializer, so EOT_DONE is guaranteed
             * to stay 0 until the final stop bit has completely finished on the wire.
             */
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
                ok = 0;
                break;
            }
        }
    }

    /* Immediately release PB2 back to Hi-Z so the addressed servo can drive the shared S line. */
    IOMUX->SECCFG.PINCM[IOMUX_PINCM15] = IOMUX_PINCM15_PF_UNCONNECTED;
    DL_UART_clearInterruptStatus(UART3, DL_UART_INTERRUPT_EOT_DONE);
    return ok;
}

static int bus_query_cmd(uint8_t id, uint8_t cmd, BusReply *reply)
{
    uint8_t pkt[6];
    size_t n;
    uint32_t start;

    if (g_bus_on == 0U) {
        return 0;
    }
    n = bus_build_read_cmd(id, cmd, pkt);
    if (n == 0U) {
        return 0;
    }

    ring_flush(&g_u3_rx);
    g_bus_parser.len = 0U;

    if (!bus_uart3_tx_halfduplex(pkt, n)) {
        return 0;
    }
    ++g_tx_frames;

    start = g_ticks_ms;
    {
        uint32_t spins = 0U;
        while ((uint32_t)(g_ticks_ms - start) < BUS_REPLY_TIMEOUT_MS && ++spins < 800000UL) {
            uint8_t b = 0U;
            int rc = ring_pop(&g_u3_rx, &b);
            if (rc > 0) {
                if (bus_parser_feed(&g_bus_parser, b, id, cmd, reply)) {
                    return 1;
                }
            }
        }
    }
    return 0;
}

static void print_status(void)
{
    size_t p = 0U;
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, "STATUS bus=");
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, g_bus_on ? "ON(UART3 PB2/PB3 HD)" : "OFF");
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " tx=");
    p = bus_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, g_tx_frames);
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " rx_ok=");
    p = bus_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, g_bus_parser.accepted_frames);
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " echo=");
    p = bus_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, g_bus_parser.echo_frames);
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " badchk=");
    p = bus_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, g_bus_parser.bad_checksums);
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " u3err=");
    p = bus_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, g_u3_rx.hw_errors);
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " u0err=");
    p = bus_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, g_u0_rx.hw_errors);
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " ms=");
    p = bus_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, g_ticks_ms);
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " badcmd=");
    p = bus_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, g_bad_cmds);
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, "\r\n");
    u0_str(g_tx_buf);
}

static void check_pin_pupd(
    GPIO_Regs *port, uint32_t pincm, uint32_t mask, uint32_t *pu, uint32_t *pd)
{
    DL_GPIO_disableOutput(port, mask);
    DL_GPIO_initDigitalInputFeatures(
        pincm, DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_PULL_UP,
        DL_GPIO_HYSTERESIS_DISABLE, DL_GPIO_WAKEUP_DISABLE);
    short_delay(4096U);
    *pu = (DL_GPIO_readPins(port, mask) != 0U) ? 1U : 0U;

    DL_GPIO_initDigitalInputFeatures(
        pincm, DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_PULL_DOWN,
        DL_GPIO_HYSTERESIS_DISABLE, DL_GPIO_WAKEUP_DISABLE);
    short_delay(4096U);
    *pd = (DL_GPIO_readPins(port, mask) != 0U) ? 1U : 0U;

    /* Restore pin to reset unconnected state. */
    IOMUX->SECCFG.PINCM[pincm] = 0U;
}

static size_t append_pin_res(
    size_t p, const char *name, GPIO_Regs *port, uint32_t pincm, uint32_t mask)
{
    uint32_t pu = 0U, pd = 0U;
    check_pin_pupd(port, pincm, mask, &pu, &pd);
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " ");
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, name);
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, "(");
    p = bus_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, pu);
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, ",");
    p = bus_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, pd);
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, ")");
    return p;
}

static void run_pincheck(void)
{
    size_t p = 0U;
    if (g_bus_on != 0U) {
        u0_str("ERR PINCHECK requires BUSOFF first\r\n");
        return;
    }
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, "PINCHECK(PU,PD):");
    p = append_pin_res(p, "PB2",  GPIOB, IOMUX_PINCM15, DL_GPIO_PIN_2);
    p = append_pin_res(p, "PB3",  GPIOB, IOMUX_PINCM16, DL_GPIO_PIN_3);
    p = append_pin_res(p, "PA15", GPIOA, IOMUX_PINCM37, DL_GPIO_PIN_15);
    p = append_pin_res(p, "PB17", GPIOB, IOMUX_PINCM43, DL_GPIO_PIN_17);
    p = append_pin_res(p, "PA12", GPIOA, IOMUX_PINCM34, DL_GPIO_PIN_12);
    p = append_pin_res(p, "PB18", GPIOB, IOMUX_PINCM44, DL_GPIO_PIN_18);
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " expect=(1,0)\r\n");
    u0_str(g_tx_buf);
}

static void do_read_servo(uint8_t id)
{
    BusReply rp_pos, rp_vin, rp_tmp;
    int ok_pos, ok_vin, ok_tmp;
    size_t p = 0U;

    if (g_bus_on == 0U) {
        u0_str("ERR send BUSON first\r\n");
        return;
    }

    ok_pos = bus_query_cmd(id, BUS_CMD_POS_READ, &rp_pos);
    delay_ms(4U);
    ok_vin = bus_query_cmd(id, BUS_CMD_VIN_READ, &rp_vin);
    delay_ms(4U);
    ok_tmp = bus_query_cmd(id, BUS_CMD_TEMP_READ, &rp_tmp);

    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, "SERVO ID=");
    p = bus_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, id);
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " pos=");
    if (ok_pos && rp_pos.param_len == 2U) {
        p = bus_buf_i32(g_tx_buf, sizeof(g_tx_buf), p, (int32_t)bus_decode_i16_le(rp_pos.params));
    } else {
        p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, "NA");
    }
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " vin_mV=");
    if (ok_vin && rp_vin.param_len == 2U) {
        p = bus_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, bus_decode_u16_le(rp_vin.params));
    } else {
        p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, "NA");
    }
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " temp_C=");
    if (ok_tmp && rp_tmp.param_len == 1U) {
        p = bus_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, rp_tmp.params[0]);
    } else {
        p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, "NA");
    }
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, "\r\n");
    u0_str(g_tx_buf);
}

static void do_safe_move(uint8_t id, uint16_t target, uint16_t ms)
{
    BusReply rp_pos, rp_vin, rp_tmp;
    int32_t before;
    int32_t delta;
    uint16_t vin;
    uint8_t temp;
    uint8_t pkt[10];
    size_t n;
    size_t p = 0U;

    if (g_bus_on == 0U) {
        u0_str("ERR send BUSON first\r\n");
        return;
    }
    if (!bus_query_cmd(id, BUS_CMD_POS_READ, &rp_pos) || rp_pos.param_len != 2U) {
        u0_str("ERR pre-move READ_POS failed; aborted\r\n");
        return;
    }
    before = (int32_t)bus_decode_i16_le(rp_pos.params);
    delta = (int32_t)target - before;
    if (delta < 0) {
        delta = -delta;
    }
    if ((uint32_t)delta > BUS_MAX_STEP) {
        u0_str("ERR step > 180; aborted\r\n");
        return;
    }

    delay_ms(4U);
    if (!bus_query_cmd(id, BUS_CMD_VIN_READ, &rp_vin) || rp_vin.param_len != 2U) {
        u0_str("ERR pre-move READ_VIN failed; aborted\r\n");
        return;
    }
    vin = bus_decode_u16_le(rp_vin.params);
    if (vin < BUS_MIN_VIN_MV) {
        u0_str("ERR under-voltage (<5800mV); aborted\r\n");
        return;
    }

    delay_ms(4U);
    if (!bus_query_cmd(id, BUS_CMD_TEMP_READ, &rp_tmp) || rp_tmp.param_len != 1U) {
        u0_str("ERR pre-move READ_TEMP failed; aborted\r\n");
        return;
    }
    temp = rp_tmp.params[0];
    if (temp > BUS_MAX_TEMP_C) {
        u0_str("ERR over-temp (>65C); aborted\r\n");
        return;
    }

    n = bus_build_move_cmd(id, target, ms, pkt);
    if (n == 0U || !bus_uart3_tx_halfduplex(pkt, n)) {
        u0_str("ERR move build/tx failed\r\n");
        return;
    }
    ++g_tx_frames;

    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, "OK MOVE_SENT ID=");
    p = bus_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, id);
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " from=");
    p = bus_buf_i32(g_tx_buf, sizeof(g_tx_buf), p, before);
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " to=");
    p = bus_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, target);
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " ms=");
    p = bus_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, ms);
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " vin=");
    p = bus_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, vin);
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, " temp=");
    p = bus_buf_u32(g_tx_buf, sizeof(g_tx_buf), p, temp);
    p = bus_buf_str(g_tx_buf, sizeof(g_tx_buf), p, "\r\n");
    u0_str(g_tx_buf);
}

static void do_unload(uint8_t id)
{
    uint8_t pkt[7];
    size_t n;
    if (g_bus_on == 0U) {
        u0_str("ERR send BUSON first\r\n");
        return;
    }
    n = bus_build_unload_cmd(id, pkt);
    if (n == 0U || !bus_uart3_tx_halfduplex(pkt, n)) {
        u0_str("ERR unload failed\r\n");
        return;
    }
    ++g_tx_frames;
    u0_str("OK UNLOAD_SENT\r\n");
}

static void handle_line(const char *text)
{
    BusCliCmd cmd;
    if (!bus_parse_cli(text, &cmd)) {
        ++g_bad_cmds;
        u0_str("ERR invalid cmd/range; send HELP\r\n");
        return;
    }
    switch (cmd.kind) {
        case BUS_CLI_PING:
            u0_str("PONG MSPM0G3507 BUS_TEST v1.1\r\n");
            break;
        case BUS_CLI_HELP:
            u0_str("CMDS: PING | STATUS | PINCHECK | BUSON | BUSOFF | READ <1..3> | READALL | MOVE <1..3> <pos> <600..5000> | UNLOAD <1..3>\r\n");
            break;
        case BUS_CLI_STATUS:
            print_status();
            break;
        case BUS_CLI_PINCHECK:
            run_pincheck();
            break;
        case BUS_CLI_BUSON:
            bus_hw_on();
            u0_str("OK BUSON UART3(PB2=TX-HD,PB3=RX) 115200 8N1\r\n");
            break;
        case BUS_CLI_BUSOFF:
            bus_hw_off();
            u0_str("OK BUSOFF PB2/PB3 high-Z\r\n");
            break;
        case BUS_CLI_READ:
            do_read_servo(cmd.id);
            break;
        case BUS_CLI_READALL:
            do_read_servo(1U);
            do_read_servo(2U);
            do_read_servo(3U);
            break;
        case BUS_CLI_MOVE:
            do_safe_move(cmd.id, cmd.pos, cmd.duration_ms);
            break;
        case BUS_CLI_UNLOAD:
            do_unload(cmd.id);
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
    DL_GPIO_reset(GPIOB);
    DL_GPIO_enablePower(GPIOA);
    DL_GPIO_enablePower(GPIOB);

    DL_UART_reset(UART0);
    DL_UART_enablePower(UART0);
    short_delay(128U);

    /* UART0 on PA10/PA11 only; UART3 PB2/PB3 remain OFF high-Z at boot. */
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
    DL_UART_setBaudRateDivisor(UART0, 17U, 23U);
    DL_UART_enableFIFOs(UART0);
    DL_UART_setRXFIFOThreshold(UART0, DL_UART_RX_FIFO_LEVEL_ONE_ENTRY);
    DL_UART_clearInterruptStatus(UART0, UART_ERR_INT_MASK | DL_UART_INTERRUPT_RX);
    DL_UART_enableInterrupt(UART0, UART_ERR_INT_MASK | DL_UART_INTERRUPT_RX);
    DL_UART_enable(UART0);

    bus_line_reset(&g_pc_line);
    bus_parser_reset(&g_bus_parser);
    g_bus_on = 0U;

    SysTick_Config(CPU_HZ / 1000U);
    NVIC_SetPriority(SysTick_IRQn, 2U);
    NVIC_SetPriority(UART0_INT_IRQn, 1U);
    NVIC_ClearPendingIRQ(UART0_INT_IRQn);
    NVIC_EnableIRQ(UART0_INT_IRQn);
}

int main(void)
{
    hw_init();
    u0_str("\r\nMSPM0G3507 BUS_TEST v1.1 (half-duplex) | UART3 OFF at startup | send PINCHECK or BUSON\r\n");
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
                bus_line_reset(&g_pc_line);
                continue;
            }
            lrc = bus_line_push(&g_pc_line, byte);
            if (lrc > 0) {
                handle_line(g_pc_line.buf);
                bus_line_reset(&g_pc_line);
            } else if (lrc < 0) {
                ++g_bad_cmds;
                u0_str("ERR line too long\r\n");
            }
        }
    }
}
