/*
 * MSPM0G3507 <-> K230 Bidirectional UART Handshake Test (v1.1 - UART1 PA8/PA9)
 *
 * Pin map (verified against mspm0g350x.h and expansion board Uart1 5V/GND/A09/A08):
 *   - UART0 (PC CH340 Debug): PA10 = TX (PINCM21 PF2), PA11 = RX (PINCM22 PF2, pull-up)
 *   - UART1 (K230 4-pin hdr): PA8  = TX (PINCM19 PF2), PA9  = RX (PINCM20 PF2, pull-up)
 *   - Reserved / untouched:   PA18 (BSL), PA19/PA20 (SWD), PA25/PA26 (unused),
 *                             PB6/PB7, PB18/PB19, all other GPIOs stay at reset high-Z.
 *
 * Clock: Internal SYSOSC 32 MHz (ULPCLK = 32 MHz for UART0 & UART1 in PD0).
 * Baud:  115200 8N1 (16x oversampling, IBRD=17, FBRD=23 -> ~115212 baud, +0.01% error).
 * Safety: Zero servo/bus output, zero dynamic memory, zero stdio/snprintf, bounded waits.
 */

#include "comm_protocol.h"

#include <ti/driverlib/dl_gpio.h>
#include <ti/driverlib/dl_uart_main.h>
#include <ti/driverlib/m0p/dl_sysctl.h>

enum {
    CPU_HZ = 32000000UL,
    RX_RING_SIZE = 256U,      /* Must be 256 to wrap naturally with uint8_t indices. */
    ISR_FIFO_DRAIN_MAX = 16U, /* 4x hardware RX FIFO depth; prevents ISR livelock. */
    TX_TIMEOUT_MS = 50U,
    TX_SPIN_CAP = 200000UL,   /* Secondary hardware-wait bound even if SysTick stalls. */
    PING_PERIOD_MS = 1000U,
    LINK_STALE_MS = 3500U,
    MAIN_POLL_QUOTA = 64U,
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
static UartRing g_u1_rx;

/* Keep line accumulators and TX scratch buffer in static RAM, not on the stack. */
static CommLine g_pc_line;
static CommLine g_k230_line;
static char g_tx_buf[TX_BUF_CAP];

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

typedef struct {
    uint32_t tx_ping;
    uint32_t rx_pong;
    uint32_t rx_ping;
    uint32_t tx_pong;
    uint32_t rx_at_ok;
    uint32_t rx_at_bad;
    uint32_t rx_bad;
    uint32_t tx_u3_fail;
    uint32_t last_tx_seq;
    uint32_t last_tx_ms;
    uint32_t last_rx_ms;
    uint32_t last_rtt_ms;
    uint8_t have_rx;
    uint8_t have_rtt;
    uint8_t auto_ping;
} CommStats;

static CommStats g_stats;

static void power_settle_delay(void)
{
    volatile uint32_t i;
    for (i = 0U; i < 128U; ++i) {
        __NOP();
    }
}

void SysTick_Handler(void)
{
    ++g_ticks_ms;
}

static void uart_isr_drain(UART_Regs *u, UartRing *ring)
{
    uint32_t err = DL_UART_getRawInterruptStatus(u, UART_ERR_INT_MASK);
    unsigned count = 0U;

    DL_UART_clearInterruptStatus(u, err | DL_UART_INTERRUPT_RX);
    if (err != 0U) {
        ++ring->hw_errors;
        ring->gap = 1U;
    }

    while (!DL_UART_isRXFIFOEmpty(u) && count < ISR_FIFO_DRAIN_MAX) {
        uint32_t word = u->RXDATA; /* Read once: pops FIFO and captures error bits. */
        ++count;
        if ((word & UART_RXDATA_ERR_MASK) != 0U) {
            ++ring->hw_errors;
            ring->gap = 1U;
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
    uart_isr_drain(UART0, &g_u0_rx);
}

void UART1_IRQHandler(void)
{
    uart_isr_drain(UART1, &g_u1_rx);
}

/* Returns: 1 = byte read, 0 = empty, -1 = stream gap/error (buffer flushed). */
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

static int uart_write_bytes(UART_Regs *u, const char *data, size_t len)
{
    uint32_t start = g_ticks_ms;
    size_t i;

    for (i = 0U; i < len; ++i) {
        uint32_t spins = 0U;
        while (DL_UART_isTXFIFOFull(u)) {
            if ((uint32_t)(g_ticks_ms - start) >= TX_TIMEOUT_MS) {
                return 0;
            }
            if (++spins >= TX_SPIN_CAP) {
                return 0;
            }
        }
        DL_UART_transmitData(u, (uint8_t)data[i]);
    }
    return 1;
}

static void pc_write_len(const char *s, size_t len)
{
    (void)uart_write_bytes(UART0, s, len);
}

static void pc_print(const char *s)
{
    size_t len = 0U;
    while (s[len] != '\0') {
        ++len;
    }
    pc_write_len(s, len);
}

static void uart_configure_115200(UART_Regs *u)
{
    const DL_UART_ClockConfig clock = {
        DL_UART_CLOCK_BUSCLK,
        DL_UART_CLOCK_DIVIDE_RATIO_1
    };
    const DL_UART_Config config = {
        DL_UART_MODE_NORMAL,
        DL_UART_DIRECTION_TX_RX,
        DL_UART_FLOW_CONTROL_NONE,
        DL_UART_PARITY_NONE,
        DL_UART_WORD_LENGTH_8_BITS,
        DL_UART_STOP_BITS_ONE
    };

    DL_UART_setClockConfig(u, &clock);
    DL_UART_init(u, &config);
    DL_UART_setOversampling(u, DL_UART_OVERSAMPLING_RATE_16X);
    /* 32 MHz / (16 * (17 + 23/64)) = 115211.5 baud (+0.01%). */
    DL_UART_setBaudRateDivisor(u, 17U, 23U);
    DL_UART_enableFIFOs(u);
    DL_UART_setRXFIFOThreshold(u, DL_UART_RX_FIFO_LEVEL_ONE_ENTRY);
    DL_UART_clearInterruptStatus(u, 0xFFFFFFFFUL);
    DL_UART_enableInterrupt(u, DL_UART_INTERRUPT_RX | UART_ERR_INT_MASK);
    DL_UART_enable(u);
}

static void board_init(void)
{
    /* Internal 32 MHz SYSOSC: MCLK = 32 MHz, ULPCLK = 32 MHz (PD0 UART0 & UART1). */
    DL_SYSCTL_setMCLKDivider(DL_SYSCTL_MCLK_DIVIDER_DISABLE);
    DL_SYSCTL_setSYSOSCFreq(DL_SYSCTL_SYSOSC_FREQ_BASE);
    DL_SYSCTL_setULPCLKDivider(DL_SYSCTL_ULPCLK_DIV_1);

    /* Power GPIOA (for UART0/UART1 IOMUX), UART0, and UART1 only. */
    DL_GPIO_reset(GPIOA);
    DL_GPIO_enablePower(GPIOA);
    DL_UART_reset(UART0);
    DL_UART_reset(UART1);
    DL_UART_enablePower(UART0);
    DL_UART_enablePower(UART1);
    power_settle_delay();

    /* UART0 (PC USB-Serial CH340): PA10=TX, PA11=RX (pull-up prevents floating idle). */
    DL_GPIO_initPeripheralOutputFunction(IOMUX_PINCM21, IOMUX_PINCM21_PF_UART0_TX);
    DL_GPIO_initPeripheralInputFunctionFeatures(
        IOMUX_PINCM22, IOMUX_PINCM22_PF_UART0_RX,
        DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_PULL_UP,
        DL_GPIO_HYSTERESIS_DISABLE, DL_GPIO_WAKEUP_DISABLE);

    /* UART1 (K230 4-pin header): PA8=TX -> K230 IO10, PA9=RX <- K230 IO9 (pull-up). */
    DL_GPIO_initPeripheralOutputFunction(IOMUX_PINCM19, IOMUX_PINCM19_PF_UART1_TX);
    DL_GPIO_initPeripheralInputFunctionFeatures(
        IOMUX_PINCM20, IOMUX_PINCM20_PF_UART1_RX,
        DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_PULL_UP,
        DL_GPIO_HYSTERESIS_DISABLE, DL_GPIO_WAKEUP_DISABLE);

    uart_configure_115200(UART0);
    uart_configure_115200(UART1);

    /* Explicit 1 ms SysTick before enabling UART IRQs or performing timed TX waits. */
    (void)SysTick_Config(CPU_HZ / 1000UL);
    NVIC_SetPriority(SysTick_IRQn, 2U);
    NVIC_SetPriority(UART0_INT_IRQn, 1U);
    NVIC_SetPriority(UART1_INT_IRQn, 0U);
    NVIC_EnableIRQ(UART0_INT_IRQn);
    NVIC_EnableIRQ(UART1_INT_IRQn);
}

static void send_ping_to_k230(uint32_t now)
{
    uint32_t seq = g_stats.tx_ping + 1UL;
    size_t n = Comm_FormatPingG3507(g_tx_buf, sizeof(g_tx_buf), seq);
    if (uart_write_bytes(UART1, g_tx_buf, n)) {
        g_stats.tx_ping = seq;
        g_stats.last_tx_seq = seq;
        g_stats.last_tx_ms = now;
    } else {
        ++g_stats.tx_u3_fail;
    }
}

static void print_status(uint32_t now)
{
    CommFmt f;
    uint32_t u1_err = g_u1_rx.hw_errors;
    uint32_t u1_drop = g_u1_rx.sw_drops;
    int link_up = g_stats.have_rx && ((uint32_t)(now - g_stats.last_rx_ms) < LINK_STALE_MS);

    CommFmt_Init(&f, g_tx_buf, sizeof(g_tx_buf));
    CommFmt_Str(&f, "STAT ms=");
    CommFmt_U32(&f, now);
    CommFmt_Str(&f, " link=");
    CommFmt_Str(&f, link_up ? "UP" : "WAIT");
    CommFmt_Str(&f, " auto=");
    CommFmt_U32(&f, g_stats.auto_ping);
    CommFmt_Str(&f, " tx_ping=");
    CommFmt_U32(&f, g_stats.tx_ping);
    CommFmt_Str(&f, " rx_pong=");
    CommFmt_U32(&f, g_stats.rx_pong);
    CommFmt_Str(&f, " rx_ping=");
    CommFmt_U32(&f, g_stats.rx_ping);
    CommFmt_Str(&f, " tx_pong=");
    CommFmt_U32(&f, g_stats.tx_pong);
    CommFmt_Str(&f, " at_ok=");
    CommFmt_U32(&f, g_stats.rx_at_ok);
    CommFmt_Str(&f, " at_bad=");
    CommFmt_U32(&f, g_stats.rx_at_bad);
    CommFmt_Str(&f, " bad=");
    CommFmt_U32(&f, g_stats.rx_bad);
    CommFmt_Str(&f, " u1_err=");
    CommFmt_U32(&f, u1_err);
    CommFmt_Str(&f, " u1_drop=");
    CommFmt_U32(&f, u1_drop);
    CommFmt_Str(&f, " rtt=");
    if (g_stats.have_rtt) {
        CommFmt_U32(&f, g_stats.last_rtt_ms);
        CommFmt_Str(&f, "ms");
    } else {
        CommFmt_Str(&f, "--");
    }
    CommFmt_Str(&f, "\r\n");
    pc_write_len(g_tx_buf, f.len);
}

static void handle_k230_line(const char *line, uint32_t now)
{
    K230Msg msg = Comm_ParseK230Line(line);
    CommFmt f;

    if (msg.kind == K230_MSG_PING) {
        size_t n = Comm_FormatPongG3507(g_tx_buf, sizeof(g_tx_buf), msg.seq);
        ++g_stats.rx_ping;
        g_stats.have_rx = 1U;
        g_stats.last_rx_ms = now;
        if (uart_write_bytes(UART1, g_tx_buf, n)) {
            ++g_stats.tx_pong;
        } else {
            ++g_stats.tx_u3_fail;
        }
        CommFmt_Init(&f, g_tx_buf, sizeof(g_tx_buf));
        CommFmt_Str(&f, "[K230->G3507] PING seq=");
        CommFmt_U32(&f, msg.seq);
        CommFmt_Str(&f, " -> replied PONG\r\n");
        pc_write_len(g_tx_buf, f.len);
    } else if (msg.kind == K230_MSG_PONG) {
        ++g_stats.rx_pong;
        g_stats.have_rx = 1U;
        g_stats.last_rx_ms = now;
        CommFmt_Init(&f, g_tx_buf, sizeof(g_tx_buf));
        CommFmt_Str(&f, "[K230->G3507] PONG seq=");
        CommFmt_U32(&f, msg.seq);
        if (msg.seq == g_stats.last_tx_seq && g_stats.tx_ping > 0U) {
            g_stats.last_rtt_ms = (uint32_t)(now - g_stats.last_tx_ms);
            g_stats.have_rtt = 1U;
            CommFmt_Str(&f, " rtt=");
            CommFmt_U32(&f, g_stats.last_rtt_ms);
            CommFmt_Str(&f, "ms");
        }
        CommFmt_Str(&f, "\r\n");
        pc_write_len(g_tx_buf, f.len);
    } else if (msg.kind == K230_MSG_AT_OK) {
        ++g_stats.rx_at_ok;
        g_stats.have_rx = 1U;
        g_stats.last_rx_ms = now;
        CommFmt_Init(&f, g_tx_buf, sizeof(g_tx_buf));
        CommFmt_Str(&f, "[K230->G3507] @T OK seq=");
        CommFmt_U32(&f, msg.seq);
        CommFmt_Str(&f, "\r\n");
        pc_write_len(g_tx_buf, f.len);
    } else if (msg.kind == K230_MSG_AT_BAD) {
        ++g_stats.rx_at_bad;
        CommFmt_Init(&f, g_tx_buf, sizeof(g_tx_buf));
        CommFmt_Str(&f, "[K230->G3507] @T BAD: ");
        CommFmt_Sanitized(&f, line, 48U);
        CommFmt_Str(&f, "\r\n");
        pc_write_len(g_tx_buf, f.len);
    } else {
        ++g_stats.rx_bad;
        CommFmt_Init(&f, g_tx_buf, sizeof(g_tx_buf));
        CommFmt_Str(&f, "[K230->G3507] UNKNOWN: ");
        CommFmt_Sanitized(&f, line, 48U);
        CommFmt_Str(&f, "\r\n");
        pc_write_len(g_tx_buf, f.len);
    }
}

static void handle_pc_line(const char *line, uint32_t now)
{
    PcCmdKind cmd = Comm_ParsePcCommand(line);
    if (cmd == PC_CMD_PING) {
        pc_print("PONG MSPM0G3507\r\n");
    } else if (cmd == PC_CMD_STATUS) {
        print_status(now);
    } else if (cmd == PC_CMD_SEND) {
        send_ping_to_k230(now);
        pc_print("OK sent PING G3507 to K230\r\n");
    } else if (cmd == PC_CMD_AUTO_ON) {
        g_stats.auto_ping = 1U;
        pc_print("OK AUTO ON (1 Hz PING G3507)\r\n");
    } else if (cmd == PC_CMD_AUTO_OFF) {
        g_stats.auto_ping = 0U;
        pc_print("OK AUTO OFF\r\n");
    } else if (cmd == PC_CMD_RESET) {
        uint8_t keep_auto = g_stats.auto_ping;
        uint32_t primask = __get_PRIMASK();
        __disable_irq();
        g_u1_rx.hw_errors = 0U;
        g_u1_rx.sw_drops = 0U;
        __set_PRIMASK(primask);
        g_stats.tx_ping = 0U;
        g_stats.rx_pong = 0U;
        g_stats.rx_ping = 0U;
        g_stats.tx_pong = 0U;
        g_stats.rx_at_ok = 0U;
        g_stats.rx_at_bad = 0U;
        g_stats.rx_bad = 0U;
        g_stats.tx_u3_fail = 0U;
        g_stats.last_tx_seq = 0U;
        g_stats.have_rx = 0U;
        g_stats.have_rtt = 0U;
        g_stats.auto_ping = keep_auto;
        pc_print("OK counters reset\r\n");
    } else if (cmd == PC_CMD_HELP) {
        pc_print("Commands: HELP | PING | STATUS | SEND | AUTO ON | AUTO OFF | RESET\r\n");
        pc_print("UART0(PC): PA10=TX PA11=RX | UART1(K230): PA8=TX->IO10 PA9=RX<-IO9\r\n");
    } else {
        pc_print("ERR unknown command; send HELP\r\n");
    }
}

static void poll_k230(uint32_t now)
{
    unsigned i;
    for (i = 0U; i < MAIN_POLL_QUOTA; ++i) {
        uint8_t b = 0U;
        int r = ring_pop(&g_u1_rx, &b);
        if (r == 0) break;
        if (r < 0) {
            CommLine_MarkCorrupt(&g_k230_line);
            continue;
        }
        CommLineStatus st = CommLine_Feed(&g_k230_line, b);
        if (st == COMM_LINE_READY) {
            handle_k230_line(g_k230_line.data, now);
        } else if (st == COMM_LINE_OVERFLOW) {
            ++g_stats.rx_bad;
        }
    }
}

static void poll_pc(uint32_t now)
{
    unsigned i;
    for (i = 0U; i < MAIN_POLL_QUOTA; ++i) {
        uint8_t b = 0U;
        int r = ring_pop(&g_u0_rx, &b);
        if (r == 0) break;
        if (r < 0) {
            CommLine_MarkCorrupt(&g_pc_line);
            continue;
        }
        CommLineStatus st = CommLine_Feed(&g_pc_line, b);
        if (st == COMM_LINE_READY) {
            handle_pc_line(g_pc_line.data, now);
        }
    }
}

int main(void)
{
    uint32_t last_period_ms = 0U;

    CommLine_Init(&g_pc_line);
    CommLine_Init(&g_k230_line);
    g_stats.auto_ping = 1U;

    board_init();

    pc_print("MSPM0G3507 K230_COMM_TEST v1.1 | SYSOSC 32MHz | 115200 8N1\r\n");
    pc_print("UART0(PC): PA10=TX PA11=RX | UART1(K230): PA8=TX->IO10 PA9=RX<-IO9\r\n");
    pc_print("SERVO/BUS: DISABLED (PA25/PA26/PB6/PB7/PB18/PB19 untouched, PA18=BSL reserved)\r\n");
    pc_print("Commands: HELP | PING | STATUS | SEND | AUTO ON | AUTO OFF | RESET\r\n");

    for (;;) {
        uint32_t now = g_ticks_ms;
        poll_k230(now);
        poll_pc(now);
        if ((uint32_t)(now - last_period_ms) >= PING_PERIOD_MS) {
            last_period_ms = now;
            if (g_stats.auto_ping != 0U) {
                send_ping_to_k230(now);
            }
            print_status(now);
        }
    }
}
