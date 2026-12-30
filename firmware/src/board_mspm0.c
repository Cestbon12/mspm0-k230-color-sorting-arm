/* MSPM0G3507 DriverLib setup. Hand-maintained; no SysConfig overwrite needed. */
#include "board.h"
#include "app_config.h"
#include "k230_protocol.h"
#include <ti/driverlib/dl_uart_main.h>
#include <ti/driverlib/dl_gpio.h>
#include <ti/driverlib/m0p/dl_sysctl.h>
#include <string.h>

#if MOTION_OUTPUT_ENABLE || BUS_PROTOCOL_CONFIRMED
#error "The MSPM0 first-boot build requires PWM and BusLinker TX to be disabled."
#endif

typedef struct {
    volatile uint8_t bytes[128];
    volatile uint8_t head, tail;
    volatile uint32_t losses;
    uint32_t seen;
} RxQueue;
static RxQueue queues[2];
static volatile uint32_t ticks;
volatile uint32_t g_uart_errors[3];

static void power_wait(void)
{
    volatile unsigned i;
    for (i = 0; i < 128; ++i) __NOP(); /* more than 16 bus clocks */
}

static void uart_init(UART_Regs *u)
{
    const DL_UART_ClockConfig clock = {DL_UART_CLOCK_BUSCLK, DL_UART_CLOCK_DIVIDE_RATIO_1};
    const DL_UART_Config config = {DL_UART_MODE_NORMAL, DL_UART_DIRECTION_TX_RX,
        DL_UART_FLOW_CONTROL_NONE, DL_UART_PARITY_NONE, DL_UART_WORD_LENGTH_8_BITS,
        DL_UART_STOP_BITS_ONE};
    DL_UART_setClockConfig(u, &clock);
    DL_UART_init(u, &config);
    DL_UART_setOversampling(u, DL_UART_OVERSAMPLING_RATE_16X);
    /* 32MHz/(16*115200) = 17 + 23/64. Actual baud about 115212. */
    DL_UART_setBaudRateDivisor(u, 17, 23);
    DL_UART_enableFIFOs(u);
    DL_UART_setRXFIFOThreshold(u, DL_UART_RX_FIFO_LEVEL_ONE_ENTRY);
    DL_UART_enableInterrupt(u, DL_UART_INTERRUPT_RX | DL_UART_INTERRUPT_OVERRUN_ERROR |
        DL_UART_INTERRUPT_FRAMING_ERROR | DL_UART_INTERRUPT_PARITY_ERROR | DL_UART_INTERRUPT_BREAK_ERROR);
    DL_UART_enable(u);
}

void Board_PWMOff(void)
{
    /* Confirmed PWM signals: PB18 base, PB19 second joint. No timer is used. */
    DL_GPIO_clearPins(GPIOB, DL_GPIO_PIN_18 | DL_GPIO_PIN_19);
    DL_GPIO_initDigitalOutput(IOMUX_PINCM44);
    DL_GPIO_initDigitalOutput(IOMUX_PINCM45);
    DL_GPIO_enableOutput(GPIOB, DL_GPIO_PIN_18 | DL_GPIO_PIN_19);
}

int Board_PWM(uint16_t pan, uint16_t tilt)
{
    /* The separate PB18/PB19 bench projects do not enable this robot API. */
    (void)pan; (void)tilt;
    return 0;
}

void Board_Init(void)
{
    /* Reset defaults use SYSOSC; avoid any dependency on an external crystal. */
    DL_SYSCTL_setMCLKDivider(DL_SYSCTL_MCLK_DIVIDER_DISABLE);
    DL_SYSCTL_setSYSOSCFreq(DL_SYSCTL_SYSOSC_FREQ_BASE);
    DL_SYSCTL_setULPCLKDivider(DL_SYSCTL_ULPCLK_DIV_1);
    DL_GPIO_reset(GPIOA); DL_GPIO_enablePower(GPIOA);
    DL_GPIO_reset(GPIOB); DL_GPIO_enablePower(GPIOB);
    DL_UART_reset(UART0); DL_UART_reset(UART1); DL_UART_reset(UART3);
    DL_UART_enablePower(UART0); DL_UART_enablePower(UART1); DL_UART_enablePower(UART3);
    power_wait();
    Board_PWMOff();
    /* Debug UART0 PA10/11; K230 UART1 PA8/9; bus UART3 PA14/13.
     * PA18 is reserved for ROM BSL invocation; no application IOMUX assignment. */
    DL_GPIO_initPeripheralOutputFunction(IOMUX_PINCM21, IOMUX_PINCM21_PF_UART0_TX);
    DL_GPIO_initPeripheralInputFunction(IOMUX_PINCM22, IOMUX_PINCM22_PF_UART0_RX);
    DL_GPIO_initPeripheralOutputFunction(IOMUX_PINCM19, IOMUX_PINCM19_PF_UART1_TX);
    DL_GPIO_initPeripheralInputFunction(IOMUX_PINCM20, IOMUX_PINCM20_PF_UART1_RX);
#if BUS_PROTOCOL_CONFIRMED
    DL_GPIO_initPeripheralOutputFunction(IOMUX_PINCM36, IOMUX_PINCM36_PF_UART3_TX);
#else
    /* Keep the BusLinker RX line non-driving until its interface is confirmed. */
    DL_GPIO_disableOutput(GPIOA, DL_GPIO_PIN_14);
    DL_GPIO_initDigitalInput(IOMUX_PINCM36);
#endif
    DL_GPIO_initPeripheralInputFunction(IOMUX_PINCM35, IOMUX_PINCM35_PF_UART3_RX);
    uart_init(UART0); uart_init(UART1); uart_init(UART3);
    NVIC_SetPriority(UART1_INT_IRQn, 0);
    NVIC_SetPriority(UART0_INT_IRQn, 1); NVIC_SetPriority(UART3_INT_IRQn, 1);
    NVIC_EnableIRQ(UART0_INT_IRQn); NVIC_EnableIRQ(UART1_INT_IRQn); NVIC_EnableIRQ(UART3_INT_IRQn);
    SysTick_Config(CPU_HZ / 1000U);
}
uint32_t Board_Millis(void) { return ticks; }
void SysTick_Handler(void) { ++ticks; }

static void queue_put(RxQueue *q, uint8_t b)
{
    uint8_t next = (uint8_t)((q->head + 1U) & 127U);
    if (next == q->tail) { ++q->losses; return; }
    q->bytes[q->head] = b; q->head = next;
}
static void uart_rx(UART_Regs *u, unsigned which)
{
    uint32_t flags = DL_UART_getRawInterruptStatus(u, DL_UART_INTERRUPT_OVERRUN_ERROR |
        DL_UART_INTERRUPT_FRAMING_ERROR | DL_UART_INTERRUPT_BREAK_ERROR | DL_UART_INTERRUPT_PARITY_ERROR);
    DL_UART_clearInterruptStatus(u, 0xffffffffU);
    if (flags) {
        ++g_uart_errors[which];
        if (which == 1) K230_RxError(); else ++queues[which == 0 ? 0 : 1].losses;
    }
    while (!DL_UART_isRXFIFOEmpty(u)) {
        uint32_t data = u->RXDATA; /* Read once: RXDATA also contains error flags. */
        if (data & (DL_UART_ERROR_OVERRUN | DL_UART_ERROR_BREAK | DL_UART_ERROR_PARITY | DL_UART_ERROR_FRAMING)) {
            if (which == 1) K230_RxError(); else ++queues[which == 0 ? 0 : 1].losses;
        } else if (which == 1) K230_IRQHandler((uint8_t)data);
        else queue_put(&queues[which == 0 ? 0 : 1], (uint8_t)data);
    }
}
void UART0_IRQHandler(void) { uart_rx(UART0, 0); }
void UART1_IRQHandler(void) { uart_rx(UART1, 1); }
void UART3_IRQHandler(void) { uart_rx(UART3, 2); } /* Logical bus error/queue index remains 2. */
int Board_Read(unsigned port, uint8_t *b)
{
    RxQueue *q;
    if (port > PORT_BUS || !b) return 0;
    q = &queues[port];
    if (q->losses != q->seen) { uint32_t seen = q->losses; q->tail = q->head; q->seen = seen; return -1; }
    if (q->tail == q->head) return 0;
    *b = q->bytes[q->tail]; q->tail = (uint8_t)((q->tail + 1U) & 127U); return 1;
}
int Board_Write(unsigned port, const uint8_t *data, unsigned length)
{
    UART_Regs *u = port == PORT_DEBUG ? UART0 : UART3;
    uint32_t start = ticks;
    unsigned i;
    if (port > PORT_BUS || !data || (port == PORT_BUS && !BUS_PROTOCOL_CONFIRMED)) return 0;
    for (i = 0; i < length; ++i) {
        while (DL_UART_isTXFIFOFull(u)) if ((uint32_t)(ticks - start) >= 25U) return 0;
        DL_UART_transmitData(u, data[i]);
    }
    return 1;
}
void Board_Print(const char *s) { (void)Board_Write(PORT_DEBUG, (const uint8_t *)s, strlen(s)); }
