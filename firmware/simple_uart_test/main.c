/* MSPM0G3507: UART0 heartbeat and PING, internal 32 MHz SYSOSC. */
#include <ti/driverlib/dl_gpio.h>
#include <ti/driverlib/dl_uart_main.h>
#include <ti/driverlib/m0p/dl_sysctl.h>

static volatile uint32_t ticks;

void SysTick_Handler(void)
{
    ++ticks;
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

static void init(void)
{
    volatile unsigned i;
    const DL_UART_ClockConfig clock = {
        DL_UART_CLOCK_BUSCLK, DL_UART_CLOCK_DIVIDE_RATIO_1
    };
    const DL_UART_Config config = {
        DL_UART_MODE_NORMAL, DL_UART_DIRECTION_TX_RX,
        DL_UART_FLOW_CONTROL_NONE, DL_UART_PARITY_NONE,
        DL_UART_WORD_LENGTH_8_BITS, DL_UART_STOP_BITS_ONE
    };

    DL_SYSCTL_setMCLKDivider(DL_SYSCTL_MCLK_DIVIDER_DISABLE);
    DL_SYSCTL_setSYSOSCFreq(DL_SYSCTL_SYSOSC_FREQ_BASE);
    DL_SYSCTL_setULPCLKDivider(DL_SYSCTL_ULPCLK_DIV_1);
    DL_GPIO_reset(GPIOA);
    DL_GPIO_enablePower(GPIOA);
    DL_UART_reset(UART0);
    DL_UART_enablePower(UART0);
    for (i = 0; i < 128U; ++i) __NOP();

    /* PA10 = TX, PA11 = RX. No PA18/PA19/PA20 IOMUX assignment. */
    DL_GPIO_initPeripheralOutputFunction(IOMUX_PINCM21,
        IOMUX_PINCM21_PF_UART0_TX);
    DL_GPIO_initPeripheralInputFunction(IOMUX_PINCM22,
        IOMUX_PINCM22_PF_UART0_RX);
    DL_UART_setClockConfig(UART0, &clock);
    DL_UART_init(UART0, &config);
    DL_UART_setOversampling(UART0, DL_UART_OVERSAMPLING_RATE_16X);
    /* 32 MHz / (16 * (17 + 23/64)) = approximately 115212 baud. */
    DL_UART_setBaudRateDivisor(UART0, 17, 23);
    DL_UART_enableFIFOs(UART0);
    DL_UART_enable(UART0);
    (void)SysTick_Config(32000000UL / 1000U);
}

int main(void)
{
    uint32_t last_report = 0;
    char line[4];
    unsigned used = 0;
    uint8_t discard = 0;

    init();
    print("MSPM0G3507 SIMPLE_UART v1 READY\r\n");
    print("Send PING followed by Enter.\r\n");
    for (;;) {
        if (!DL_UART_isRXFIFOEmpty(UART0)) {
            uint32_t data = UART0->RXDATA;
            if (data & (DL_UART_ERROR_OVERRUN | DL_UART_ERROR_BREAK |
                        DL_UART_ERROR_PARITY | DL_UART_ERROR_FRAMING)) {
                used = 0;
                discard = 1;
            } else {
                uint8_t b = (uint8_t)data;
                if (b == '\r' || b == '\n') {
                    if (discard || used != 0U) {
                        if (!discard && used == 4U && line[0] == 'P' &&
                            line[1] == 'I' && line[2] == 'N' && line[3] == 'G') {
                            print("PONG MSPM0G3507\r\n");
                        } else {
                            print("ERR send PING\r\n");
                        }
                    }
                    used = 0;
                    discard = 0;
                } else if (!discard) {
                    if (used < sizeof(line) && b >= 32U && b <= 126U) {
                        line[used++] = (char)b;
                    } else {
                        discard = 1;
                    }
                }
            }
        }
        if ((uint32_t)(ticks - last_report) >= 1000U) {
            last_report = ticks;
            print("MSPM0G3507 RUNNING\r\n");
        }
    }
}
