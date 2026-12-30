#include "ti_msp_dl_config.h"

static const DL_UART_Main_ClockConfig camera_clock = {
    .clockSel = DL_UART_MAIN_CLOCK_BUSCLK,
    .divideRatio = DL_UART_MAIN_CLOCK_DIVIDE_RATIO_1,
};

static const DL_UART_Main_Config camera_config = {
    .mode = DL_UART_MAIN_MODE_NORMAL,
    .direction = DL_UART_MAIN_DIRECTION_RX,
    .flowControl = DL_UART_MAIN_FLOW_CONTROL_NONE,
    .parity = DL_UART_MAIN_PARITY_NONE,
    .wordLength = DL_UART_MAIN_WORD_LENGTH_8_BITS,
    .stopBits = DL_UART_MAIN_STOP_BITS_ONE,
};

void SYSCFG_DL_init(void)
{
    /* MSPM0G351x starts from the 32 MHz SYSOSC with the default dividers. */
    DL_GPIO_reset(OLED_PORT);
    DL_UART_Main_reset(CAMERA_INST);
    DL_GPIO_enablePower(OLED_PORT);
    DL_UART_Main_enablePower(CAMERA_INST);
    delay_cycles(16U);

    /* Set the output latches before enabling the five OLED GPIO outputs. */
    const uint32_t oled_low = OLED_RST_PIN | OLED_DC_PIN | OLED_MOSI_PIN | OLED_CLK_PIN;
    DL_GPIO_clearPins(OLED_PORT, oled_low);
    DL_GPIO_setPins(OLED_PORT, OLED_CS_PIN);
    DL_GPIO_initDigitalOutput(IOMUX_PINCM54); /* PA24 reset */
    DL_GPIO_initDigitalOutput(IOMUX_PINCM60); /* PA27 chip select */
    DL_GPIO_initDigitalOutput(IOMUX_PINCM39); /* PA17 data/command */
    DL_GPIO_initDigitalOutput(IOMUX_PINCM46); /* PA21 data */
    DL_GPIO_initDigitalOutput(IOMUX_PINCM47); /* PA22 clock */
    DL_GPIO_enableOutput(OLED_PORT, oled_low | OLED_CS_PIN);

    DL_GPIO_initPeripheralInputFunctionFeatures(IOMUX_PINCM55,
        IOMUX_PINCM55_PF_UART3_RX, DL_GPIO_INVERSION_DISABLE,
        DL_GPIO_RESISTOR_PULL_UP, DL_GPIO_HYSTERESIS_DISABLE, DL_GPIO_WAKEUP_DISABLE);

    DL_UART_Main_setClockConfig(CAMERA_INST, &camera_clock);
    DL_UART_Main_init(CAMERA_INST, &camera_config);
    DL_UART_Main_setOversampling(CAMERA_INST, DL_UART_MAIN_OVERSAMPLING_RATE_16X);
    DL_UART_Main_configBaudRate(CAMERA_INST, CPUCLK_FREQ, 115200U);
    DL_UART_Main_clearInterruptStatus(CAMERA_INST, DL_UART_MAIN_INTERRUPT_RX);
    DL_UART_Main_enableInterrupt(CAMERA_INST, DL_UART_MAIN_INTERRUPT_RX);
}
