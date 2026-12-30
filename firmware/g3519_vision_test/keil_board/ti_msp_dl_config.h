#ifndef VISION_RX_TI_MSP_DL_CONFIG_H
#define VISION_RX_TI_MSP_DL_CONFIG_H

#include <ti/devices/msp/msp.h>
#include <ti/driverlib/dl_gpio.h>
#include <ti/driverlib/dl_uart_main.h>
#include <ti/driverlib/m0p/dl_core.h>

#define CPUCLK_FREQ 32000000U

#define CAMERA_INST UART3
#define CAMERA_INST_IRQHandler UART3_IRQHandler
#define CAMERA_INST_INT_IRQN UART3_INT_IRQn

#define OLED_PORT GPIOA
#define OLED_RST_PIN DL_GPIO_PIN_24
#define OLED_CS_PIN DL_GPIO_PIN_27
#define OLED_DC_PIN DL_GPIO_PIN_17
#define OLED_MOSI_PIN DL_GPIO_PIN_21
#define OLED_CLK_PIN DL_GPIO_PIN_22

void SYSCFG_DL_init(void);

#endif
