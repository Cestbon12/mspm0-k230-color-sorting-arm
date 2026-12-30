#ifndef ROBOT_STM32_H
#define ROBOT_STM32_H

#include <stdint.h>

/* The two green servos have no measured installation zero or end stops yet. */
#define STM32_PWM_MIN_US       1450U
#define STM32_PWM_MAX_US       1550U
#define STM32_PWM_PERIOD_US   20000U
#define STM32_PWM_BURST_MS     2000U
#define STM32_ARM_WINDOW_MS   10000U
#define STM32_UART_BAUD      115200U

/* Live Watch over SWD is available even without a USB-to-UART adapter. */
extern volatile uint32_t g_stm32_millis;
unsigned Stm32_ActivePWM(void); /* 0=off, 1=base, 2=second joint */
void Stm32Console_Init(void);
void Stm32Console_Poll(void);

#endif
