#include "stm32f10x.h"
#include "board.h"
#include "k230_protocol.h"
#include "robot_stm32.h"
#include <string.h>

/* HSI/2 * 8 = 32 MHz, AHB/APB1/APB2 = SYSCLK. No external crystal needed. */
uint32_t SystemCoreClock = HSI_VALUE;
volatile uint32_t g_stm32_millis;
volatile uint32_t g_uart_errors[3]; /* console, vision, BusLinker */

void SystemInit(void)
{
    unsigned timeout;
    RCC->CR |= RCC_CR_HSION;
    while (!(RCC->CR & RCC_CR_HSIRDY)) {}
    RCC->CFGR &= ~RCC_CFGR_SW;
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_HSI) {}
    RCC->CR &= ~RCC_CR_PLLON;
    while (RCC->CR & RCC_CR_PLLRDY) {}
    FLASH->ACR = FLASH_ACR_PRFTBE | FLASH_ACR_LATENCY_1;
    RCC->CFGR = RCC_CFGR_PLLMULL8;
    RCC->CR |= RCC_CR_PLLON;
    for (timeout = 0; timeout < 100000U && !(RCC->CR & RCC_CR_PLLRDY); ++timeout) {}
    if (RCC->CR & RCC_CR_PLLRDY) {
        RCC->CFGR |= RCC_CFGR_SW_PLL;
        while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) {}
    }
    SCB->VTOR = FLASH_BASE;
}

void SystemCoreClockUpdate(void)
{
    /* SystemInit selects one of these two clocks. All bus prescalers are /1. */
    SystemCoreClock = (RCC->CFGR & RCC_CFGR_SWS) == RCC_CFGR_SWS_PLL ?
                      HSI_VALUE * 4U : HSI_VALUE;
}

enum { PIN_OUTPUT_2MHZ = 0x2, PIN_INPUT_PULL = 0x8, PIN_AF_PP_2MHZ = 0xA };
#define PWM_PINS ((1U << 6) | (1U << 7))
#define RX_CAPACITY 128U
typedef struct {
    uint8_t bytes[RX_CAPACITY];
    volatile uint8_t head, tail;
    volatile uint32_t losses;
    uint32_t seen;
} RxQueue;
static RxQueue queues[2]; /* PORT_DEBUG and PORT_BUS in board.h */
static volatile unsigned active_pwm;
static volatile uint32_t pulse_started_ms;

static void pin_mode(GPIO_TypeDef *port, unsigned pin, uint32_t mode)
{
    volatile uint32_t *reg = pin < 8U ? &port->CRL : &port->CRH;
    unsigned shift = (pin & 7U) * 4U;
    *reg = (*reg & ~(0xFU << shift)) | (mode << shift);
}

static void uart_init(USART_TypeDef *uart, GPIO_TypeDef *gpio, unsigned tx, unsigned rx)
{
    gpio->BSRR = 1U << rx; /* internal pull-up keeps unplugged RX at UART idle */
    pin_mode(gpio, rx, PIN_INPUT_PULL);
    uart->BRR = (SystemCoreClock + STM32_UART_BAUD / 2U) / STM32_UART_BAUD;
    uart->CR2 = 0;
    uart->CR3 = USART_CR3_EIE;
    uart->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;
    pin_mode(gpio, tx, PIN_AF_PP_2MHZ);
}

void Board_PWMOff(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    GPIOA->BRR = PWM_PINS;
    pin_mode(GPIOA, 6, PIN_OUTPUT_2MHZ);
    pin_mode(GPIOA, 7, PIN_OUTPUT_2MHZ);
    TIM3->CCER = 0;
    TIM3->CR1 &= ~TIM_CR1_CEN;
    active_pwm = 0;
    __set_PRIMASK(mask);
}

int Board_PWM(uint16_t base_us, uint16_t second_us)
{
    unsigned channel = base_us ? 1U : 2U;
    uint16_t width = base_us ? base_us : second_us;
    uint32_t mask;
    if ((base_us && second_us) || width < STM32_PWM_MIN_US || width > STM32_PWM_MAX_US) return 0;
    mask = __get_PRIMASK();
    __disable_irq();
    if (active_pwm && active_pwm != channel) {
        __set_PRIMASK(mask);
        return 0;
    }
    TIM3->CCR1 = base_us;
    TIM3->CCR2 = second_us;
    if (!active_pwm) {
        TIM3->EGR = TIM_EGR_UG;     /* load the prescaler and preloaded compares */
        TIM3->CNT = TIM3->ARR;      /* start low; first period begins on overflow */
        TIM3->SR = 0;
        TIM3->CCER = channel == 1U ? TIM_CCER_CC1E : TIM_CCER_CC2E;
        pin_mode(GPIOA, channel == 1U ? 6U : 7U, PIN_AF_PP_2MHZ);
        TIM3->CR1 |= TIM_CR1_CEN;
    }
    active_pwm = channel;
    pulse_started_ms = g_stm32_millis;
    __set_PRIMASK(mask);
    return 1;
}

unsigned Stm32_ActivePWM(void) { return active_pwm; }
uint32_t Board_Millis(void) { return g_stm32_millis; }

void SysTick_Handler(void)
{
    ++g_stm32_millis;
    if (active_pwm && (uint32_t)(g_stm32_millis - pulse_started_ms) >= STM32_PWM_BURST_MS)
        Board_PWMOff();
}

void Board_Init(void)
{
    SystemCoreClockUpdate();
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPBEN | RCC_APB2ENR_USART1EN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM3EN | RCC_APB1ENR_USART2EN | RCC_APB1ENR_USART3EN;
    (void)RCC->APB1ENR;
    Board_PWMOff();
    TIM3->PSC = SystemCoreClock / 1000000U - 1U;
    TIM3->ARR = STM32_PWM_PERIOD_US - 1U;
    TIM3->CCMR1 = TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1PE |
                  TIM_CCMR1_OC2M_2 | TIM_CCMR1_OC2M_1 | TIM_CCMR1_OC2PE;
    TIM3->CR1 = TIM_CR1_ARPE;
    /* Default mappings. Leave PA13/PA14 and the SWJ remap untouched. */
    uart_init(USART1, GPIOA, 9, 10);
    uart_init(USART2, GPIOA, 2, 3);
    uart_init(USART3, GPIOB, 10, 11);
    NVIC_SetPriority(USART1_IRQn, 3);
    NVIC_SetPriority(USART2_IRQn, 2);
    NVIC_SetPriority(USART3_IRQn, 3);
    NVIC_EnableIRQ(USART1_IRQn);
    NVIC_EnableIRQ(USART2_IRQn);
    NVIC_EnableIRQ(USART3_IRQn);
    SysTick_Config(SystemCoreClock / 1000U);
    NVIC_SetPriority(SysTick_IRQn, 1);
}

static void rx_irq(USART_TypeDef *uart, unsigned which, RxQueue *queue)
{
    const uint32_t error_bits = USART_SR_ORE | USART_SR_NE | USART_SR_FE | USART_SR_PE;
    uint32_t sr = uart->SR;
    uint8_t byte, next;
    if (!(sr & (USART_SR_RXNE | error_bits))) return;
    byte = (uint8_t)uart->DR;      /* STM32F1 clears RX/error flags by reading SR then DR */
    if (sr & error_bits) {
        ++g_uart_errors[which];
        if (queue) ++queue->losses; else K230_RxError();
        return;
    }
    if (!queue) {
        K230_IRQHandler(byte);
        return;
    }
    next = (uint8_t)((queue->head + 1U) & (RX_CAPACITY - 1U));
    if (next == queue->tail) { ++queue->losses; return; }
    queue->bytes[queue->head] = byte;
    __DMB();
    queue->head = next;
}
void USART1_IRQHandler(void) { rx_irq(USART1, 0, &queues[PORT_DEBUG]); }
void USART2_IRQHandler(void) { rx_irq(USART2, 1, 0); }
void USART3_IRQHandler(void) { rx_irq(USART3, 2, &queues[PORT_BUS]); }

int Board_Read(unsigned port, uint8_t *byte)
{
    RxQueue *q;
    uint32_t losses;
    if (port > PORT_BUS || !byte) return 0;
    q = &queues[port];
    losses = q->losses;
    if (q->seen != losses) { q->tail = q->head; q->seen = losses; return -1; }
    if (q->head == q->tail) return 0;
    __DMB();
    *byte = q->bytes[q->tail];
    q->tail = (uint8_t)((q->tail + 1U) & (RX_CAPACITY - 1U));
    return 1;
}

int Board_Write(unsigned port, const uint8_t *bytes, unsigned length)
{
    USART_TypeDef *uart = port == PORT_DEBUG ? USART1 : USART3;
    uint32_t start = g_stm32_millis;
    unsigned i;
    if (port > PORT_BUS || !bytes) return 0;
    for (i = 0; i < length; ++i) {
        while (!(uart->SR & USART_SR_TXE))
            if ((uint32_t)(g_stm32_millis - start) >= 50U) return 0;
        uart->DR = bytes[i];
    }
    return 1;
}

void Board_Print(const char *text)
{
    (void)Board_Write(PORT_DEBUG, (const uint8_t *)text, (unsigned)strlen(text));
}
