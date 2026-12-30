#include "diag.h"
#include "text.h"
#include "ti_msp_dl_config.h"
#include "vision_test_frame.h"
#include <string.h>

enum {
    RX_CAPACITY = UINT8_MAX + 1,
    RX_EMPTY = -1,
    RX_GAP = -2,
    DISPLAY_MS = 200,
    STALE_MS = 1500,
    OLED_LINE_SIZE = 22,
};

static const uint32_t uart_errors = DL_UART_MAIN_INTERRUPT_OVERRUN_ERROR |
    DL_UART_MAIN_INTERRUPT_BREAK_ERROR | DL_UART_MAIN_INTERRUPT_PARITY_ERROR |
    DL_UART_MAIN_INTERRUPT_FRAMING_ERROR | DL_UART_MAIN_INTERRUPT_NOISE_ERROR;

static volatile uint32_t ticks_ms;
static volatile uint8_t rx_data[RX_CAPACITY];
static volatile uint8_t rx_write, rx_read;
static volatile uint32_t rx_bytes, rx_losses;
static volatile bool rx_gap;

uint32_t millis(void)
{
    return ticks_ms;
}

void SysTick_Handler(void)
{
    ticks_ms++;
}

void CAMERA_INST_IRQHandler(void)
{
    uint32_t errors = DL_UART_Main_getRawInterruptStatus(CAMERA_INST, uart_errors);
    DL_UART_Main_clearInterruptStatus(CAMERA_INST, errors | DL_UART_MAIN_INTERRUPT_RX);
    if (errors) {
        rx_gap = true;
        rx_losses++;
    }

    while (!DL_UART_Main_isRXFIFOEmpty(CAMERA_INST)) {
        uint8_t byte = DL_UART_Main_receiveData(CAMERA_INST);
        uint8_t next = (uint8_t)(rx_write + 1);
        rx_bytes++;
        if (next == rx_read) {
            rx_gap = true;
            rx_losses++;
        } else {
            rx_data[rx_write] = byte;
            rx_write = next;
        }
    }
}

static int camera_byte(void)
{
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    int byte = RX_EMPTY;
    if (rx_gap) {
        /* A partial frame cannot survive a UART or ring-buffer gap. */
        rx_read = rx_write;
        rx_gap = false;
        byte = RX_GAP;
    } else if (rx_read != rx_write) {
        byte = rx_data[rx_read];
        rx_read++;
    }
    __set_PRIMASK(irq);
    return byte;
}

static void show_frame(const VisionTestFrame *frame, const char *status,
                       uint32_t accepted, uint32_t rejected)
{
    char line[OLED_LINE_SIZE];
    oled_line(3, status);
    if (frame) {
        const char *end = line + sizeof line - 1;
        char *color = append(line, end, "COLOR ");
        append(color, end, frame->color);
        oled_line(4, line);
        number_line(line, sizeof line, "X ", frame->x_mm, " MM");
        oled_line(5, line);
        number_line(line, sizeof line, "Y ", frame->y_mm, " MM");
        oled_line(6, line);
    } else {
        oled_line(4, "COLOR --");
        oled_line(5, "X -- MM");
        oled_line(6, "Y -- MM");
    }
    number_line(line, sizeof line, "RX BYTES ", rx_bytes, "");
    oled_line(8, line);
    number_line(line, sizeof line, "GOOD ", accepted, "");
    oled_line(9, line);
    number_line(line, sizeof line, "BAD ", rejected, "");
    oled_line(10, line);
    number_line(line, sizeof line, "RX LOSS ", rx_losses, "");
    oled_line(11, line);
}

int main(void)
{
    SYSCFG_DL_init();
    SysTick_Config(CPUCLK_FREQ / 1000);

    DL_UART_Main_disable(CAMERA_INST);
    DL_UART_Main_setDirection(CAMERA_INST, DL_UART_MAIN_DIRECTION_RX);
    DL_UART_Main_enableFIFOs(CAMERA_INST);
    DL_UART_Main_setRXFIFOThreshold(CAMERA_INST, DL_UART_RX_FIFO_LEVEL_ONE_ENTRY);
    DL_UART_Main_enableInterrupt(CAMERA_INST, uart_errors);
    DL_UART_Main_enable(CAMERA_INST);
    NVIC_EnableIRQ(CAMERA_INST_INT_IRQN);

    oled_init();
    oled_line(0, "G3519 VISION RX");
    oled_line(1, "A25 RX 115200 8N1");
    oled_line(2, "TEST DATA ONLY");

    VisionTestReceiver receiver;
    memset(&receiver, 0, sizeof receiver);
    VisionTestFrame last = {{0}, 0, 0};
    uint32_t accepted = 0, rejected = 0, last_frame_ms = 0, refreshed_ms = 0;
    bool have_frame = false, seek_newline = false, rx_fault = false;
    show_frame(NULL, "LINK WAIT", accepted, rejected);

    for (;;) {
        for (unsigned quota = 0; quota < RX_CAPACITY; quota++) {
            int byte = camera_byte();
            if (byte == RX_EMPTY) break;
            if (byte == RX_GAP) {
                memset(&receiver, 0, sizeof receiver);
                seek_newline = true;
                have_frame = false;
                rx_fault = true;
            } else if (seek_newline) {
                seek_newline = byte != '\n';
            } else {
                VisionTestFrame sample;
                VisionTestResult result = vision_test_feed(&receiver, (uint8_t)byte, &sample);
                if (result == VISION_TEST_ACCEPTED) {
                    last = sample;
                    last_frame_ms = millis();
                    have_frame = true;
                    rx_fault = false;
                    accepted++;
                } else if (result == VISION_TEST_REJECTED) {
                    rejected++;
                }
            }
        }

        uint32_t now = millis();
        if (now - refreshed_ms >= DISPLAY_MS) {
            refreshed_ms = now;
            bool live = have_frame && now - last_frame_ms < STALE_MS;
            const char *status = live ? "LINK LIVE" : rx_fault ? "RX GAP" :
                have_frame ? "LINK STALE" : "LINK WAIT";
            show_frame(live ? &last : NULL, status, accepted, rejected);
        }
    }
}
