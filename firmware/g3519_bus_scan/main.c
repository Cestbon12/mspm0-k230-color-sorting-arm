#include "ti_msp_dl_config.h"
#include "diag.h"
#include "hiwonder_bus.h"
#include "text.h"

enum { SERVO_IDS = 254, RX_WINDOW_MS = 20, MIN_QUERY_INTERVAL_MS = 25,
       TX_TIMEOUT_MS = 5, REFRESH_MS = 250, LINE_CHARS = 22 };
enum Reply { WAIT, SILENT, ECHO, INVALID, POSITION, TX_ERROR };

static const char *const reply_text[] = {"WAIT", "NO RX", "ECHO ONLY", "BAD RX", "POS", "TX ERR"};
static uint8_t replies[SERVO_IDS];
static int16_t positions[SERVO_IDS];
static uint32_t bytes_received, good_replies, echo_frames, bad_replies, sweeps;
static volatile uint32_t ticks;

uint32_t millis(void) { return ticks; }
void SysTick_Handler(void) { ++ticks; }

static void init_board(void)
{
    static const DL_UART_Main_ClockConfig clock = {
        .clockSel = DL_UART_MAIN_CLOCK_BUSCLK,
        .divideRatio = DL_UART_MAIN_CLOCK_DIVIDE_RATIO_1,
    };
    static const DL_UART_Main_Config uart = {
        .mode = DL_UART_MAIN_MODE_NORMAL,
        .direction = DL_UART_MAIN_DIRECTION_TX_RX,
        .flowControl = DL_UART_MAIN_FLOW_CONTROL_NONE,
        .parity = DL_UART_MAIN_PARITY_NONE,
        .wordLength = DL_UART_MAIN_WORD_LENGTH_8_BITS,
        .stopBits = DL_UART_MAIN_STOP_BITS_ONE,
    };

    DL_GPIO_reset(OLED_PORT);
    DL_GPIO_enablePower(OLED_PORT);
    DL_UART_Main_reset(BUS_INST);
    DL_UART_Main_enablePower(BUS_INST);
    delay_cycles(16U);

    const uint32_t oled_low = OLED_RST_PIN | OLED_DC_PIN | OLED_MOSI_PIN | OLED_CLK_PIN;
    DL_GPIO_clearPins(OLED_PORT, oled_low);
    DL_GPIO_setPins(OLED_PORT, OLED_CS_PIN);
    DL_GPIO_initDigitalOutput(IOMUX_PINCM54);
    DL_GPIO_initDigitalOutput(IOMUX_PINCM60);
    DL_GPIO_initDigitalOutput(IOMUX_PINCM39);
    DL_GPIO_initDigitalOutput(IOMUX_PINCM46);
    DL_GPIO_initDigitalOutput(IOMUX_PINCM47);
    DL_GPIO_enableOutput(OLED_PORT, oled_low | OLED_CS_PIN);

    DL_GPIO_initPeripheralOutputFunction(IOMUX_PINCM35, IOMUX_PINCM35_PF_UART7_TX);
    DL_GPIO_initPeripheralInputFunctionFeatures(IOMUX_PINCM36, IOMUX_PINCM36_PF_UART7_RX,
        DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_PULL_UP,
        DL_GPIO_HYSTERESIS_DISABLE, DL_GPIO_WAKEUP_DISABLE);
    DL_UART_Main_setClockConfig(BUS_INST, &clock);
    DL_UART_Main_init(BUS_INST, &uart);
    DL_UART_Main_setOversampling(BUS_INST, DL_UART_MAIN_OVERSAMPLING_RATE_16X);
    DL_UART_Main_configBaudRate(BUS_INST, CPUCLK_FREQ, 115200U);
    DL_UART_Main_enableFIFOs(BUS_INST);
    DL_UART_Main_enable(BUS_INST);
}

static enum Reply query_position(uint8_t id)
{
    /* Any asynchronous input between queries still counts as physical activity. */
    for (unsigned i = 0; i < 32 && !DL_UART_Main_isRXFIFOEmpty(BUS_INST); ++i) {
        (void)DL_UART_Main_receiveData(BUS_INST);
        ++bytes_received;
    }

    uint8_t query[BUS_PACKET_MAX];
    const unsigned length = Bus_Build(query, id, BUS_POS_READ, NULL, 0);
    unsigned sent = 0;
    uint32_t start = millis();
    while (sent < length && millis() - start < TX_TIMEOUT_MS) {
        sent += DL_UART_Main_fillTXFIFO(BUS_INST, query + sent, length - sent);
    }
    if (sent != length) return TX_ERROR;

    BusParser parser = {.used = 0};
    unsigned received = 0;
    unsigned echoed = 0;
    start = millis();
    while (millis() - start < RX_WINDOW_MS) {
        if (DL_UART_Main_isRXFIFOEmpty(BUS_INST)) continue;
        uint8_t byte = DL_UART_Main_receiveData(BUS_INST);
        ++bytes_received;
        ++received;
        if (!Bus_Feed(&parser, byte, millis())) continue;
        if (parser.id != id || parser.command != BUS_POS_READ) continue;
        if (parser.parameter_count == 0) {
            ++echo_frames;
            ++echoed;
        } else if (parser.parameter_count == 2) {
            uint16_t raw = parser.parameters[0] | ((uint16_t)parser.parameters[1] << 8);
            positions[id] = (int16_t)raw;
            ++good_replies;
            return POSITION;
        }
    }

    if (!received) return SILENT;
    if (received == echoed * length) return ECHO;
    ++bad_replies;
    return INVALID;
}

static void display_servo(unsigned row, unsigned id)
{
    char line[LINE_CHARS];
    const char *end = line + sizeof line - 1;
    char *out = append(line, end, "ID ");
    out = decimal(out, end, id);
    out = append(out, end, " ");
    out = append(out, end, reply_text[replies[id]]);
    if (replies[id] == POSITION) {
        int32_t position = positions[id];
        out = append(out, end, position < 0 ? " -" : " ");
        decimal(out, end, position < 0 ? (uint32_t)-position : (uint32_t)position);
    }
    oled_line(row, line);
}

static void display_progress(unsigned id)
{
    char line[LINE_CHARS];
    display_servo(3, 2);
    display_servo(4, 4);
    unsigned found = 0;
    for (unsigned i = 0; i < SERVO_IDS; ++i) {
        if (replies[i] != POSITION) continue;
        if (found < 3) display_servo(6 + found, i);
        ++found;
    }
    for (unsigned i = found; i < 3; ++i) oled_line(6 + i, "");
    number_line(line, sizeof line, "IDS FOUND ", found, "");
    oled_line(5, line);
    number_line(line, sizeof line, "RX ", bytes_received, " BYTES");
    oled_line(9, line);
    number_line(line, sizeof line, "GOOD ", good_replies, "");
    oled_line(10, line);
    number_line(line, sizeof line, "ECHO ", echo_frames, "");
    oled_line(11, line);
    number_line(line, sizeof line, "BAD ", bad_replies, "");
    oled_line(12, line);
    number_line(line, sizeof line, "SCAN ID ", id, "");
    oled_line(13, line);
    number_line(line, sizeof line, "SWEEPS ", sweeps, "");
    oled_line(14, line);
}

int main(void)
{
    init_board();
    SysTick_Config(CPUCLK_FREQ / 1000U);
    oled_init();
    oled_line(0, "G3519 BUS SCAN");
    oled_line(1, "A13 TX A14 RX 115200");
    oled_line(2, "READ ONLY");

    uint32_t redraw = millis() - REFRESH_MS;
    for (;;) {
        for (unsigned id = 0; id < SERVO_IDS; ++id) {
            const uint32_t start = millis();
            replies[id] = query_position((uint8_t)id);
            if (millis() - redraw >= REFRESH_MS) {
                redraw = millis();
                display_progress(id);
            }
            while (millis() - start < MIN_QUERY_INTERVAL_MS) { }
        }
        ++sweeps;
    }
}
