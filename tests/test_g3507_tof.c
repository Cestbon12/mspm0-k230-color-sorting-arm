#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "../firmware/g3507_tof_test/tof_driver.h"

typedef struct {
    TofChipKind sim_chip;
    uint8_t present;
    uint8_t reg8[256];
    uint8_t reg16[512];
    uint32_t now_ms;
    uint16_t sim_mm;
    uint8_t force_timeout;
} MockBus;

static int mock_probe(void *ctx, uint8_t addr7)
{
    MockBus *m = (MockBus *)ctx;
    return (m->present && addr7 == TOF_I2C_ADDR_DEFAULT) ? 1 : 0;
}

static int mock_wr8(void *ctx, uint8_t addr7, uint8_t reg, const uint8_t *data, size_t len)
{
    MockBus *m = (MockBus *)ctx;
    size_t i;
    if (!mock_probe(ctx, addr7)) { return 0; }
    for (i = 0U; i < len; ++i) {
        uint8_t r = (uint8_t)(reg + i);
        m->reg8[r] = data[i];
        if (m->sim_chip == TOF_CHIP_VL53L0X && r == 0x00U && (data[i] & 0x01U) != 0U) {
            if (!m->force_timeout) {
                m->reg8[0x00U] = 0x00U;
                m->reg8[0x13U] = 0x04U;
                m->reg8[0x14U] = (uint8_t)(11U << 3); /* valid status 11 */
                m->reg8[0x1EU] = (uint8_t)((m->sim_mm >> 8) & 0xFFU);
                m->reg8[0x1FU] = (uint8_t)(m->sim_mm & 0xFFU);
            }
        }
        if (m->sim_chip == TOF_CHIP_VL53L0X && r == 0x0BU && data[i] == 0x01U) {
            m->reg8[0x13U] = 0x00U;
        }
    }
    return 1;
}

static int mock_rd8(void *ctx, uint8_t addr7, uint8_t reg, uint8_t *data, size_t len)
{
    MockBus *m = (MockBus *)ctx;
    size_t i;
    if (!mock_probe(ctx, addr7)) { return 0; }
    for (i = 0U; i < len; ++i) {
        data[i] = m->reg8[(uint8_t)(reg + i)];
    }
    return 1;
}

static int mock_wr16(void *ctx, uint8_t addr7, uint16_t reg, const uint8_t *data, size_t len)
{
    MockBus *m = (MockBus *)ctx;
    size_t i;
    if (!mock_probe(ctx, addr7)) { return 0; }
    for (i = 0U; i < len; ++i) {
        uint16_t r = (uint16_t)(reg + i);
        if (r < sizeof(m->reg16)) {
            m->reg16[r] = data[i];
        }
        if (m->sim_chip == TOF_CHIP_VL53L1X && r == 0x0087U && data[i] != 0U) {
            if (!m->force_timeout) {
                m->reg16[0x0031U] = 0x01U; /* active high polarity since reg 0x30 bit4==0 */
                m->reg16[0x0089U] = 9U;    /* status 9 == OK */
                m->reg16[0x0096U] = (uint8_t)((m->sim_mm >> 8) & 0xFFU);
                m->reg16[0x0097U] = (uint8_t)(m->sim_mm & 0xFFU);
            }
        }
        if (m->sim_chip == TOF_CHIP_VL53L1X && r == 0x0086U && data[i] == 0x01U) {
            m->reg16[0x0031U] = 0x00U;
        }
        if (m->sim_chip == TOF_CHIP_VL6180X && r == 0x0018U && data[i] == 0x01U) {
            if (!m->force_timeout) {
                m->reg16[0x004FU] = 0x04U;
                m->reg16[0x004DU] = 0x00U;
                m->reg16[0x0062U] = (uint8_t)(m->sim_mm & 0xFFU);
            }
        }
    }
    return 1;
}

static int mock_rd16(void *ctx, uint8_t addr7, uint16_t reg, uint8_t *data, size_t len)
{
    MockBus *m = (MockBus *)ctx;
    size_t i;
    if (!mock_probe(ctx, addr7)) { return 0; }
    for (i = 0U; i < len; ++i) {
        uint16_t r = (uint16_t)(reg + i);
        data[i] = (r < sizeof(m->reg16)) ? m->reg16[r] : 0U;
    }
    return 1;
}

static void mock_delay(void *ctx, uint32_t ms)
{
    MockBus *m = (MockBus *)ctx;
    m->now_ms += ms;
}

static uint32_t mock_get_ms(void *ctx)
{
    MockBus *m = (MockBus *)ctx;
    return m->now_ms;
}

static TofI2cOps make_ops(MockBus *m)
{
    TofI2cOps ops;
    ops.ctx = m;
    ops.probe = mock_probe;
    ops.write_reg8 = mock_wr8;
    ops.read_reg8 = mock_rd8;
    ops.write_reg16 = mock_wr16;
    ops.read_reg16 = mock_rd16;
    ops.delay_ms = mock_delay;
    ops.get_ms = mock_get_ms;
    return ops;
}

int main(void)
{
    MockBus bus;
    TofI2cOps ops;
    TofDevice dev;
    TofReading rd;
    TofCliCmd cmd;
    TofLine line;
    char buf[24];
    size_t p;

    /* 1. VL53L0X auto-detect, init, read, and timeout guard */
    memset(&bus, 0, sizeof(bus));
    bus.present = 1U;
    bus.sim_chip = TOF_CHIP_VL53L0X;
    bus.reg8[0xC0U] = 0xEEU;
    bus.reg8[0xC1U] = 0xAAU;
    bus.reg8[0xC2U] = 0x10U;
    bus.reg8[0x91U] = 0x3CU;
    bus.sim_mm = 148U;
    ops = make_ops(&bus);
    tof_device_reset(&dev, &ops, TOF_I2C_ADDR_DEFAULT);
    assert(tof_detect_and_init(&dev) == 1);
    assert(dev.chip == TOF_CHIP_VL53L0X && dev.initialized == 1U && dev.vl53l0x_stop_var == 0x3CU);
    assert(tof_read_mm(&dev, &rd) == 1);
    assert(rd.mm == 148U && rd.status == 11U && rd.valid == 1U);

    bus.force_timeout = 1U;
    assert(tof_read_mm(&dev, &rd) == 0);
    assert(dev.read_fail == 1U);

    /* 2. VL53L1X auto-detect, init, read */
    memset(&bus, 0, sizeof(bus));
    bus.present = 1U;
    bus.sim_chip = TOF_CHIP_VL53L1X;
    bus.reg16[0x010FU] = 0xEAU;
    bus.reg16[0x0110U] = 0xCCU;
    bus.reg16[0x00E5U] = 0x01U;
    bus.sim_mm = 275U;
    ops = make_ops(&bus);
    tof_device_reset(&dev, &ops, TOF_I2C_ADDR_DEFAULT);
    assert(tof_detect_and_init(&dev) == 1);
    assert(dev.chip == TOF_CHIP_VL53L1X && dev.initialized == 1U);
    assert(tof_read_mm(&dev, &rd) == 1);
    assert(rd.mm == 275U && rd.status == 9U && rd.valid == 1U);

    /* 3. VL6180X auto-detect, init, read */
    memset(&bus, 0, sizeof(bus));
    bus.present = 1U;
    bus.sim_chip = TOF_CHIP_VL6180X;
    bus.reg16[0x0000U] = 0xB4U;
    bus.reg16[0x0016U] = 0x01U;
    bus.sim_mm = 63U;
    ops = make_ops(&bus);
    tof_device_reset(&dev, &ops, TOF_I2C_ADDR_DEFAULT);
    assert(tof_detect_and_init(&dev) == 1);
    assert(dev.chip == TOF_CHIP_VL6180X && dev.initialized == 1U);
    assert(tof_read_mm(&dev, &rd) == 1);
    assert(rd.mm == 63U && rd.status == 0U && rd.valid == 1U);

    /* 4. Missing sensor */
    bus.present = 0U;
    tof_device_reset(&dev, &ops, TOF_I2C_ADDR_DEFAULT);
    assert(tof_detect_and_init(&dev) == 0 && dev.chip == TOF_CHIP_NONE);

    /* 5. CLI & formatting bounds */
    assert(tof_parse_cli("PING", &cmd) && cmd.kind == TOF_CLI_PING);
    assert(tof_parse_cli("tofon", &cmd) && cmd.kind == TOF_CLI_TOFON);
    assert(tof_parse_cli("SCAN", &cmd) && cmd.kind == TOF_CLI_SCAN);
    assert(tof_parse_cli("READ", &cmd) && cmd.kind == TOF_CLI_READ);
    assert(tof_parse_cli("READN 10", &cmd) && cmd.kind == TOF_CLI_READN && cmd.count == 10U);
    assert(!tof_parse_cli("READN 0", &cmd));
    assert(!tof_parse_cli("READN 21", &cmd));
    assert(!tof_parse_cli("READ extra", &cmd));

    tof_line_reset(&line);
    for (p = 0U; p < TOF_LINE_CAP + 4U; ++p) {
        assert(tof_line_push(&line, 'A') == 0);
    }
    assert(tof_line_push(&line, '\n') == -1);
    p = tof_buf_hex2(buf, sizeof(buf), 0U, 0x29U);
    assert(strcmp(buf, "29") == 0 && p == 2U);

    printf("ALL g3507_tof_test unit tests PASSED.\n");
    return 0;
}
