#include "tof_driver.h"

#include <string.h>

enum {
    TOF_POLL_TIMEOUT_MS = 260U,
    TOF_POLL_MAX_ITERS = 200U
};

/* Official ST / Pololu VL53L0X default tuning settings (reg, value pairs). */
static const uint8_t VL53L0X_TUNING_PAIRS[] = {
    0xFFU, 0x01U, 0x00U, 0x00U, 0xFFU, 0x00U, 0x09U, 0x00U,
    0x10U, 0x00U, 0x11U, 0x00U, 0x24U, 0x01U, 0x25U, 0xFFU,
    0x75U, 0x00U, 0xFFU, 0x01U, 0x4EU, 0x2CU, 0x48U, 0x00U,
    0x30U, 0x20U, 0xFFU, 0x00U, 0x30U, 0x09U, 0x54U, 0x00U,
    0x31U, 0x04U, 0x32U, 0x03U, 0x40U, 0x83U, 0x46U, 0x25U,
    0x60U, 0x00U, 0x27U, 0x00U, 0x50U, 0x06U, 0x51U, 0x00U,
    0x52U, 0x96U, 0x56U, 0x08U, 0x57U, 0x30U, 0x61U, 0x00U,
    0x62U, 0x00U, 0x64U, 0x00U, 0x65U, 0x00U, 0x66U, 0xA0U,
    0xFFU, 0x01U, 0x22U, 0x32U, 0x47U, 0x14U, 0x49U, 0xFFU,
    0x4AU, 0x00U, 0xFFU, 0x00U, 0x7AU, 0x0AU, 0x7BU, 0x00U,
    0x78U, 0x21U, 0xFFU, 0x01U, 0x23U, 0x34U, 0x42U, 0x00U,
    0x44U, 0xFFU, 0x45U, 0x26U, 0x46U, 0x05U, 0x40U, 0x40U,
    0x0EU, 0x06U, 0x20U, 0x1AU, 0x43U, 0x40U, 0xFFU, 0x00U,
    0x34U, 0x03U, 0x35U, 0x44U, 0xFFU, 0x01U, 0x31U, 0x04U,
    0x4BU, 0x09U, 0x4CU, 0x05U, 0x4DU, 0x04U, 0xFFU, 0x00U,
    0x44U, 0x00U, 0x45U, 0x20U, 0x47U, 0x08U, 0x48U, 0x28U,
    0x67U, 0x00U, 0x70U, 0x04U, 0x71U, 0x01U, 0x72U, 0xFEU,
    0x76U, 0x00U, 0x77U, 0x00U, 0xFFU, 0x01U, 0x0DU, 0x01U,
    0xFFU, 0x00U, 0x80U, 0x01U, 0x01U, 0xF8U, 0xFFU, 0x01U,
    0x8EU, 0x01U, 0x00U, 0x01U, 0xFFU, 0x00U, 0x80U, 0x00U
};

/* Official ST ULD (STSW-IMG009) VL53L1X default configuration for regs 0x002D..0x0087 (91 bytes). */
static const uint8_t VL53L1X_DEFAULT_CFG[91] = {
    0x00U, 0x00U, 0x00U, 0x01U, 0x02U, 0x00U, 0x02U, 0x08U, 0x00U, 0x08U,
    0x10U, 0x01U, 0x01U, 0x00U, 0x00U, 0x00U, 0x00U, 0xFFU, 0x00U, 0x0FU,
    0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x20U, 0x0BU, 0x00U, 0x00U, 0x02U,
    0x0AU, 0x21U, 0x00U, 0x00U, 0x05U, 0x00U, 0x00U, 0x00U, 0x00U, 0xC8U,
    0x00U, 0x00U, 0x38U, 0xFFU, 0x01U, 0x00U, 0x08U, 0x00U, 0x00U, 0x01U,
    0xCCU, 0x0FU, 0x01U, 0xF1U, 0x0DU, 0x01U, 0x68U, 0x00U, 0x80U, 0x08U,
    0xB8U, 0x00U, 0x00U, 0x00U, 0x00U, 0x0FU, 0x89U, 0x00U, 0x00U, 0x00U,
    0x00U, 0x00U, 0x00U, 0x00U, 0x01U, 0x0FU, 0x0DU, 0x0EU, 0x0EU, 0x00U,
    0x00U, 0x02U, 0xC7U, 0xFFU, 0x9BU, 0x00U, 0x00U, 0x00U, 0x01U, 0x00U,
    0x00U
};

typedef struct {
    uint16_t reg;
    uint8_t val;
} Reg16Val;

/* Official ST AN4545 mandatory SR03 private register sequence for VL6180X. */
static const Reg16Val VL6180X_SR03_INIT[] = {
    {0x0207U, 0x01U}, {0x0208U, 0x01U}, {0x0096U, 0x00U}, {0x0097U, 0xFDU},
    {0x00E3U, 0x00U}, {0x00E4U, 0x04U}, {0x00E5U, 0x02U}, {0x00E6U, 0x01U},
    {0x00E7U, 0x03U}, {0x00F5U, 0x02U}, {0x00D9U, 0x05U}, {0x00DBU, 0xCEU},
    {0x00DCU, 0x03U}, {0x00DDU, 0xF8U}, {0x009FU, 0x00U}, {0x00A3U, 0x3CU},
    {0x00B7U, 0x00U}, {0x00BBU, 0x3CU}, {0x00B2U, 0x09U}, {0x00CAU, 0x09U},
    {0x0198U, 0x01U}, {0x01B0U, 0x17U}, {0x01ADU, 0x00U}, {0x00FFU, 0x05U},
    {0x0100U, 0x05U}, {0x0199U, 0x05U}, {0x01A6U, 0x1BU}, {0x01ACU, 0x3EU},
    {0x01A7U, 0x1FU}, {0x0030U, 0x00U}, {0x0011U, 0x10U}, {0x010AU, 0x30U},
    {0x003FU, 0x46U}, {0x0031U, 0xFFU}, {0x0040U, 0x63U}, {0x002EU, 0x01U},
    {0x001BU, 0x09U}, {0x003EU, 0x31U}, {0x0014U, 0x24U}, {0x0016U, 0x00U}
};

static int wr8(TofDevice *d, uint8_t reg, uint8_t val)
{
    return d->ops.write_reg8(d->ops.ctx, d->addr7, reg, &val, 1U);
}

static int rd8(TofDevice *d, uint8_t reg, uint8_t *val)
{
    return d->ops.read_reg8(d->ops.ctx, d->addr7, reg, val, 1U);
}

static int wr16_u8(TofDevice *d, uint16_t reg, uint8_t val)
{
    return d->ops.write_reg16(d->ops.ctx, d->addr7, reg, &val, 1U);
}

static int rd16_u8(TofDevice *d, uint16_t reg, uint8_t *val)
{
    return d->ops.read_reg16(d->ops.ctx, d->addr7, reg, val, 1U);
}

static int wr16_u16be(TofDevice *d, uint16_t reg, uint16_t val)
{
    uint8_t b[2];
    b[0] = (uint8_t)((val >> 8) & 0xFFU);
    b[1] = (uint8_t)(val & 0xFFU);
    return d->ops.write_reg16(d->ops.ctx, d->addr7, reg, b, 2U);
}

const char *tof_chip_name(TofChipKind kind)
{
    switch (kind) {
        case TOF_CHIP_VL53L0X: return "VL53L0X";
        case TOF_CHIP_VL53L1X: return "VL53L1X";
        case TOF_CHIP_VL53L4CD: return "VL53L4CD";
        case TOF_CHIP_VL6180X: return "VL6180X";
        case TOF_CHIP_UNKNOWN: return "UNKNOWN";
        default: return "NONE";
    }
}

void tof_device_reset(TofDevice *dev, const TofI2cOps *ops, uint8_t addr7)
{
    memset(dev, 0, sizeof(*dev));
    if (ops != NULL) {
        dev->ops = *ops;
    }
    dev->addr7 = addr7;
    dev->chip = TOF_CHIP_NONE;
}

static int vl53l0x_single_ref_cal(TofDevice *d, uint8_t vhv_init_byte)
{
    uint32_t start = d->ops.get_ms(d->ops.ctx);
    uint32_t iter = 0U;
    uint8_t st = 0U;

    if (!wr8(d, 0x00U, (uint8_t)(0x01U | vhv_init_byte))) {
        return 0;
    }
    while (iter < TOF_POLL_MAX_ITERS) {
        if (!rd8(d, 0x13U, &st)) {
            return 0;
        }
        if ((st & 0x07U) != 0U) {
            break;
        }
        if ((uint32_t)(d->ops.get_ms(d->ops.ctx) - start) >= TOF_POLL_TIMEOUT_MS) {
            return 0;
        }
        d->ops.delay_ms(d->ops.ctx, 2U);
        ++iter;
    }
    if ((st & 0x07U) == 0U) {
        return 0;
    }
    if (!wr8(d, 0x0BU, 0x01U) || !wr8(d, 0x00U, 0x00U)) {
        return 0;
    }
    return 1;
}

static int vl53l0x_init(TofDevice *d)
{
    uint8_t v = 0U;
    uint8_t limit_be[2] = {0x00U, 0x20U}; /* 0.25 MCPS in 9.7 fixed point */
    size_t i;

    /* 2.8V I/O mode */
    if (!rd8(d, 0x89U, &v) || !wr8(d, 0x89U, (uint8_t)(v | 0x01U))) {
        return 0;
    }
    /* Standard I2C mode + read stop_variable */
    if (!wr8(d, 0x88U, 0x00U) ||
        !wr8(d, 0x80U, 0x01U) || !wr8(d, 0xFFU, 0x01U) || !wr8(d, 0x00U, 0x00U) ||
        !rd8(d, 0x91U, &d->vl53l0x_stop_var) ||
        !wr8(d, 0x00U, 0x01U) || !wr8(d, 0xFFU, 0x00U) || !wr8(d, 0x80U, 0x00U)) {
        return 0;
    }
    /* Disable SIGNAL_RATE_MSRC and SIGNAL_RATE_PRE_RANGE limit checks */
    if (!rd8(d, 0x60U, &v) || !wr8(d, 0x60U, (uint8_t)(v | 0x12U))) {
        return 0;
    }
    if (!d->ops.write_reg8(d->ops.ctx, d->addr7, 0x44U, limit_be, 2U)) {
        return 0;
    }
    if (!wr8(d, 0x01U, 0xFFU)) {
        return 0;
    }

    /* Load ST default tuning settings */
    for (i = 0U; i + 1U < sizeof(VL53L0X_TUNING_PAIRS); i += 2U) {
        if (!wr8(d, VL53L0X_TUNING_PAIRS[i], VL53L0X_TUNING_PAIRS[i + 1U])) {
            return 0;
        }
    }

    /* Interrupt on new sample ready (active low) */
    if (!wr8(d, 0x0AU, 0x04U) || !rd8(d, 0x84U, &v) ||
        !wr8(d, 0x84U, (uint8_t)(v & (uint8_t)~0x10U)) || !wr8(d, 0x0BU, 0x01U)) {
        return 0;
    }

    /* VHV + Phase reference calibration */
    if (!wr8(d, 0x01U, 0x01U) || !vl53l0x_single_ref_cal(d, 0x40U)) {
        return 0;
    }
    if (!wr8(d, 0x01U, 0x02U) || !vl53l0x_single_ref_cal(d, 0x00U)) {
        return 0;
    }
    /* Enable DSS + Pre-range + Final-range */
    if (!wr8(d, 0x01U, 0xE8U)) {
        return 0;
    }
    return 1;
}

static int vl53l0x_read(TofDevice *d, TofReading *out)
{
    uint32_t start;
    uint32_t iter;
    uint8_t v = 0U;
    uint8_t buf[12];
    uint16_t mm;
    uint8_t status;

    if (!wr8(d, 0x80U, 0x01U) || !wr8(d, 0xFFU, 0x01U) || !wr8(d, 0x00U, 0x00U) ||
        !wr8(d, 0x91U, d->vl53l0x_stop_var) ||
        !wr8(d, 0x00U, 0x01U) || !wr8(d, 0xFFU, 0x00U) || !wr8(d, 0x80U, 0x00U)) {
        return 0;
    }
    if (!wr8(d, 0x00U, 0x01U)) {
        return 0;
    }

    start = d->ops.get_ms(d->ops.ctx);
    iter = 0U;
    while (iter < TOF_POLL_MAX_ITERS) {
        if (!rd8(d, 0x00U, &v)) {
            return 0;
        }
        if ((v & 0x01U) == 0U) {
            break;
        }
        if ((uint32_t)(d->ops.get_ms(d->ops.ctx) - start) >= TOF_POLL_TIMEOUT_MS) {
            return 0;
        }
        d->ops.delay_ms(d->ops.ctx, 1U);
        ++iter;
    }
    if ((v & 0x01U) != 0U) {
        return 0;
    }

    start = d->ops.get_ms(d->ops.ctx);
    iter = 0U;
    while (iter < TOF_POLL_MAX_ITERS) {
        if (!rd8(d, 0x13U, &v)) {
            return 0;
        }
        if ((v & 0x07U) != 0U) {
            break;
        }
        if ((uint32_t)(d->ops.get_ms(d->ops.ctx) - start) >= TOF_POLL_TIMEOUT_MS) {
            return 0;
        }
        d->ops.delay_ms(d->ops.ctx, 2U);
        ++iter;
    }
    if ((v & 0x07U) == 0U) {
        return 0;
    }

    if (!d->ops.read_reg8(d->ops.ctx, d->addr7, 0x14U, buf, sizeof(buf))) {
        return 0;
    }
    (void)wr8(d, 0x0BU, 0x01U);

    status = (uint8_t)((buf[0] & 0x78U) >> 3);
    mm = (uint16_t)(((uint16_t)buf[10] << 8) | (uint16_t)buf[11]);
    out->mm = mm;
    out->status = status;
    out->valid = ((status == 11U || status == 0U) && mm >= 20U && mm <= 2000U) ? 1U : 0U;
    return 1;
}

static int vl53l1x_wait_drdy(TofDevice *d)
{
    uint32_t start = d->ops.get_ms(d->ops.ctx);
    uint32_t iter = 0U;
    uint8_t hv = 0U;
    uint8_t st = 0U;
    uint8_t expected_pol;

    if (!rd16_u8(d, 0x0030U, &hv)) {
        return 0;
    }
    expected_pol = ((hv & 0x10U) == 0U) ? 1U : 0U;

    while (iter < TOF_POLL_MAX_ITERS) {
        if (!rd16_u8(d, 0x0031U, &st)) {
            return 0;
        }
        if ((st & 0x01U) == expected_pol) {
            return 1;
        }
        if ((uint32_t)(d->ops.get_ms(d->ops.ctx) - start) >= TOF_POLL_TIMEOUT_MS) {
            return 0;
        }
        d->ops.delay_ms(d->ops.ctx, 2U);
        ++iter;
    }
    return 0;
}

static int vl53l1x_init(TofDevice *d)
{
    uint32_t start = d->ops.get_ms(d->ops.ctx);
    uint32_t iter = 0U;
    uint8_t boot = 0U;
    uint16_t reg;

    while (iter < TOF_POLL_MAX_ITERS) {
        if (!rd16_u8(d, 0x00E5U, &boot)) {
            return 0;
        }
        if ((boot & 0x01U) != 0U) {
            break;
        }
        if ((uint32_t)(d->ops.get_ms(d->ops.ctx) - start) >= TOF_POLL_TIMEOUT_MS) {
            return 0;
        }
        d->ops.delay_ms(d->ops.ctx, 2U);
        ++iter;
    }
    if ((boot & 0x01U) == 0U) {
        return 0;
    }

    for (reg = 0x002DU; reg <= 0x0087U; ++reg) {
        if (!wr16_u8(d, reg, VL53L1X_DEFAULT_CFG[reg - 0x002DU])) {
            return 0;
        }
    }
    /* First ranging cycle required by ST ULD to initialize internal state */
    if (!wr16_u8(d, 0x0087U, 0x40U) || !vl53l1x_wait_drdy(d)) {
        return 0;
    }
    if (!wr16_u8(d, 0x0086U, 0x01U) || !wr16_u8(d, 0x0087U, 0x00U)) {
        return 0;
    }
    /* Short distance mode (40..1300 mm, strong ambient immunity) + 50 ms budget */
    if (!wr16_u8(d, 0x0060U, 0x07U) || !wr16_u8(d, 0x0063U, 0x05U) ||
        !wr16_u8(d, 0x0069U, 0x38U) || !wr16_u16be(d, 0x0078U, 0x0705U) ||
        !wr16_u16be(d, 0x007AU, 0x0606U) ||
        !wr16_u16be(d, 0x005EU, 0x00ADU) || !wr16_u16be(d, 0x0061U, 0x00C6U)) {
        return 0;
    }
    return 1;
}

static int vl53l1x_read(TofDevice *d, TofReading *out)
{
    uint8_t blk[17];
    uint8_t st;
    uint16_t mm;

    if (!wr16_u8(d, 0x0086U, 0x01U) || !wr16_u8(d, 0x0087U, 0x21U)) {
        return 0;
    }
    if (!vl53l1x_wait_drdy(d)) {
        (void)wr16_u8(d, 0x0087U, 0x00U);
        return 0;
    }
    if (!d->ops.read_reg16(d->ops.ctx, d->addr7, 0x0089U, blk, sizeof(blk))) {
        (void)wr16_u8(d, 0x0087U, 0x00U);
        return 0;
    }
    (void)wr16_u8(d, 0x0086U, 0x01U);
    (void)wr16_u8(d, 0x0087U, 0x00U);

    st = (uint8_t)(blk[0] & 0x1FU);
    mm = (uint16_t)(((uint16_t)blk[13] << 8) | (uint16_t)blk[14]);
    out->mm = mm;
    out->status = st;
    out->valid = (st == 9U && mm <= 4000U) ? 1U : 0U;
    return 1;
}

static int vl6180x_init(TofDevice *d)
{
    uint8_t fresh = 0U;
    size_t i;
    if (!rd16_u8(d, 0x0016U, &fresh)) {
        return 0;
    }
    if (fresh == 1U) {
        for (i = 0U; i < sizeof(VL6180X_SR03_INIT) / sizeof(VL6180X_SR03_INIT[0]); ++i) {
            if (!wr16_u8(d, VL6180X_SR03_INIT[i].reg, VL6180X_SR03_INIT[i].val)) {
                return 0;
            }
        }
    }
    return 1;
}

static int vl6180x_read(TofDevice *d, TofReading *out)
{
    uint32_t start = d->ops.get_ms(d->ops.ctx);
    uint32_t iter = 0U;
    uint8_t st = 0U;
    uint8_t rerr = 0U;
    uint8_t mm = 0U;

    if (!wr16_u8(d, 0x0018U, 0x01U)) {
        return 0;
    }
    while (iter < TOF_POLL_MAX_ITERS) {
        if (!rd16_u8(d, 0x004FU, &st)) {
            return 0;
        }
        if ((st & 0x04U) != 0U) {
            break;
        }
        if ((uint32_t)(d->ops.get_ms(d->ops.ctx) - start) >= TOF_POLL_TIMEOUT_MS) {
            return 0;
        }
        d->ops.delay_ms(d->ops.ctx, 2U);
        ++iter;
    }
    if ((st & 0x04U) == 0U) {
        return 0;
    }
    if (!rd16_u8(d, 0x0062U, &mm) || !rd16_u8(d, 0x004DU, &rerr)) {
        return 0;
    }
    (void)wr16_u8(d, 0x0015U, 0x07U);

    out->mm = (uint16_t)mm;
    out->status = (uint8_t)(rerr >> 4);
    out->valid = (out->status == 0U && mm <= 200U) ? 1U : 0U;
    return 1;
}

int tof_detect_and_init(TofDevice *dev)
{
    uint8_t b0 = 0U, b1 = 0U, b2 = 0U;

    dev->chip = TOF_CHIP_NONE;
    dev->initialized = 0U;
    dev->id_bytes[0] = 0U;
    dev->id_bytes[1] = 0U;
    dev->id_bytes[2] = 0U;

    if (!dev->ops.probe(dev->ops.ctx, dev->addr7)) {
        return 0;
    }

    /* 1. Check VL53L0X (8-bit reg 0xC0..0xC2 == 0xEE, 0xAA, 0x10) */
    if (rd8(dev, 0xC0U, &b0) && rd8(dev, 0xC1U, &b1) && rd8(dev, 0xC2U, &b2)) {
        dev->id_bytes[0] = b0;
        dev->id_bytes[1] = b1;
        dev->id_bytes[2] = b2;
        if (b0 == 0xEEU && b1 == 0xAAU && b2 == 0x10U) {
            dev->chip = TOF_CHIP_VL53L0X;
            if (vl53l0x_init(dev)) {
                dev->initialized = 1U;
                return 1;
            }
            return 0;
        }
    }

    /* 2. Check VL53L1X / VL53L4CD (16-bit reg 0x010F..0x0110) */
    if (rd16_u8(dev, 0x010FU, &b0) && rd16_u8(dev, 0x0110U, &b1)) {
        if (b0 == 0xEAU && b1 == 0xCCU) {
            dev->id_bytes[0] = b0;
            dev->id_bytes[1] = b1;
            dev->id_bytes[2] = 0U;
            dev->chip = TOF_CHIP_VL53L1X;
            if (vl53l1x_init(dev)) {
                dev->initialized = 1U;
                return 1;
            }
            return 0;
        }
        if (b0 == 0xEBU && b1 == 0xAAU) {
            dev->id_bytes[0] = b0;
            dev->id_bytes[1] = b1;
            dev->id_bytes[2] = 0U;
            dev->chip = TOF_CHIP_VL53L4CD;
            return 0;
        }
    }

    /* 3. Check VL6180X (16-bit reg 0x0000 == 0xB4) */
    if (rd16_u8(dev, 0x0000U, &b0) && b0 == 0xB4U) {
        dev->id_bytes[0] = b0;
        dev->id_bytes[1] = 0U;
        dev->id_bytes[2] = 0U;
        dev->chip = TOF_CHIP_VL6180X;
        if (vl6180x_init(dev)) {
            dev->initialized = 1U;
            return 1;
        }
        return 0;
    }

    dev->chip = TOF_CHIP_UNKNOWN;
    return 0;
}

int tof_read_mm(TofDevice *dev, TofReading *out)
{
    int ok = 0;
    if (dev == NULL || out == NULL || dev->initialized == 0U) {
        return 0;
    }
    out->mm = 0U;
    out->status = 0xFFU;
    out->valid = 0U;

    if (dev->chip == TOF_CHIP_VL53L0X) {
        ok = vl53l0x_read(dev, out);
    } else if (dev->chip == TOF_CHIP_VL53L1X) {
        ok = vl53l1x_read(dev, out);
    } else if (dev->chip == TOF_CHIP_VL6180X) {
        ok = vl6180x_read(dev, out);
    }

    if (ok) {
        dev->last_mm = out->mm;
        dev->last_status = out->status;
        dev->last_valid = out->valid;
        ++dev->read_ok;
    } else {
        ++dev->read_fail;
    }
    return ok;
}

static char up_ascii(char c)
{
    if (c >= 'a' && c <= 'z') {
        return (char)(c - ('a' - 'A'));
    }
    return c;
}

static int ieq(const char *a, const char *b)
{
    size_t i = 0U;
    while (a[i] != '\0' && b[i] != '\0') {
        if (up_ascii(a[i]) != up_ascii(b[i])) {
            return 0;
        }
        ++i;
    }
    return (a[i] == '\0' && b[i] == '\0') ? 1 : 0;
}

static int parse_u8(const char *s, uint8_t *out)
{
    uint32_t v = 0U;
    size_t n = 0U;
    if (s == NULL || *s == '\0') {
        return 0;
    }
    while (*s != '\0') {
        if (*s < '0' || *s > '9') {
            return 0;
        }
        v = v * 10U + (uint32_t)(*s - '0');
        if (v > 255U) {
            return 0;
        }
        ++n;
        ++s;
    }
    if (n == 0U) {
        return 0;
    }
    *out = (uint8_t)v;
    return 1;
}

void tof_line_reset(TofLine *line)
{
    line->len = 0U;
    line->overflow = 0U;
    line->buf[0] = '\0';
}

int tof_line_push(TofLine *line, uint8_t byte)
{
    if (byte == '\r' || byte == '\n') {
        if (line->overflow != 0U) {
            tof_line_reset(line);
            return -1;
        }
        if (line->len == 0U) {
            return 0;
        }
        line->buf[line->len] = '\0';
        return 1;
    }
    if (line->overflow != 0U) {
        return 0;
    }
    if (line->len + 1U >= TOF_LINE_CAP) {
        line->overflow = 1U;
        line->len = 0U;
        line->buf[0] = '\0';
        return 0;
    }
    line->buf[line->len++] = (char)byte;
    return 0;
}

static const char *skip_ws(const char *p)
{
    while (*p == ' ' || *p == '\t') {
        ++p;
    }
    return p;
}

static const char *next_tok(const char *p, char *dst, size_t cap)
{
    size_t n = 0U;
    p = skip_ws(p);
    while (*p != '\0' && *p != ' ' && *p != '\t') {
        if (n + 1U >= cap) {
            return NULL;
        }
        dst[n++] = *p++;
    }
    dst[n] = '\0';
    return p;
}

int tof_parse_cli(const char *text, TofCliCmd *out)
{
    char t0[16], t1[16];
    const char *p;
    uint8_t n = 0U;

    out->kind = TOF_CLI_INVALID;
    out->count = 0U;
    if (text == NULL) {
        return 0;
    }
    p = next_tok(text, t0, sizeof(t0));
    if (p == NULL || t0[0] == '\0') { return 0; }
    p = next_tok(p, t1, sizeof(t1));
    if (p == NULL) { return 0; }
    p = skip_ws(p);
    if (*p != '\0') { return 0; }

    if (t1[0] == '\0') {
        if (ieq(t0, "PING")) { out->kind = TOF_CLI_PING; return 1; }
        if (ieq(t0, "HELP")) { out->kind = TOF_CLI_HELP; return 1; }
        if (ieq(t0, "STATUS")) { out->kind = TOF_CLI_STATUS; return 1; }
        if (ieq(t0, "TOFON")) { out->kind = TOF_CLI_TOFON; return 1; }
        if (ieq(t0, "TOFOFF")) { out->kind = TOF_CLI_TOFOFF; return 1; }
        if (ieq(t0, "SCAN")) { out->kind = TOF_CLI_SCAN; return 1; }
        if (ieq(t0, "READ")) { out->kind = TOF_CLI_READ; return 1; }
        return 0;
    }

    if (ieq(t0, "READN") && parse_u8(t1, &n) && n >= 1U && n <= TOF_MAX_READN) {
        out->kind = TOF_CLI_READN;
        out->count = n;
        return 1;
    }
    return 0;
}

size_t tof_buf_str(char *dst, size_t cap, size_t pos, const char *s)
{
    if (dst == NULL || cap == 0U || s == NULL) {
        return pos;
    }
    while (*s != '\0' && pos + 1U < cap) {
        dst[pos++] = *s++;
    }
    if (pos < cap) {
        dst[pos] = '\0';
    }
    return pos;
}

size_t tof_buf_u32(char *dst, size_t cap, size_t pos, uint32_t v)
{
    char rev[12];
    size_t n = 0U;
    if (v == 0U) {
        return tof_buf_str(dst, cap, pos, "0");
    }
    while (v > 0U && n < sizeof(rev)) {
        rev[n++] = (char)('0' + (v % 10U));
        v /= 10U;
    }
    while (n > 0U && pos + 1U < cap) {
        dst[pos++] = rev[--n];
    }
    if (pos < cap) {
        dst[pos] = '\0';
    }
    return pos;
}

size_t tof_buf_hex2(char *dst, size_t cap, size_t pos, uint8_t v)
{
    static const char HEX[] = "0123456789ABCDEF";
    char s[3];
    s[0] = HEX[(v >> 4) & 0x0FU];
    s[1] = HEX[v & 0x0FU];
    s[2] = '\0';
    return tof_buf_str(dst, cap, pos, s);
}
