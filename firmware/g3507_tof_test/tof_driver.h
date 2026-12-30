#ifndef TOF_DRIVER_H
#define TOF_DRIVER_H

#include <stddef.h>
#include <stdint.h>

enum {
    TOF_I2C_ADDR_DEFAULT = 0x29U,
    TOF_LINE_CAP = 64U,
    TOF_MAX_READN = 20U
};

typedef enum {
    TOF_CHIP_NONE = 0,
    TOF_CHIP_VL53L0X,
    TOF_CHIP_VL53L1X,
    TOF_CHIP_VL53L4CD,
    TOF_CHIP_VL6180X,
    TOF_CHIP_UNKNOWN
} TofChipKind;

typedef enum {
    TOF_CLI_INVALID = 0,
    TOF_CLI_PING,
    TOF_CLI_HELP,
    TOF_CLI_STATUS,
    TOF_CLI_TOFON,
    TOF_CLI_TOFOFF,
    TOF_CLI_SCAN,
    TOF_CLI_READ,
    TOF_CLI_READN
} TofCliKind;

typedef struct {
    TofCliKind kind;
    uint8_t count;
} TofCliCmd;

typedef struct {
    char buf[TOF_LINE_CAP];
    size_t len;
    uint8_t overflow;
} TofLine;

typedef struct {
    void *ctx;
    int (*probe)(void *ctx, uint8_t addr7);
    int (*write_reg8)(void *ctx, uint8_t addr7, uint8_t reg, const uint8_t *data, size_t len);
    int (*read_reg8)(void *ctx, uint8_t addr7, uint8_t reg, uint8_t *data, size_t len);
    int (*write_reg16)(void *ctx, uint8_t addr7, uint16_t reg, const uint8_t *data, size_t len);
    int (*read_reg16)(void *ctx, uint8_t addr7, uint16_t reg, uint8_t *data, size_t len);
    void (*delay_ms)(void *ctx, uint32_t ms);
    uint32_t (*get_ms)(void *ctx);
} TofI2cOps;

typedef struct {
    TofI2cOps ops;
    uint8_t addr7;
    TofChipKind chip;
    uint8_t initialized;
    uint8_t vl53l0x_stop_var;
    uint8_t id_bytes[3];
    uint16_t last_mm;
    uint8_t last_status;
    uint8_t last_valid;
    uint32_t read_ok;
    uint32_t read_fail;
} TofDevice;

typedef struct {
    uint16_t mm;
    uint8_t status;
    uint8_t valid;
} TofReading;

const char *tof_chip_name(TofChipKind kind);
void tof_device_reset(TofDevice *dev, const TofI2cOps *ops, uint8_t addr7);
int tof_detect_and_init(TofDevice *dev);
int tof_read_mm(TofDevice *dev, TofReading *out);

void tof_line_reset(TofLine *line);
int tof_line_push(TofLine *line, uint8_t byte);
int tof_parse_cli(const char *text, TofCliCmd *out);

size_t tof_buf_str(char *dst, size_t cap, size_t pos, const char *s);
size_t tof_buf_u32(char *dst, size_t cap, size_t pos, uint32_t v);
size_t tof_buf_hex2(char *dst, size_t cap, size_t pos, uint8_t v);

#endif
