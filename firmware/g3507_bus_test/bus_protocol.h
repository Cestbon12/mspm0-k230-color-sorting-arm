#ifndef BUS_PROTOCOL_H
#define BUS_PROTOCOL_H

#include <stddef.h>
#include <stdint.h>

enum {
    BUS_CMD_MOVE_TIME_WRITE = 1U,
    BUS_CMD_TEMP_READ = 26U,
    BUS_CMD_VIN_READ = 27U,
    BUS_CMD_POS_READ = 28U,
    BUS_CMD_LOAD_OR_UNLOAD_WRITE = 31U,
    BUS_LINE_CAP = 64U,
    BUS_MIN_DURATION_MS = 600U,
    BUS_MAX_DURATION_MS = 5000U,
    BUS_MAX_STEP = 180U,
    BUS_MIN_VIN_MV = 5800U,
    BUS_MAX_TEMP_C = 65U
};

typedef enum {
    BUS_CLI_INVALID = 0,
    BUS_CLI_PING,
    BUS_CLI_HELP,
    BUS_CLI_STATUS,
    BUS_CLI_PINCHECK,
    BUS_CLI_BUSON,
    BUS_CLI_BUSOFF,
    BUS_CLI_READ,
    BUS_CLI_READALL,
    BUS_CLI_MOVE,
    BUS_CLI_UNLOAD
} BusCliKind;

typedef struct {
    BusCliKind kind;
    uint8_t id;
    uint16_t pos;
    uint16_t duration_ms;
} BusCliCmd;

typedef struct {
    char buf[BUS_LINE_CAP];
    size_t len;
    uint8_t overflow;
} BusLine;

typedef struct {
    uint8_t buf[16];
    uint8_t len;
    uint32_t noise_bytes;
    uint32_t bad_checksums;
    uint32_t echo_frames;
    uint32_t accepted_frames;
} BusRxParser;

typedef struct {
    uint8_t id;
    uint8_t cmd;
    uint8_t param_len;
    uint8_t params[4];
} BusReply;

int bus_id_valid(uint8_t id);
int bus_pos_in_safe_range(uint8_t id, uint16_t pos);

size_t bus_build_read_cmd(uint8_t id, uint8_t cmd, uint8_t out[6]);
size_t bus_build_move_cmd(uint8_t id, uint16_t pos, uint16_t duration_ms, uint8_t out[10]);
size_t bus_build_unload_cmd(uint8_t id, uint8_t out[7]);

void bus_parser_reset(BusRxParser *p);
/* Returns 1 when a valid non-echo reply matching expected_id & expected_cmd is parsed. */
int bus_parser_feed(
    BusRxParser *p,
    uint8_t byte,
    uint8_t expected_id,
    uint8_t expected_cmd,
    BusReply *out);

int16_t bus_decode_i16_le(const uint8_t b[2]);
uint16_t bus_decode_u16_le(const uint8_t b[2]);

void bus_line_reset(BusLine *line);
int bus_line_push(BusLine *line, uint8_t byte);
int bus_parse_cli(const char *text, BusCliCmd *out);

size_t bus_buf_str(char *dst, size_t cap, size_t pos, const char *s);
size_t bus_buf_u32(char *dst, size_t cap, size_t pos, uint32_t v);
size_t bus_buf_i32(char *dst, size_t cap, size_t pos, int32_t v);

#endif
