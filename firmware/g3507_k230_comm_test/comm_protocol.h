#ifndef COMM_PROTOCOL_H
#define COMM_PROTOCOL_H

#include <stddef.h>
#include <stdint.h>

enum {
    COMM_LINE_MAX = 96U
};

typedef enum {
    COMM_LINE_NONE = 0,
    COMM_LINE_READY = 1,
    COMM_LINE_OVERFLOW = 2
} CommLineStatus;

typedef struct {
    char data[COMM_LINE_MAX];
    uint8_t used;
    uint8_t discard;
} CommLine;

typedef enum {
    K230_MSG_UNKNOWN = 0,
    K230_MSG_PING = 1,    /* PING K230 <seq> */
    K230_MSG_PONG = 2,    /* PONG K230 <seq> */
    K230_MSG_AT_OK = 3,   /* @T,...*XX valid XOR checksum */
    K230_MSG_AT_BAD = 4   /* @T... malformed or bad XOR checksum */
} K230MsgKind;

typedef struct {
    K230MsgKind kind;
    uint32_t seq;
} K230Msg;

typedef enum {
    PC_CMD_UNKNOWN = 0,
    PC_CMD_HELP = 1,
    PC_CMD_PING = 2,
    PC_CMD_STATUS = 3,
    PC_CMD_SEND = 4,
    PC_CMD_AUTO_ON = 5,
    PC_CMD_AUTO_OFF = 6,
    PC_CMD_RESET = 7
} PcCmdKind;

typedef struct {
    char *buf;
    size_t cap;
    size_t len;
    uint8_t truncated;
} CommFmt;

void CommLine_Init(CommLine *line);
void CommLine_Reset(CommLine *line);
void CommLine_MarkCorrupt(CommLine *line);
CommLineStatus CommLine_Feed(CommLine *line, uint8_t byte);

K230Msg Comm_ParseK230Line(const char *line);
PcCmdKind Comm_ParsePcCommand(const char *line);

void CommFmt_Init(CommFmt *fmt, char *buf, size_t cap);
void CommFmt_Str(CommFmt *fmt, const char *s);
void CommFmt_Char(CommFmt *fmt, char c);
void CommFmt_U32(CommFmt *fmt, uint32_t v);
void CommFmt_Sanitized(CommFmt *fmt, const char *s, size_t max_chars);

size_t Comm_FormatPingG3507(char *buf, size_t cap, uint32_t seq);
size_t Comm_FormatPongG3507(char *buf, size_t cap, uint32_t seq);

#endif
