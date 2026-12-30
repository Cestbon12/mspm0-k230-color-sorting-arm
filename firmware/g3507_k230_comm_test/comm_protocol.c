#include "comm_protocol.h"

#include <string.h>

void CommLine_Init(CommLine *line)
{
    if (!line) return;
    line->used = 0U;
    line->discard = 0U;
    line->data[0] = '\0';
}

void CommLine_Reset(CommLine *line)
{
    CommLine_Init(line);
}

void CommLine_MarkCorrupt(CommLine *line)
{
    if (!line) return;
    line->used = 0U;
    line->discard = 1U;
    line->data[0] = '\0';
}

CommLineStatus CommLine_Feed(CommLine *line, uint8_t byte)
{
    if (!line) return COMM_LINE_NONE;

    if (byte == '\r' || byte == '\n') {
        if (line->discard) {
            line->used = 0U;
            line->discard = 0U;
            line->data[0] = '\0';
            return COMM_LINE_OVERFLOW;
        }
        if (line->used == 0U) {
            return COMM_LINE_NONE;
        }
        line->data[line->used] = '\0';
        line->used = 0U;
        return COMM_LINE_READY;
    }

    if (line->discard) {
        return COMM_LINE_NONE;
    }

    if (byte < 0x20U || byte > 0x7EU || line->used >= (COMM_LINE_MAX - 1U)) {
        line->used = 0U;
        line->discard = 1U;
        line->data[0] = '\0';
        return COMM_LINE_NONE;
    }

    line->data[line->used++] = (char)byte;
    line->data[line->used] = '\0';
    return COMM_LINE_NONE;
}

static int parse_u32_exact(const char *s, uint32_t *out)
{
    uint32_t value = 0U;
    size_t digits = 0U;

    if (!s || !out || *s == '\0') return 0;
    while (*s != '\0') {
        uint32_t d;
        if (*s < '0' || *s > '9') return 0;
        d = (uint32_t)(*s - '0');
        if (value > (0xFFFFFFFFUL - d) / 10UL) return 0;
        value = value * 10UL + d;
        ++digits;
        ++s;
    }
    if (digits == 0U) return 0;
    *out = value;
    return 1;
}

static int hex_nibble(char c, uint8_t *out)
{
    if (c >= '0' && c <= '9') {
        *out = (uint8_t)(c - '0');
        return 1;
    }
    if (c >= 'A' && c <= 'F') {
        *out = (uint8_t)(c - 'A' + 10);
        return 1;
    }
    if (c >= 'a' && c <= 'f') {
        *out = (uint8_t)(c - 'a' + 10);
        return 1;
    }
    return 0;
}

static int validate_at_frame(const char *line, uint32_t *seq_out)
{
    const char *p;
    const char *star = NULL;
    uint8_t xor_calc = 0U;
    uint8_t hi = 0U;
    uint8_t lo = 0U;
    uint32_t seq = 0U;
    size_t seq_digits = 0U;

    /* Minimum format: "@T,<seq>,...*XX" */
    if (!line || line[0] != '@' || line[1] != 'T' || line[2] != ',') {
        return 0;
    }

    for (p = line + 1; *p != '\0'; ++p) {
        if (*p == '*') {
            star = p;
            break;
        }
        xor_calc ^= (uint8_t)(*p);
    }

    if (!star || star[1] == '\0' || star[2] == '\0' || star[3] != '\0') {
        return 0;
    }
    if (!hex_nibble(star[1], &hi) || !hex_nibble(star[2], &lo)) {
        return 0;
    }
    if (xor_calc != (uint8_t)((hi << 4U) | lo)) {
        return 0;
    }

    /* Extract seq from field 1: "@T,<seq>,..." */
    p = line + 3;
    while (*p >= '0' && *p <= '9') {
        uint32_t d = (uint32_t)(*p - '0');
        if (seq > (0xFFFFFFFFUL - d) / 10UL) return 0;
        seq = seq * 10UL + d;
        ++seq_digits;
        ++p;
    }
    if (seq_digits == 0U || *p != ',') {
        return 0;
    }
    if (seq_out) {
        *seq_out = seq;
    }
    return 1;
}

K230Msg Comm_ParseK230Line(const char *line)
{
    K230Msg msg;
    msg.kind = K230_MSG_UNKNOWN;
    msg.seq = 0U;

    if (!line) return msg;

    if (strncmp(line, "PING K230 ", 10U) == 0) {
        if (parse_u32_exact(line + 10U, &msg.seq)) {
            msg.kind = K230_MSG_PING;
        }
        return msg;
    }

    if (strncmp(line, "PONG K230 ", 10U) == 0) {
        if (parse_u32_exact(line + 10U, &msg.seq)) {
            msg.kind = K230_MSG_PONG;
        }
        return msg;
    }

    if (line[0] == '@' && line[1] == 'T') {
        if (validate_at_frame(line, &msg.seq)) {
            msg.kind = K230_MSG_AT_OK;
        } else {
            msg.kind = K230_MSG_AT_BAD;
        }
        return msg;
    }

    return msg;
}

PcCmdKind Comm_ParsePcCommand(const char *line)
{
    if (!line) return PC_CMD_UNKNOWN;
    if (strcmp(line, "HELP") == 0) return PC_CMD_HELP;
    if (strcmp(line, "PING") == 0) return PC_CMD_PING;
    if (strcmp(line, "STATUS") == 0) return PC_CMD_STATUS;
    if (strcmp(line, "SEND") == 0) return PC_CMD_SEND;
    if (strcmp(line, "AUTO ON") == 0) return PC_CMD_AUTO_ON;
    if (strcmp(line, "AUTO OFF") == 0) return PC_CMD_AUTO_OFF;
    if (strcmp(line, "RESET") == 0) return PC_CMD_RESET;
    return PC_CMD_UNKNOWN;
}

void CommFmt_Init(CommFmt *fmt, char *buf, size_t cap)
{
    if (!fmt) return;
    fmt->buf = buf;
    fmt->cap = cap;
    fmt->len = 0U;
    fmt->truncated = 0U;
    if (buf && cap > 0U) {
        buf[0] = '\0';
    }
}

void CommFmt_Char(CommFmt *fmt, char c)
{
    if (!fmt || !fmt->buf || fmt->cap == 0U) return;
    if (fmt->len + 1U >= fmt->cap) {
        fmt->truncated = 1U;
        return;
    }
    fmt->buf[fmt->len++] = c;
    fmt->buf[fmt->len] = '\0';
}

void CommFmt_Str(CommFmt *fmt, const char *s)
{
    if (!fmt || !s) return;
    while (*s != '\0') {
        CommFmt_Char(fmt, *s++);
    }
}

void CommFmt_U32(CommFmt *fmt, uint32_t v)
{
    char digits[10];
    size_t count = 0U;

    if (!fmt) return;
    if (v == 0U) {
        CommFmt_Char(fmt, '0');
        return;
    }
    while (v > 0U && count < sizeof(digits)) {
        digits[count++] = (char)('0' + (v % 10UL));
        v /= 10UL;
    }
    while (count > 0U) {
        CommFmt_Char(fmt, digits[--count]);
    }
}

void CommFmt_Sanitized(CommFmt *fmt, const char *s, size_t max_chars)
{
    size_t i = 0U;
    if (!fmt || !s) return;
    while (*s != '\0' && i < max_chars) {
        uint8_t ch = (uint8_t)(*s++);
        if (ch >= 0x20U && ch <= 0x7EU) {
            CommFmt_Char(fmt, (char)ch);
        } else {
            CommFmt_Char(fmt, '?');
        }
        ++i;
    }
    if (*s != '\0') {
        CommFmt_Str(fmt, "...");
    }
}

size_t Comm_FormatPingG3507(char *buf, size_t cap, uint32_t seq)
{
    CommFmt fmt;
    CommFmt_Init(&fmt, buf, cap);
    CommFmt_Str(&fmt, "PING G3507 ");
    CommFmt_U32(&fmt, seq);
    CommFmt_Str(&fmt, "\r\n");
    return fmt.len;
}

size_t Comm_FormatPongG3507(char *buf, size_t cap, uint32_t seq)
{
    CommFmt fmt;
    CommFmt_Init(&fmt, buf, cap);
    CommFmt_Str(&fmt, "PONG G3507 ");
    CommFmt_U32(&fmt, seq);
    CommFmt_Str(&fmt, "\r\n");
    return fmt.len;
}
