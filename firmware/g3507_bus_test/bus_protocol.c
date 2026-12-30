#include "bus_protocol.h"

#include <string.h>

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

static int parse_u16(const char *s, uint16_t *out)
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
        if (v > 65535U) {
            return 0;
        }
        ++n;
        ++s;
    }
    if (n == 0U) {
        return 0;
    }
    *out = (uint16_t)v;
    return 1;
}

int bus_id_valid(uint8_t id)
{
    return (id >= 1U && id <= 3U) ? 1 : 0;
}

int bus_pos_in_safe_range(uint8_t id, uint16_t pos)
{
    if (id == 1U) { return (pos >= 80U && pos <= 450U) ? 1 : 0; }
    if (id == 2U) { return (pos >= 70U && pos <= 360U) ? 1 : 0; }
    if (id == 3U) { return (pos >= 160U && pos <= 390U) ? 1 : 0; }
    return 0;
}

static uint8_t calc_checksum(const uint8_t *frame, size_t total_len)
{
    uint32_t sum = 0U;
    size_t i;
    for (i = 2U; i + 1U < total_len; ++i) {
        sum += frame[i];
    }
    return (uint8_t)(255U - (sum & 255U));
}

size_t bus_build_read_cmd(uint8_t id, uint8_t cmd, uint8_t out[6])
{
    if (!bus_id_valid(id)) {
        return 0U;
    }
    if (cmd != BUS_CMD_POS_READ && cmd != BUS_CMD_VIN_READ && cmd != BUS_CMD_TEMP_READ) {
        return 0U;
    }
    out[0] = 0x55U;
    out[1] = 0x55U;
    out[2] = id;
    out[3] = 3U;
    out[4] = cmd;
    out[5] = calc_checksum(out, 6U);
    return 6U;
}

size_t bus_build_move_cmd(uint8_t id, uint16_t pos, uint16_t duration_ms, uint8_t out[10])
{
    if (!bus_id_valid(id) || !bus_pos_in_safe_range(id, pos)) {
        return 0U;
    }
    if (duration_ms < BUS_MIN_DURATION_MS || duration_ms > BUS_MAX_DURATION_MS) {
        return 0U;
    }
    out[0] = 0x55U;
    out[1] = 0x55U;
    out[2] = id;
    out[3] = 7U;
    out[4] = BUS_CMD_MOVE_TIME_WRITE;
    out[5] = (uint8_t)(pos & 0xFFU);
    out[6] = (uint8_t)((pos >> 8) & 0xFFU);
    out[7] = (uint8_t)(duration_ms & 0xFFU);
    out[8] = (uint8_t)((duration_ms >> 8) & 0xFFU);
    out[9] = calc_checksum(out, 10U);
    return 10U;
}

size_t bus_build_unload_cmd(uint8_t id, uint8_t out[7])
{
    if (!bus_id_valid(id)) {
        return 0U;
    }
    out[0] = 0x55U;
    out[1] = 0x55U;
    out[2] = id;
    out[3] = 4U;
    out[4] = BUS_CMD_LOAD_OR_UNLOAD_WRITE;
    out[5] = 0U;
    out[6] = calc_checksum(out, 7U);
    return 7U;
}

void bus_parser_reset(BusRxParser *p)
{
    p->len = 0U;
    p->noise_bytes = 0U;
    p->bad_checksums = 0U;
    p->echo_frames = 0U;
    p->accepted_frames = 0U;
}

static void shift_left(BusRxParser *p, uint8_t n)
{
    uint8_t i;
    if (n >= p->len) {
        p->len = 0U;
        return;
    }
    for (i = 0U; (uint8_t)(i + n) < p->len; ++i) {
        p->buf[i] = p->buf[i + n];
    }
    p->len = (uint8_t)(p->len - n);
}

int bus_parser_feed(
    BusRxParser *p,
    uint8_t byte,
    uint8_t expected_id,
    uint8_t expected_cmd,
    BusReply *out)
{
    if (p->len >= sizeof(p->buf)) {
        shift_left(p, 1U);
        ++p->noise_bytes;
    }
    p->buf[p->len++] = byte;

    while (p->len >= 2U) {
        uint8_t flen;
        uint8_t total;
        uint8_t i;

        if (p->buf[0] != 0x55U || p->buf[1] != 0x55U) {
            shift_left(p, 1U);
            ++p->noise_bytes;
            continue;
        }
        if (p->len < 4U) {
            return 0;
        }
        flen = p->buf[3];
        if (flen < 3U || flen > 7U) {
            shift_left(p, 1U);
            ++p->noise_bytes;
            continue;
        }
        total = (uint8_t)(flen + 3U);
        if (p->len < total) {
            return 0;
        }
        if (p->buf[total - 1U] != calc_checksum(p->buf, total)) {
            shift_left(p, 1U);
            ++p->bad_checksums;
            continue;
        }

        if (flen == 3U) {
            /* Half-duplex TX echo of a 6-byte read request. */
            ++p->echo_frames;
            shift_left(p, total);
            continue;
        }

        if (p->buf[2] == expected_id && p->buf[4] == expected_cmd) {
            uint8_t plen = (uint8_t)(flen - 3U);
            if (plen <= 4U && out != NULL) {
                out->id = p->buf[2];
                out->cmd = p->buf[4];
                out->param_len = plen;
                for (i = 0U; i < plen; ++i) {
                    out->params[i] = p->buf[5U + i];
                }
            }
            ++p->accepted_frames;
            shift_left(p, total);
            return 1;
        }

        /* Valid frame for another ID/command: discard cleanly. */
        shift_left(p, total);
    }
    return 0;
}

int16_t bus_decode_i16_le(const uint8_t b[2])
{
    uint16_t raw = (uint16_t)((uint16_t)b[0] | ((uint16_t)b[1] << 8));
    return (int16_t)raw;
}

uint16_t bus_decode_u16_le(const uint8_t b[2])
{
    return (uint16_t)((uint16_t)b[0] | ((uint16_t)b[1] << 8));
}

void bus_line_reset(BusLine *line)
{
    line->len = 0U;
    line->overflow = 0U;
    line->buf[0] = '\0';
}

int bus_line_push(BusLine *line, uint8_t byte)
{
    if (byte == '\r' || byte == '\n') {
        if (line->overflow != 0U) {
            bus_line_reset(line);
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
    if (line->len + 1U >= BUS_LINE_CAP) {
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

int bus_parse_cli(const char *text, BusCliCmd *out)
{
    char t0[16], t1[16], t2[16], t3[16];
    const char *p;
    uint16_t v1 = 0U, v2 = 0U, v3 = 0U;

    out->kind = BUS_CLI_INVALID;
    out->id = 0U;
    out->pos = 0U;
    out->duration_ms = 0U;

    if (text == NULL) {
        return 0;
    }
    p = next_tok(text, t0, sizeof(t0));
    if (p == NULL || t0[0] == '\0') { return 0; }
    p = next_tok(p, t1, sizeof(t1));
    if (p == NULL) { return 0; }
    p = next_tok(p, t2, sizeof(t2));
    if (p == NULL) { return 0; }
    p = next_tok(p, t3, sizeof(t3));
    if (p == NULL) { return 0; }
    p = skip_ws(p);
    if (*p != '\0') { return 0; }

    if (t1[0] == '\0') {
        if (ieq(t0, "PING")) { out->kind = BUS_CLI_PING; return 1; }
        if (ieq(t0, "HELP")) { out->kind = BUS_CLI_HELP; return 1; }
        if (ieq(t0, "STATUS")) { out->kind = BUS_CLI_STATUS; return 1; }
        if (ieq(t0, "PINCHECK")) { out->kind = BUS_CLI_PINCHECK; return 1; }
        if (ieq(t0, "BUSON")) { out->kind = BUS_CLI_BUSON; return 1; }
        if (ieq(t0, "BUSOFF")) { out->kind = BUS_CLI_BUSOFF; return 1; }
        if (ieq(t0, "READALL")) { out->kind = BUS_CLI_READALL; return 1; }
        return 0;
    }

    if (t2[0] == '\0') {
        if (!parse_u16(t1, &v1) || v1 < 1U || v1 > 3U) {
            return 0;
        }
        out->id = (uint8_t)v1;
        if (ieq(t0, "READ")) { out->kind = BUS_CLI_READ; return 1; }
        if (ieq(t0, "UNLOAD")) { out->kind = BUS_CLI_UNLOAD; return 1; }
        return 0;
    }

    if (ieq(t0, "MOVE") && t3[0] != '\0') {
        if (!parse_u16(t1, &v1) || !parse_u16(t2, &v2) || !parse_u16(t3, &v3)) {
            return 0;
        }
        if (v1 < 1U || v1 > 3U) { return 0; }
        if (!bus_pos_in_safe_range((uint8_t)v1, v2)) { return 0; }
        if (v3 < BUS_MIN_DURATION_MS || v3 > BUS_MAX_DURATION_MS) { return 0; }
        out->kind = BUS_CLI_MOVE;
        out->id = (uint8_t)v1;
        out->pos = v2;
        out->duration_ms = v3;
        return 1;
    }

    return 0;
}

size_t bus_buf_str(char *dst, size_t cap, size_t pos, const char *s)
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

size_t bus_buf_u32(char *dst, size_t cap, size_t pos, uint32_t v)
{
    char rev[12];
    size_t n = 0U;
    if (v == 0U) {
        return bus_buf_str(dst, cap, pos, "0");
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

size_t bus_buf_i32(char *dst, size_t cap, size_t pos, int32_t v)
{
    uint32_t mag;
    if (v < 0) {
        pos = bus_buf_str(dst, cap, pos, "-");
        mag = (uint32_t)(-(v + 1)) + 1U;
        return bus_buf_u32(dst, cap, pos, mag);
    }
    return bus_buf_u32(dst, cap, pos, (uint32_t)v);
}
