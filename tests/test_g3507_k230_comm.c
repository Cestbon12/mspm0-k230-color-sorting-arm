#include "comm_protocol.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static void feed_str(CommLine *line, const char *s, CommLineStatus *last_status)
{
    CommLineStatus st = COMM_LINE_NONE;
    while (*s != '\0') {
        st = CommLine_Feed(line, (uint8_t)(*s++));
        if (st != COMM_LINE_NONE) {
            *last_status = st;
        }
    }
}

static void test_line_accumulator(void)
{
    CommLine line;
    CommLineStatus st = COMM_LINE_NONE;
    size_t i;

    CommLine_Init(&line);
    feed_str(&line, "PING K230 12\r\n", &st);
    assert(st == COMM_LINE_READY);
    assert(strcmp(line.data, "PING K230 12") == 0);

    /* LF-only ending */
    st = COMM_LINE_NONE;
    feed_str(&line, "PONG K230 99\n", &st);
    assert(st == COMM_LINE_READY);
    assert(strcmp(line.data, "PONG K230 99") == 0);

    /* Exact maximum length line (COMM_LINE_MAX - 1 = 95 chars) must succeed */
    CommLine_Init(&line);
    for (i = 0; i < COMM_LINE_MAX - 1U; ++i) {
        assert(CommLine_Feed(&line, (uint8_t)'A') == COMM_LINE_NONE);
    }
    assert(CommLine_Feed(&line, (uint8_t)'\n') == COMM_LINE_READY);
    assert(strlen(line.data) == COMM_LINE_MAX - 1U);

    /* Overlong line (COMM_LINE_MAX chars) must report overflow and recover on next line */
    CommLine_Init(&line);
    for (i = 0; i < COMM_LINE_MAX + 20U; ++i) {
        assert(CommLine_Feed(&line, (uint8_t)'B') == COMM_LINE_NONE);
    }
    assert(CommLine_Feed(&line, (uint8_t)'\n') == COMM_LINE_OVERFLOW);
    st = COMM_LINE_NONE;
    feed_str(&line, "PING K230 7\r\n", &st);
    assert(st == COMM_LINE_READY);
    assert(strcmp(line.data, "PING K230 7") == 0);

    /* Control / non-ASCII byte rejects current line and recovers cleanly */
    CommLine_Init(&line);
    assert(CommLine_Feed(&line, (uint8_t)'P') == COMM_LINE_NONE);
    assert(CommLine_Feed(&line, 0x00U) == COMM_LINE_NONE);
    assert(CommLine_Feed(&line, (uint8_t)'\n') == COMM_LINE_OVERFLOW);
    st = COMM_LINE_NONE;
    feed_str(&line, "PONG K230 8\n", &st);
    assert(st == COMM_LINE_READY);
    assert(strcmp(line.data, "PONG K230 8") == 0);

    /* MarkCorrupt discards partial line until newline */
    CommLine_Init(&line);
    assert(CommLine_Feed(&line, (uint8_t)'P') == COMM_LINE_NONE);
    CommLine_MarkCorrupt(&line);
    assert(CommLine_Feed(&line, (uint8_t)'X') == COMM_LINE_NONE);
    assert(CommLine_Feed(&line, (uint8_t)'\n') == COMM_LINE_OVERFLOW);
}

static void test_k230_parser(void)
{
    K230Msg m;

    m = Comm_ParseK230Line("PING K230 0");
    assert(m.kind == K230_MSG_PING && m.seq == 0U);

    m = Comm_ParseK230Line("PING K230 4294967295");
    assert(m.kind == K230_MSG_PING && m.seq == 4294967295UL);

    /* Overflow u32 rejected */
    m = Comm_ParseK230Line("PING K230 4294967296");
    assert(m.kind == K230_MSG_UNKNOWN);

    /* Trailing space or garbage rejected */
    m = Comm_ParseK230Line("PING K230 12 ");
    assert(m.kind == K230_MSG_UNKNOWN);
    m = Comm_ParseK230Line("PING K230 ");
    assert(m.kind == K230_MSG_UNKNOWN);
    m = Comm_ParseK230Line("PING K230 -1");
    assert(m.kind == K230_MSG_UNKNOWN);

    m = Comm_ParseK230Line("PONG K230 12345");
    assert(m.kind == K230_MSG_PONG && m.seq == 12345U);

    /* Valid @T frame from docs/通信协议.md */
    m = Comm_ParseK230Line("@T,42,90,90,320,240,5120,180,260,4800,150,300,4300*52");
    assert(m.kind == K230_MSG_AT_OK && m.seq == 42U);

    /* Valid empty @T frame (XOR = 0x55) + lowercase hex frame (seq=8, XOR = 0x5c) */
    m = Comm_ParseK230Line("@T,1,90,90,-1,-1,0,-1,-1,0,-1,-1,0*55");
    assert(m.kind == K230_MSG_AT_OK && m.seq == 1U);
    m = Comm_ParseK230Line("@T,8,90,90,-1,-1,0,-1,-1,0,-1,-1,0*5c");
    assert(m.kind == K230_MSG_AT_OK && m.seq == 8U);

    /* Bad checksum rejected */
    m = Comm_ParseK230Line("@T,42,90,90,320,240,5120,180,260,4800,150,300,4300*53");
    assert(m.kind == K230_MSG_AT_BAD);

    /* Missing checksum or trailing chars rejected */
    m = Comm_ParseK230Line("@T,42,90,90*5");
    assert(m.kind == K230_MSG_AT_BAD);
    m = Comm_ParseK230Line("@T,42,90,90*52X");
    assert(m.kind == K230_MSG_AT_BAD);
}

static void test_pc_commands_and_formatters(void)
{
    char buf[32];
    char tiny[6];
    CommFmt fmt;
    size_t n;

    assert(Comm_ParsePcCommand("HELP") == PC_CMD_HELP);
    assert(Comm_ParsePcCommand("PING") == PC_CMD_PING);
    assert(Comm_ParsePcCommand("STATUS") == PC_CMD_STATUS);
    assert(Comm_ParsePcCommand("SEND") == PC_CMD_SEND);
    assert(Comm_ParsePcCommand("AUTO ON") == PC_CMD_AUTO_ON);
    assert(Comm_ParsePcCommand("AUTO OFF") == PC_CMD_AUTO_OFF);
    assert(Comm_ParsePcCommand("RESET") == PC_CMD_RESET);
    assert(Comm_ParsePcCommand("ping") == PC_CMD_UNKNOWN);
    assert(Comm_ParsePcCommand("SEND ") == PC_CMD_UNKNOWN);

    n = Comm_FormatPingG3507(buf, sizeof(buf), 123U);
    assert(n == strlen("PING G3507 123\r\n"));
    assert(strcmp(buf, "PING G3507 123\r\n") == 0);

    n = Comm_FormatPongG3507(buf, sizeof(buf), 0U);
    assert(n == strlen("PONG G3507 0\r\n"));
    assert(strcmp(buf, "PONG G3507 0\r\n") == 0);

    /* Tiny buffer must never overflow and must stay NUL-terminated */
    memset(tiny, 0x5A, sizeof(tiny));
    CommFmt_Init(&fmt, tiny, 4U);
    CommFmt_Str(&fmt, "ABCDEF");
    assert(fmt.truncated == 1U);
    assert(fmt.len == 3U);
    assert(strcmp(tiny, "ABC") == 0);
    assert((unsigned char)tiny[4] == 0x5AU);
    assert((unsigned char)tiny[5] == 0x5AU);

    /* Sanitizer replaces control bytes and truncates with ... */
    CommFmt_Init(&fmt, buf, sizeof(buf));
    CommFmt_Sanitized(&fmt, "ab\x01""cd12345", 4U);
    assert(strcmp(buf, "ab?c...") == 0);
}

int main(void)
{
    test_line_accumulator();
    test_k230_parser();
    test_pc_commands_and_formatters();
    puts("PASS: g3507_k230_comm_test C protocol unit tests (all assertions passed)");
    return 0;
}
