#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "../firmware/g3507_bus_test/bus_protocol.h"

int main(void)
{
    uint8_t pkt6[6];
    uint8_t pkt7[7];
    uint8_t pkt10[10];
    BusRxParser parser;
    BusReply reply;
    BusCliCmd cli;
    BusLine line;
    char buf[24];
    size_t p;

    /* 1. Exact hardware-verified checksum vectors */
    assert(bus_build_read_cmd(1U, BUS_CMD_POS_READ, pkt6) == 6U);
    assert(pkt6[0] == 0x55U && pkt6[1] == 0x55U && pkt6[2] == 0x01U &&
           pkt6[3] == 0x03U && pkt6[4] == 0x1CU && pkt6[5] == 0xDFU);
    assert(bus_build_read_cmd(254U, BUS_CMD_POS_READ, pkt6) == 0U); /* No broadcast */
    assert(bus_build_read_cmd(4U, BUS_CMD_POS_READ, pkt6) == 0U);
    assert(bus_build_read_cmd(1U, 13U, pkt6) == 0U); /* No ID write */

    /* Nov 26 verified move vector: ID=2, pos=215, ms=1200 -> 55 55 02 07 01 D7 00 B0 04 6A */
    assert(bus_build_move_cmd(2U, 215U, 1200U, pkt10) == 10U);
    {
        const uint8_t exp[10] = {0x55U, 0x55U, 0x02U, 0x07U, 0x01U, 0xD7U, 0x00U, 0xB0U, 0x04U, 0x6AU};
        assert(memcmp(pkt10, exp, 10U) == 0);
    }
    assert(bus_build_move_cmd(1U, 79U, 1200U, pkt10) == 0U);
    assert(bus_build_move_cmd(1U, 451U, 1200U, pkt10) == 0U);
    assert(bus_build_move_cmd(3U, 220U, 599U, pkt10) == 0U);
    assert(bus_build_move_cmd(3U, 220U, 5001U, pkt10) == 0U);

    /* Dec 3 verified unload vector: ID=3 -> 55 55 03 04 1F 00 D9 */
    assert(bus_build_unload_cmd(3U, pkt7) == 7U);
    {
        const uint8_t exp[7] = {0x55U, 0x55U, 0x03U, 0x04U, 0x1FU, 0x00U, 0xD9U};
        assert(memcmp(pkt7, exp, 7U) == 0);
    }

    /* 2. Parser: noise + TX echo + bad checksum + wrong ID + valid negative signed16 pos */
    bus_parser_reset(&parser);
    {
        /* Noise + echo of ID1 READ_POS + bad checksum + valid ID1 pos=-49 (0xFFCF -> CF FF) */
        const uint8_t stream[] = {
            0xA5U, 0x55U, 0x00U,
            0x55U, 0x55U, 0x01U, 0x03U, 0x1CU, 0xDFU,             /* TX echo (ignored) */
            0x55U, 0x55U, 0x01U, 0x05U, 0x1CU, 0xCFU, 0xFFU, 0x00U, /* bad checksum */
            0x55U, 0x55U, 0x02U, 0x05U, 0x1CU, 0x8EU, 0x00U, 0x4EU, /* wrong ID */
            0x55U, 0x55U, 0x01U, 0x05U, 0x1CU, 0xCFU, 0xFFU, 0x0FU  /* valid ID1 pos=-49 (sum=496->0xF0, ~0xF0=0x0F) */
        };
        int got = 0;
        size_t i;
        for (i = 0U; i < sizeof(stream); ++i) {
            if (bus_parser_feed(&parser, stream[i], 1U, BUS_CMD_POS_READ, &reply)) {
                ++got;
            }
        }
        assert(got == 1);
        assert(parser.echo_frames == 1U);
        assert(parser.bad_checksums >= 1U);
        assert(reply.id == 1U && reply.cmd == BUS_CMD_POS_READ && reply.param_len == 2U);
        assert(bus_decode_i16_le(reply.params) == -49);
    }

    /* 2b. Verify real logged CMD 26 (TEMP) & CMD 27 (VIN) frames */
    bus_parser_reset(&parser);
    {
        /* Logged Dec 3 frame: 55 55 03 04 1A 2E B0 -> ID=3, CMD=26, temp=46C */
        const uint8_t temp_pkt[] = {0x55U, 0x55U, 0x03U, 0x04U, 0x1AU, 0x2EU, 0xB0U};
        /* VIN = 6731 mV (0x1A4B -> 4B 1A): sum=3+5+27+75+26=136 -> 255-136=119 (0x77) */
        const uint8_t vin_pkt[] = {0x55U, 0x55U, 0x03U, 0x05U, 0x1BU, 0x4BU, 0x1AU, 0x77U};
        int got = 0;
        size_t i;
        for (i = 0U; i < sizeof(temp_pkt); ++i) {
            if (bus_parser_feed(&parser, temp_pkt[i], 3U, BUS_CMD_TEMP_READ, &reply)) {
                ++got;
            }
        }
        assert(got == 1 && reply.param_len == 1U && reply.params[0] == 46U);
        got = 0;
        for (i = 0U; i < sizeof(vin_pkt); ++i) {
            if (bus_parser_feed(&parser, vin_pkt[i], 3U, BUS_CMD_VIN_READ, &reply)) {
                ++got;
            }
        }
        assert(got == 1 && reply.param_len == 2U && bus_decode_u16_le(reply.params) == 6731U);
    }

    /* 3. CLI parser & safety guards */
    assert(bus_parse_cli("PING", &cli) && cli.kind == BUS_CLI_PING);
    assert(bus_parse_cli("pincheck", &cli) && cli.kind == BUS_CLI_PINCHECK);
    assert(bus_parse_cli("BUSON", &cli) && cli.kind == BUS_CLI_BUSON);
    assert(bus_parse_cli("BUSOFF", &cli) && cli.kind == BUS_CLI_BUSOFF);
    assert(bus_parse_cli("READALL", &cli) && cli.kind == BUS_CLI_READALL);
    assert(bus_parse_cli("READ 3", &cli) && cli.kind == BUS_CLI_READ && cli.id == 3U);
    assert(bus_parse_cli("UNLOAD 3", &cli) && cli.kind == BUS_CLI_UNLOAD && cli.id == 3U);
    assert(bus_parse_cli("MOVE 3 240 1200", &cli) && cli.kind == BUS_CLI_MOVE &&
           cli.id == 3U && cli.pos == 240U && cli.duration_ms == 1200U);
    assert(!bus_parse_cli("READ 4", &cli));
    assert(!bus_parse_cli("MOVE 3 500 1200", &cli));
    assert(!bus_parse_cli("MOVE 3 240 200", &cli));
    assert(!bus_parse_cli("MOVE 3 240 1200 extra", &cli));

    /* 4. Line & formatting bounds */
    bus_line_reset(&line);
    for (p = 0U; p < BUS_LINE_CAP + 5U; ++p) {
        assert(bus_line_push(&line, 'X') == 0);
    }
    assert(bus_line_push(&line, '\n') == -1);
    p = bus_buf_i32(buf, sizeof(buf), 0U, -49);
    assert(strcmp(buf, "-49") == 0 && p == 3U);

    printf("ALL g3507_bus_test unit tests PASSED.\n");
    return 0;
}
