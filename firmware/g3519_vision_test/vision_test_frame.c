#include "vision_test_frame.h"

#include <stddef.h>
#include <string.h>

static int hex_value(char byte)
{
    if (byte >= '0' && byte <= '9') return byte - '0';
    if (byte >= 'A' && byte <= 'F') return byte - 'A' + 10;
    return -1;
}

static bool read_mm(const char *start, const char *end, unsigned limit,
                    uint16_t *value)
{
    if (end - start < 1 || end - start > 3) return false;

    unsigned parsed = 0;
    for (const char *p = start; p < end; ++p) {
        if (*p < '0' || *p > '9') return false;
        parsed = parsed * 10u + (unsigned)(*p - '0');
    }
    if (parsed > limit) return false;

    *value = (uint16_t)parsed;
    return true;
}

static bool parse_line(const char *line, size_t length, VisionTestFrame *out)
{
    const char prefix[] = "TEST,";
    if (length < sizeof prefix + 7 || memcmp(line, prefix, sizeof prefix - 1))
        return false;

    const char *checksum_at = line + length - 3;
    if (*checksum_at != '*') return false;
    int checksum_hi = hex_value(checksum_at[1]);
    int checksum_lo = hex_value(checksum_at[2]);
    if (checksum_hi < 0 || checksum_lo < 0) return false;

    uint8_t checksum = 0;
    for (const char *p = line; p < checksum_at; ++p) checksum ^= (uint8_t)*p;
    if (checksum != (unsigned)(checksum_hi * 16 + checksum_lo)) return false;

    const char *color = line + sizeof prefix - 1;
    const char *color_end = memchr(color, ',', (size_t)(checksum_at - color));
    if (!color_end) return false;
    size_t color_size = (size_t)(color_end - color);
    if (!((color_size == 3 && !memcmp(color, "RED", 3)) ||
          (color_size == 5 && !memcmp(color, "GREEN", 5)) ||
          (color_size == 4 && !memcmp(color, "BLUE", 4)))) return false;

    const char *x_start = color_end + 1;
    const char *x_end = memchr(x_start, ',', (size_t)(checksum_at - x_start));
    VisionTestFrame candidate = {.color = "", .x_mm = 0, .y_mm = 0};
    if (!x_end ||
        !read_mm(x_start, x_end, VISION_TEST_WIDTH_MM, &candidate.x_mm) ||
        !read_mm(x_end + 1, checksum_at, VISION_TEST_HEIGHT_MM, &candidate.y_mm))
        return false;

    memcpy(candidate.color, color, color_size);
    *out = candidate;
    return true;
}

VisionTestResult vision_test_feed(VisionTestReceiver *receiver, uint8_t byte,
                                  VisionTestFrame *out)
{
    if (byte == '\n') {
        size_t length = receiver->length;
        if (length && receiver->line[length - 1] == '\r') --length;

        VisionTestResult result = VISION_TEST_MORE;
        if (receiver->discarding) result = VISION_TEST_REJECTED;
        else if (length) result = parse_line(receiver->line, length, out)
            ? VISION_TEST_ACCEPTED : VISION_TEST_REJECTED;

        receiver->length = 0;
        receiver->discarding = false;
        return result;
    }

    if (!receiver->discarding) {
        if (receiver->length >= sizeof receiver->line ||
            (byte < 32u && byte != '\r') || byte > 126u) {
            receiver->discarding = true;
        } else {
            receiver->line[receiver->length++] = (char)byte;
        }
    }
    return VISION_TEST_MORE;
}
