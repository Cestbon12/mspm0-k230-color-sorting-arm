#ifndef VISION_TEST_FRAME_H
#define VISION_TEST_FRAME_H

#include <stdbool.h>
#include <stdint.h>

enum { VISION_TEST_WIDTH_MM = 110, VISION_TEST_HEIGHT_MM = 180 };

typedef struct {
    char color[6];
    uint16_t x_mm;
    uint16_t y_mm;
} VisionTestFrame;

typedef struct {
    char line[32];
    uint8_t length;
    bool discarding;
} VisionTestReceiver;

typedef enum {
    VISION_TEST_MORE,
    VISION_TEST_ACCEPTED,
    VISION_TEST_REJECTED
} VisionTestResult;

/* Outputs a new frame only after a complete, valid test line. */
VisionTestResult vision_test_feed(VisionTestReceiver *receiver, uint8_t byte,
                                  VisionTestFrame *out);

#endif
