#include "vision_test_frame.h"

#include <stdio.h>

#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif

int main(void)
{
#ifdef _WIN32
    if (_setmode(_fileno(stdin), _O_BINARY) < 0) return 1;
#endif
    VisionTestReceiver receiver = {.line = "", .length = 0, .discarding = false};
    VisionTestFrame frame;
    int byte;
    while ((byte = getchar()) != EOF) {
        VisionTestResult result = vision_test_feed(&receiver, (uint8_t)byte, &frame);
        if (result == VISION_TEST_ACCEPTED) {
            printf("OK %s X=%u Y=%u MM\n", frame.color,
                   (unsigned)frame.x_mm, (unsigned)frame.y_mm);
        } else if (result == VISION_TEST_REJECTED) {
            puts("REJECTED");
        }
    }
    return ferror(stdin) ? 1 : 0;
}
