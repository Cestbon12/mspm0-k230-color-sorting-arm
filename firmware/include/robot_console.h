#ifndef ROBOT_CONSOLE_H
#define ROBOT_CONSOLE_H
#include "robot_workflow.h"
typedef void (*RobotOutput)(void *context, const char *text);
#define ROBOT_VISION_EMPTY_FRAMES 2U
#define ROBOT_VISION_STABLE_FRAMES 3U
typedef struct {
    uint32_t seen_ok, seen_bad, last_ms;
    uint16_t seq;
    uint8_t have_seq, empty_frames, stable_frames;
    RobotColor color;
} RobotVisionGate;
typedef struct {
    RobotWorkflow flow;
    RobotVisionGate vision;
    RobotOutput output;
    void *output_context;
} RobotConsole;
void RobotConsole_Init(RobotConsole *c, RobotOutput output, void *context);
void RobotConsole_Poll(RobotConsole *c, uint32_t now);
RobotColor RobotConsole_VisionTarget(const RobotConsole *c, uint32_t now);
/* Return 1 if command belongs to this console, including rejected commands. */
int RobotConsole_Command(RobotConsole *c, const char *line, uint32_t now);
int RobotConsole_IsCommand(const char *line);
void RobotConsole_Status(RobotConsole *c);
void RobotConsole_Help(RobotConsole *c);
#endif
