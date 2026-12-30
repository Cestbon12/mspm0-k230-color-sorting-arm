#include "board.h"
#include "k230_protocol.h"
#include "robot_stm32.h"

int main(void)
{
    K230_Init();
    Board_Init();
    Stm32Console_Init();
    for (;;) {
        Stm32Console_Poll();
    }
}
