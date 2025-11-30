#include "robot.h"
#include "robot_task.h"

void RobotInit()
{
    __disable_irq();

    OSTaskInit();

    __enable_irq();
}