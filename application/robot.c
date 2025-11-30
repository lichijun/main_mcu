#include "robot.h"
#include "robot_task.h"
#include "bsp_init.h"

void RobotInit()
{
    __disable_irq();

    BSPInit();

    OSTaskInit();

    __enable_irq();
}