/* 注意该文件应只用于任务初始化,只能被robot.c包含*/ 
#pragma once

#include "cmsis_os.h"
#include "main.h"
#include "usart.h"
#include "comm.h"

osThreadId_t insTaskHandle;
osThreadId_t logTaskHandle;

void StartINSTask(void *argument);
void StartLOGTask(void *argument);

void OSTaskInit()
{
    const osThreadAttr_t insTask_attributes = {
        .name = "insTask",
        .stack_size = 128 * 4,
        .priority = (osPriority_t) osPriorityNormal,
    };
    insTaskHandle = osThreadNew(StartINSTask, NULL, &insTask_attributes);

    const osThreadAttr_t logTask_attributes = {
        .name = "logTask",
        .stack_size = 128 * 4,
        .priority = (osPriority_t) osPriorityLow,
    };
    logTaskHandle = osThreadNew(StartLOGTask, NULL, &logTask_attributes);
}

void StartINSTask(void *argument)
{
    Comm_Data_Test_st data = {125, 777, 12.34};
    int16_t raw_acc[3];
    int16_t raw_gyro[3];
    for(;;)
    {
        Mpu6050ReadRawAcc(raw_acc);
        Mpu6050ReadRawGyro(raw_gyro);
        MyPrintf("Acc:%d %d %d Gyro:%d %d %d\r\n", raw_acc[0], raw_acc[1], raw_acc[2],
            raw_gyro[0], raw_gyro[1], raw_gyro[2]);
        // SendFrame(COMM_CMD_TEST, (uint8_t*)&data, sizeof(Comm_Data_Test_st));
        osDelay(1000);
        HAL_GPIO_TogglePin(LED4_GPIO_Port, LED4_Pin);
    }
}

void StartLOGTask(void *argument)
{
    for(;;)
    {
        // MyPrintf("123456789A123456789B123456789C123456789D123456789E123456789F123456789G123456789H123\r\n");
        // MyPrintf("123456789A");
        // MyPrintf("123456789B");
        // MyPrintf("123456789C");
        // MyPrintf("123456789D");
        // MyPrintf("123456789E");
        // MyPrintf("123456789F");
        // MyPrintf("123456789G");
        // MyPrintf("123456789H");
        // MyPrintf("123456789I\r\n");
        osDelay(pdMS_TO_TICKS(1));
    }
}