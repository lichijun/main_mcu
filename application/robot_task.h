/* 注意该文件应只用于任务初始化,只能被robot.c包含*/ 
#pragma once

#include "cmsis_os.h"
#include "main.h"
#include "usart.h"
#include "comm.h"
#include "bsp_dwt.h"
#include "mpu6050.h"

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
    Comm_Data_Imu_st imu_data = {0};
    static uint64_t ins_start;
    static uint64_t ins_dt;
    for(;;)
    {
        ins_start = DWT_GetTimeline_us();
        Mpu6050ReadAcc(&imu_data.fAccX);
        Mpu6050ReadGyro(&imu_data.fGyroX);
        SendFrame(COMM_CMD_IMU, (uint8_t*)&imu_data, sizeof(Comm_Data_Imu_st));
        MyPrintf("Acc:%d %d %d Gyro:%d %d %d\r\n", (int)(imu_data.fAccX*1000), (int)(imu_data.fAccY*1000), (int)(imu_data.fAccZ*1000),
            (int)(imu_data.fGyroX*1000), (int)(imu_data.fGyroY*1000), (int)(imu_data.fGyroZ*1000));
        ins_dt = DWT_GetTimeline_us() - ins_start;
        MyPrintf("INSTask_dt=%d\r\n", (int32_t)ins_dt);
        if (ins_dt > 2000)
        {
            MyPrintf("[freeRTOS] INS Task is being DELAY! dt = [%d]\r\n", (int32_t)ins_dt);
            while(1);
        }
        osDelay(pdMS_TO_TICKS(3));
        HAL_GPIO_TogglePin(LED4_GPIO_Port, LED4_Pin);
    }
}

void StartLOGTask(void *argument)
{
    for(;;)
    {
        osDelay(pdMS_TO_TICKS(1));
    }
}