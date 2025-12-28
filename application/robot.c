#include "robot.h"
#include "robot_task.h"
#include "bsp_init.h"
#include "mpu6050.h"

void RobotInit()
{
    __disable_irq();

    BSPInit();
    Sim_IIC_Handle_s sim_handle = {
        .GPIO_Pin_SDA = GPIO_PIN_11,
        .GPIOx_SDA = GPIOA,
        .GPIO_Pin_SCL = GPIO_PIN_12,
        .GPIOx_SCL = GPIOA
    };
    Mpu6050_Init_Config_s mpu6050_conf = {
        .gpio_conf_sda = {
            .exti_mode = GPIO_EXTI_MODE_NONE,
            .GPIO_Pin = GPIO_PIN_11,
            .GPIOx = GPIOA,
            .gpio_model_callback = NULL,
        },
        .gpio_conf_scl = {
            .exti_mode = GPIO_EXTI_MODE_NONE,
            .GPIO_Pin = GPIO_PIN_12,
            .GPIOx = GPIOA,
            .gpio_model_callback = NULL,
        },
        .iic_config = {
            .sim_handle = sim_handle,
            .dev_address = MPU6050_ADDR,
            .work_mode = IIC_SIM_MODE,
        },
    };
    Mpu6050Instance *mpu6050 = Mpu6050Init(&mpu6050_conf);
    Mpu6050StaticCalibrate(100);

    OSTaskInit();

    __enable_irq();
}