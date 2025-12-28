#pragma once

#include "bsp_iic.h"
#include "bsp_gpio.h"
#include "stdint.h"

#define	MPU6050_ADDR 0x68
#define MPU6050_ACC_FSR 2
#define MPU6050_GYRO_FSR 2000
#define GRAVITY_ACCELERATION 9.8f
#define ACC_CONVERT_FACTOR (GRAVITY_ACCELERATION / ((1 << 15) / MPU6050_ACC_FSR))
#define GYRO_CONVERT_FACTOR ((float)MPU6050_GYRO_FSR / (1 << 15))
// #define PI 3.1415926535f
// #define GYRO_CONVERT_FACTOR ((float)MPU6050_GYRO_FSR / (1 << 15) * PI / 180.0f)

typedef struct
{
    IICInstance *iic;
    GPIOInstance *gpio_scl;
    GPIOInstance *gpio_sda;
    uint8_t iic_buffer[8];
    float accBias[3];
    float gyroBias[3];
} Mpu6050Instance;

typedef struct
{
    IIC_Init_Config_s iic_config;
    GPIO_Init_Config_s gpio_conf_scl;
    GPIO_Init_Config_s gpio_conf_sda;
} Mpu6050_Init_Config_s;

Mpu6050Instance *Mpu6050Init(Mpu6050_Init_Config_s *config);
void Mpu6050ReadRawAcc(int16_t *accData);
void Mpu6050ReadRawGyro(int16_t *accData);
void Mpu6050ReadAcc(float *accData);
void Mpu6050ReadGyro(float *accData);

/**
 * @brief 静态校准（IMU Z 轴向上，设备静止）
 *
 * @param samples 采样次数（建议 >= 100）
 */
void Mpu6050StaticCalibrate(uint16_t samples);