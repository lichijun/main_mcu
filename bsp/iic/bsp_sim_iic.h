#pragma once
#include "main.h"

/* 模拟i2c handle */
typedef struct
{
    GPIO_TypeDef  *GPIOx_SCL;
    uint32_t GPIO_Pin_SCL;
    GPIO_TypeDef  *GPIOx_SDA;
    uint32_t GPIO_Pin_SDA;
} Sim_IIC_Handle_s;

uint8_t Sim_I2C_Mem_Write(Sim_IIC_Handle_s handle, uint8_t dev_addr, uint8_t reg_addr, uint8_t len, const uint8_t *data);
uint8_t Sim_I2C_Mem_Read(Sim_IIC_Handle_s handle, uint8_t dev_addr, uint8_t reg_addr, uint8_t len, uint8_t *data);