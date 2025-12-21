#include "bsp_sim_iic.h"
#include "bsp_dwt.h"

/************************** 模拟IIC操作宏 **************************/
/**
 * @brief  GPIO引脚输出置位（替代原PAout(n)）
 * @param  GPIOx: GPIO端口（如GPIOA/GPIOB）
 * @param  PIN:   引脚号（如GPIO_PIN_12/GPIO_PIN_11）
 */
#define IIC_PIN_OUT_SET(GPIOx, PIN)  HAL_GPIO_WritePin(GPIOx, PIN, GPIO_PIN_SET)

/**
 * @brief  GPIO引脚输出复位（低电平）
 * @param  GPIOx: GPIO端口
 * @param  PIN:   引脚号
 */
#define IIC_PIN_OUT_RESET(GPIOx, PIN) HAL_GPIO_WritePin(GPIOx, PIN, GPIO_PIN_RESET)

/**
 * @brief  GPIO引脚输入读取（替代原PAin(n)）
 * @param  GPIOx: GPIO端口
 * @param  PIN:   引脚号
 * @return 引脚电平（1=高/GPIO_PIN_SET，0=低/GPIO_PIN_RESET）
 */
#define IIC_PIN_IN_READ(GPIOx, PIN)   HAL_GPIO_ReadPin(GPIOx, PIN)

/**
 * @brief  IIC SCL/SDA引脚方向切换-输出模式（推挽输出，50MHz）
 * @param  GPIOx: GPIO端口
 * @param  PIN:   引脚号
 */
#define IIC_PIN_OUT_MODE(GPIOx, PIN)  do{ \
    GPIO_InitTypeDef GPIO_InitStruct = {0}; \
    HAL_GPIO_DeInit(GPIOx, PIN); \
    GPIO_InitStruct.Pin = PIN; \
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;  \
    GPIO_InitStruct.Pull = GPIO_NOPULL;          \
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;\
    HAL_GPIO_Init(GPIOx, &GPIO_InitStruct); \
}while(0)

/**
 * @brief  IIC SDA引脚方向切换-输入模式（浮空输入）
 * @param  GPIOx: GPIO端口
 * @param  PIN:   引脚号
 */
#define IIC_PIN_IN_MODE(GPIOx, PIN)   do{ \
    GPIO_InitTypeDef __gpio_init = {0}; \
    HAL_GPIO_DeInit(GPIOx, PIN); \
    __gpio_init.Pin = PIN; \
    __gpio_init.Mode = GPIO_MODE_INPUT;     \
    __gpio_init.Pull = GPIO_NOPULL;         \
    HAL_GPIO_Init(GPIOx, &__gpio_init); \
}while(0)

#define IIC_SCL_SET(handle) \
    IIC_PIN_OUT_SET(handle.GPIOx_SCL, handle.GPIO_Pin_SCL)  // SCL置高
#define IIC_SCL_RESET(handle) \
    IIC_PIN_OUT_RESET(handle.GPIOx_SCL, handle.GPIO_Pin_SCL)// SCL置低
#define IIC_SDA_SET(handle) \
    IIC_PIN_OUT_SET(handle.GPIOx_SDA, handle.GPIO_Pin_SDA)  // SDA置高
#define IIC_SDA_RESET(handle) \
    IIC_PIN_OUT_RESET(handle.GPIOx_SDA, handle.GPIO_Pin_SDA)// SDA置低
#define READ_SDA(handle) \
    IIC_PIN_IN_READ(handle.GPIOx_SDA, handle.GPIO_Pin_SDA)  // 读取SDA
#define IIC_SDA_IN(handle) \
    IIC_PIN_IN_MODE(handle.GPIOx_SDA, handle.GPIO_Pin_SDA) // SDA设为输入
#define IIC_SDA_OUT(handle) \
    IIC_PIN_OUT_MODE(handle.GPIOx_SDA, handle.GPIO_Pin_SDA)// SDA设为输出
#define IIC_SCL_INIT(handle) \
    IIC_PIN_OUT_MODE(handle.GPIOx_SCL, handle.GPIO_Pin_SCL)// SCL初始化为输出

 /************************** 模拟IIC操作函数 **************************/
static int IIC_Start(Sim_IIC_Handle_s handle)
{
    IIC_SCL_INIT(handle);
	IIC_SDA_OUT(handle);
    IIC_SDA_SET(handle);
	if(!READ_SDA(handle))return 0;	
	IIC_SCL_SET(handle);
	DWT_Delay(0.000001);
 	IIC_SDA_RESET(handle);//START:when CLK is high,DATA change form high to low 
	if(READ_SDA(handle))return 0;
	DWT_Delay(0.000001);
	IIC_SCL_RESET(handle);//钳住I2C总线，准备发送或接收数据 
	return 1;
}
	  
static void IIC_Stop(Sim_IIC_Handle_s handle)
{
    IIC_SDA_OUT(handle);  // SDA设置为输出
    IIC_SCL_RESET(handle); // 拉低SCL
    IIC_SDA_RESET(handle); // 拉低SDA
    DWT_Delay(0.000001);
    IIC_SCL_SET(handle);  // 拉高SCL
    IIC_SDA_SET(handle);  // 拉高SDA，产生停止信号
    DWT_Delay(0.000001);						   	
}

static int IIC_Wait_Ack(Sim_IIC_Handle_s handle)
{
    uint8_t ucErrTime = 0;
    IIC_SDA_IN(handle);      // SDA设置为输入  
    IIC_SDA_SET(handle);     // 释放SDA线
    DWT_Delay(0.000001);	   
    IIC_SCL_SET(handle);     // 拉高SCL
    DWT_Delay(0.000001);	 
    while(READ_SDA(handle))  // 等待SDA拉低
    {
        ucErrTime++;
        if(ucErrTime > 50)  // 超时未收到应答
        {
            IIC_Stop(handle);
            return 0;
        }
        DWT_Delay(0.000001);
    }
    IIC_SCL_RESET(handle);   // 拉低SCL，结束应答检测
    return 1;  
} 

static void IIC_Ack(Sim_IIC_Handle_s handle)
{
    IIC_SCL_RESET(handle);   // 拉低SCL
    IIC_SDA_OUT(handle);     // SDA设置为输出
    IIC_SDA_RESET(handle);   // 拉低SDA表示应答
    DWT_Delay(0.000001);
    IIC_SCL_SET(handle);     // 拉高SCL，让从机读取应答
    DWT_Delay(0.000001);
    IIC_SCL_RESET(handle);   // 拉低SCL
}
	
static void IIC_NAck(Sim_IIC_Handle_s handle)
{
    IIC_SCL_RESET(handle);   // 拉低SCL
    IIC_SDA_OUT(handle);     // SDA设置为输出
    IIC_SDA_SET(handle);     // 拉高SDA表示非应答
    DWT_Delay(0.000001);
    IIC_SCL_SET(handle);     // 拉高SCL，让从机读取非应答
    DWT_Delay(0.000001);
    IIC_SCL_RESET(handle);   // 拉低SCL
}

static void IIC_Send_Byte(Sim_IIC_Handle_s handle, uint8_t txd)
{                        
    uint8_t t;   
    IIC_SDA_OUT(handle);  // SDA设置为输出	    
    IIC_SCL_RESET(handle); // 拉低时钟开始数据传输
    for(t = 0; t < 8; t++)
    {              
        // 输出当前最高位
        if(txd & 0x80)
            IIC_SDA_SET(handle);
        else
            IIC_SDA_RESET(handle);
        txd <<= 1; 	  
        DWT_Delay(0.000001);   
        IIC_SCL_SET(handle);  // 拉高SCL，从机读取数据
        DWT_Delay(0.000001); 
        IIC_SCL_RESET(handle); // 拉低SCL，准备下一位数据
        DWT_Delay(0.000001);
    }	 
} 	 
  
static uint8_t IIC_Read_Byte(Sim_IIC_Handle_s handle, unsigned char ack)
{
    unsigned char i, receive = 0;
    IIC_SDA_IN(handle);  // SDA设置为输入
    for(i = 0; i < 8; i++)
    {
        IIC_SCL_RESET(handle); 
        DWT_Delay(0.000002);
        IIC_SCL_SET(handle);   // 拉高SCL，从机输出数据
        receive <<= 1;         // 左移接收数据
        if(READ_SDA(handle))   // 读取SDA电平
            receive++;   
        DWT_Delay(0.000002); 
    }					 
    if(ack)
        IIC_Ack(handle);  // 发送ACK
    else
        IIC_NAck(handle); // 发送NACK
    return receive;
}

uint8_t Sim_I2C_Mem_Write(Sim_IIC_Handle_s handle, uint8_t dev_addr, uint8_t reg_addr, uint8_t len, const uint8_t *data)
{
	int i;
    if (!IIC_Start(handle))
        return 1;
    IIC_Send_Byte(handle, dev_addr);
    if (!IIC_Wait_Ack(handle)) {
        IIC_Stop(handle);
        return 1;
    }
    IIC_Send_Byte(handle, reg_addr);
    IIC_Wait_Ack(handle);
    for (i = 0; i < len; i++) {
        IIC_Send_Byte(handle, data[i]);
        if (!IIC_Wait_Ack(handle)) {
            IIC_Stop(handle);
            return 0;
        }
    }
    IIC_Stop(handle);
    return 0;
}

uint8_t Sim_I2C_Mem_Read(Sim_IIC_Handle_s handle, uint8_t dev_addr, uint8_t reg_addr, uint8_t len, uint8_t *data)
{
    if (!IIC_Start(handle))
        return 1;
    IIC_Send_Byte(handle, dev_addr);
    if (!IIC_Wait_Ack(handle)) {
        IIC_Stop(handle);
        return 1;
    }
    IIC_Send_Byte(handle, reg_addr);
    IIC_Wait_Ack(handle);
    IIC_Start(handle);
    IIC_Send_Byte(handle, dev_addr + 1);
    IIC_Wait_Ack(handle);
    while (len) {
        if (len == 1)
            *data = IIC_Read_Byte(handle, 0);
        else
            *data = IIC_Read_Byte(handle, 1);
        data++;
        len--;
    }
    IIC_Stop(handle);
    return 0;
}