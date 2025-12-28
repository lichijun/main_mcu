#include "mpu6050.h"
#include "bsp_dwt.h"
#include "usart.h"

//sensor selection
#define INV_X_GYRO      (0x40)
#define INV_Y_GYRO      (0x20)
#define INV_Z_GYRO      (0x10)
#define INV_XYZ_GYRO    (INV_X_GYRO | INV_Y_GYRO | INV_Z_GYRO)
#define INV_XYZ_ACCEL   (0x08)
#define INV_XYZ_COMPASS (0x01)
//standby control
#define BIT_STBY_XA         (0x20)
#define BIT_STBY_YA         (0x10)
#define BIT_STBY_ZA         (0x08)
#define BIT_STBY_XG         (0x04)
#define BIT_STBY_YG         (0x02)
#define BIT_STBY_ZG         (0x01)
#define BIT_STBY_XYZA       (BIT_STBY_XA | BIT_STBY_YA | BIT_STBY_ZA)
#define BIT_STBY_XYZG       (BIT_STBY_XG | BIT_STBY_YG | BIT_STBY_ZG)
#define BIT_SLEEP           (0x40)

/* Hardware registers needed by driver. */
struct reg_s {
    unsigned char who_am_i;
    unsigned char rate_div;
    unsigned char lpf;
    unsigned char prod_id;
    unsigned char user_ctrl;
    unsigned char fifo_en;
    unsigned char gyro_cfg;
    unsigned char accel_cfg;
    unsigned char accel_cfg2;
    unsigned char lp_accel_odr;
    unsigned char motion_thr;
    unsigned char motion_dur;
    unsigned char fifo_count_h;
    unsigned char fifo_r_w;
    unsigned char raw_gyro;
    unsigned char raw_accel;
    unsigned char temp;
    unsigned char int_enable;
    unsigned char dmp_int_status;
    unsigned char int_status;
    unsigned char accel_intel;
    unsigned char pwr_mgmt_1;
    unsigned char pwr_mgmt_2;
    unsigned char int_pin_cfg;
    unsigned char mem_r_w;
    unsigned char accel_offs;
    unsigned char i2c_mst;
    unsigned char bank_sel;
    unsigned char mem_start_addr;
    unsigned char prgm_start_h;
};

//陀螺仪量程
enum gyro_fsr_e {
    INV_FSR_250DPS = 0,
    INV_FSR_500DPS,
    INV_FSR_1000DPS,
    INV_FSR_2000DPS,
    NUM_GYRO_FSR
};

//加速度量程
enum accel_fsr_e {
    INV_FSR_2G = 0,
    INV_FSR_4G,
    INV_FSR_8G,
    INV_FSR_16G,
    NUM_ACCEL_FSR
};

//滤波带宽
enum lpf_e {
    INV_FILTER_256HZ_NOLPF2 = 0, //gyro:256Hz acc:260Hz 
    INV_FILTER_188HZ,            //gyro:188Hz acc:184Hz 
    INV_FILTER_98HZ,             //gyro:98Hz acc:94Hz 
    INV_FILTER_42HZ,             //gyro:42Hz acc:44Hz 
    INV_FILTER_20HZ,             //gyro:20Hz acc:21Hz 
    INV_FILTER_10HZ,             //gyro:10Hz acc:10Hz 
    INV_FILTER_5HZ,              //gyro:5Hz acc:5Hz 
    NUM_FILTER
};

//时钟源
enum clock_sel_e {
    INV_CLK_INTERNAL = 0,
    INV_CLK_PLL,
    NUM_CLK
};

const struct reg_s reg = {
    .who_am_i       = 0x75,
    .rate_div       = 0x19,
    .lpf            = 0x1A,
    .prod_id        = 0x0C,
    .user_ctrl      = 0x6A,
    .fifo_en        = 0x23,
    .gyro_cfg       = 0x1B,
    .accel_cfg      = 0x1C,
    .motion_thr     = 0x1F,
    .motion_dur     = 0x20,
    .fifo_count_h   = 0x72,
    .fifo_r_w       = 0x74,
    .raw_gyro       = 0x43,
    .raw_accel      = 0x3B,
    .temp           = 0x41,
    .int_enable     = 0x38,
    .dmp_int_status = 0x39,
    .int_status     = 0x3A,
    .pwr_mgmt_1     = 0x6B,
    .pwr_mgmt_2     = 0x6C,
    .int_pin_cfg    = 0x37,
    .mem_r_w        = 0x6F,
    .accel_offs     = 0x06,
    .i2c_mst        = 0x24,
    .bank_sel       = 0x6D,
    .mem_start_addr = 0x6E,
    .prgm_start_h   = 0x70
};

static Mpu6050Instance *MPU6050_instance = NULL;

int mpu_set_lpf(Mpu6050Instance *instance, unsigned short lpf);
int mpu_set_gyro_fsr(Mpu6050Instance *instance, unsigned short fsr);
int mpu_set_accel_fsr(Mpu6050Instance *instance, unsigned char fsr);
int mpu_set_sample_rate(Mpu6050Instance *instance, unsigned short rate);
int mpu_set_sensors(Mpu6050Instance *instance, unsigned char sensors);

Mpu6050Instance *Mpu6050Init(Mpu6050_Init_Config_s *config)
{
    Mpu6050Instance *instance = (Mpu6050Instance *)malloc(sizeof(Mpu6050Instance));
    /* 初始化偏置为 0 */
    instance->accBias[0] = instance->accBias[1] = instance->accBias[2] = 0.0f;
    instance->gyroBias[0] = instance->gyroBias[1] = instance->gyroBias[2] = 0.0f;
    instance->gpio_scl = GPIORegister(&config->gpio_conf_scl);
    instance->gpio_sda = GPIORegister(&config->gpio_conf_sda);
    instance->iic = IICRegister(&config->iic_config);

    //配置MPU6050寄存器 
    uint8_t data;
    //复位
    data = 0x80;
    IICAccessMem(instance->iic, reg.pwr_mgmt_1, &data, 1, SIM_IIC_WRITE_MEM, 1);
    DWT_Delay(0.1);
    //解除休眠状态
    data = 0x00;
    IICAccessMem(instance->iic, reg.pwr_mgmt_1, &data, 1, SIM_IIC_WRITE_MEM, 1);
    //设置参数
    mpu_set_gyro_fsr(instance, MPU6050_GYRO_FSR);
    mpu_set_accel_fsr(instance, MPU6050_ACC_FSR);
    mpu_set_lpf(instance, 42);
    mpu_set_sample_rate(instance, 100);
    //INT引脚低电平有效
    data = 0x80;
    IICAccessMem(instance->iic, reg.int_pin_cfg, &data, 1, SIM_IIC_WRITE_MEM, 1);
	//启用传感器
	mpu_set_sensors(instance, INV_XYZ_GYRO | INV_XYZ_ACCEL);

    //test who am i
    printf("try to read imu who am i\r\n");
    unsigned char Re = 0;
    IICAccessMem(instance->iic, reg.who_am_i, &Re, 1, SIM_IIC_READ_MEM, 1);
    if (Re != 0x68)
        printf("read failed\r\n");
    else 
        printf("MPU6050 ID = %d\r\n",Re);

    MPU6050_instance = instance;
    return instance;
}

/**
 * @brief 读取原始加速度数据
 * 
 * @param accData 
 */
void Mpu6050ReadRawAcc(int16_t *accData)
{
    uint8_t buf[6];
    IICAccessMem(MPU6050_instance->iic, reg.raw_accel, &buf, sizeof(buf), SIM_IIC_READ_MEM, 1);
    accData[0] = (buf[0] << 8) | buf[1];
    accData[1] = (buf[2] << 8) | buf[3];
    accData[2] = (buf[4] << 8) | buf[5];
}

/**
 * @brief 读取原始角加速度数据
 * 
 * @param gyroData 
 */
void Mpu6050ReadRawGyro(int16_t *gyroData)
{
    uint8_t buf[6];
    IICAccessMem(MPU6050_instance->iic, reg.raw_gyro, &buf, sizeof(buf), SIM_IIC_READ_MEM, 1);
    gyroData[0] = (buf[0] << 8) | buf[1];
    gyroData[1] = (buf[2] << 8) | buf[3];
    gyroData[2] = (buf[4] << 8) | buf[5];
}

/**
 * @brief 读取加速度数据
 * 
 * @param accData 
 */
void Mpu6050ReadAcc(float *accData)
{
    int16_t rawData[3];
    Mpu6050ReadRawAcc(rawData);
    accData[0] = rawData[0] * ACC_CONVERT_FACTOR;
    accData[1] = rawData[1] * ACC_CONVERT_FACTOR;
    accData[2] = rawData[2] * ACC_CONVERT_FACTOR;
    accData[0] -= MPU6050_instance->accBias[0];
    accData[1] -= MPU6050_instance->accBias[1];
    accData[2] -= MPU6050_instance->accBias[2];
}

/**
 * @brief 读取角加速度数据
 * 
 * @param gyroData 
 */
void Mpu6050ReadGyro(float *gyroData)
{
    int16_t rawData[3];
    Mpu6050ReadRawGyro(rawData);
    gyroData[0] = rawData[0] * GYRO_CONVERT_FACTOR;
    gyroData[1] = rawData[1] * GYRO_CONVERT_FACTOR;
    gyroData[2] = rawData[2] * GYRO_CONVERT_FACTOR;
    gyroData[0] -= MPU6050_instance->gyroBias[0];
    gyroData[1] -= MPU6050_instance->gyroBias[1];
    gyroData[2] -= MPU6050_instance->gyroBias[2];
}

/*

/**
 *  @brief      Set digital low pass filter.
 *  The following LPF settings are supported: 188, 98, 42, 20, 10, 5.
 *  @param[in]  lpf Desired LPF setting.
 *  @return     0 if successful.
 */
int mpu_set_lpf(Mpu6050Instance *instance, unsigned short lpf)
{
    unsigned char data;

    if (lpf >= 188)
        data = INV_FILTER_188HZ;
    else if (lpf >= 98)
        data = INV_FILTER_98HZ;
    else if (lpf >= 42)
        data = INV_FILTER_42HZ;
    else if (lpf >= 20)
        data = INV_FILTER_20HZ;
    else if (lpf >= 10)
        data = INV_FILTER_10HZ;
    else
        data = INV_FILTER_5HZ;

    IICAccessMem(instance->iic, reg.lpf, &data, 1, SIM_IIC_WRITE_MEM, 1);
    return 0;
}

/**
 *  @brief      Set the gyro full-scale range.
 *  @param[in]  fsr Desired full-scale range.
 *  @return     0 if successful.
 */
int mpu_set_gyro_fsr(Mpu6050Instance *instance, unsigned short fsr)
{
    unsigned char data;

    switch (fsr) {
    case 250:
        data = INV_FSR_250DPS << 3;
        break;
    case 500:
        data = INV_FSR_500DPS << 3;
        break;
    case 1000:
        data = INV_FSR_1000DPS << 3;
        break;
    case 2000:
        data = INV_FSR_2000DPS << 3;
        break;
    default:
        return -1;
    }

    IICAccessMem(instance->iic, reg.gyro_cfg, &data, 1, SIM_IIC_WRITE_MEM, 1);
    return 0;
}

/**
 *  @brief      Set the accel full-scale range.
 *  @param[in]  fsr Desired full-scale range.
 *  @return     0 if successful.
 */
int mpu_set_accel_fsr(Mpu6050Instance *instance, unsigned char fsr)
{
    unsigned char data;

    switch (fsr) {
    case 2:
        data = INV_FSR_2G << 3;
        break;
    case 4:
        data = INV_FSR_4G << 3;
        break;
    case 8:
        data = INV_FSR_8G << 3;
        break;
    case 16:
        data = INV_FSR_16G << 3;
        break;
    default:
        return -1;
    }

    IICAccessMem(instance->iic, reg.accel_cfg, &data, 1, SIM_IIC_WRITE_MEM, 1);
    return 0;
}

/**
 *  @brief      Set sampling rate.
 *  Sampling rate must be between 4Hz and 1kHz.
 *  @param[in]  rate    Desired sampling rate (Hz).
 *  @return     0 if successful.
 */
int mpu_set_sample_rate(Mpu6050Instance *instance, unsigned short rate)
{
    unsigned char data;

    if (rate < 4)
        rate = 4;
    else if (rate > 1000)
        rate = 1000;
    data = 1000 / rate - 1;
    IICAccessMem(instance->iic, reg.rate_div, &data, 1, SIM_IIC_WRITE_MEM, 1);
    return 0;
}

/**
 *  @brief      Turn specific sensors on/off.
 *  @e sensors can contain a combination of the following flags:
 *  \n INV_X_GYRO, INV_Y_GYRO, INV_Z_GYRO
 *  \n INV_XYZ_GYRO
 *  \n INV_XYZ_ACCEL
 *  \n INV_XYZ_COMPASS
 *  @param[in]  sensors    Mask of sensors to wake.
 *  @return     0 if successful.
 */
int mpu_set_sensors(Mpu6050Instance *instance, unsigned char sensors)
{
    unsigned char data;

    if (sensors & INV_XYZ_GYRO)
        data = INV_CLK_PLL;
    else if (sensors)
        data = 0;
    else
        data = BIT_SLEEP;
    IICAccessMem(instance->iic, reg.pwr_mgmt_1, &data, 1, SIM_IIC_WRITE_MEM, 1);
    data = 0;
    if (!(sensors & INV_X_GYRO))
        data |= BIT_STBY_XG;
    if (!(sensors & INV_Y_GYRO))
        data |= BIT_STBY_YG;
    if (!(sensors & INV_Z_GYRO))
        data |= BIT_STBY_ZG;
    if (!(sensors & INV_XYZ_ACCEL))
        data |= BIT_STBY_XYZA;
    IICAccessMem(instance->iic, reg.pwr_mgmt_2, &data, 1, SIM_IIC_WRITE_MEM, 1);
    DWT_Delay(0.050);
    return 0;
}

/* 静态校准：采样并计算均值，返回零偏（加计以 m/s^2，陀螺以 deg/s） */
void Mpu6050StaticCalibrate(uint16_t samples)
{
    if (samples == 0) samples = 200;
    float sumAcc[3] = {0.0, 0.0, 0.0};
    float sumGyro[3] = {0.0, 0.0, 0.0};

    for (uint16_t i = 0; i < samples; i++) {
        float acc[3], gyro[3];
        Mpu6050ReadAcc(acc);
        Mpu6050ReadGyro(gyro);
        for (int j = 0; j < 3; j++) {
            sumAcc[j] += acc[j];
            sumGyro[j] += gyro[j];
        }
        DWT_Delay_us(10000); /* 10ms 间隔，约 100Hz */
    }

    float meanAcc[3], meanGyro[3];
    for (int j = 0; j < 3; j++) {
        meanAcc[j] = (float)(sumAcc[j] / samples);
        meanGyro[j] = (float)(sumGyro[j] / samples);
    }

    /* 期望在 Z 向上静止时，加速度为 +g 在 Z 轴（注意坐标系与正负取决于安装） */
    float expectAcc[3] = {0.0f, 0.0f, GRAVITY_ACCELERATION};

    for (int j = 0; j < 3; j++) {
        MPU6050_instance->accBias[j] = meanAcc[j] - expectAcc[j]; /* measured - expected => bias */
        MPU6050_instance->gyroBias[j] = meanGyro[j];              /* 停止时应为 0 */
    }

    /* 打印结果便于观察 */
    MyPrintf("MPU calib accBias: %d, %d, %d\r\n", (int)(MPU6050_instance->accBias[0] * 1000), (int)(MPU6050_instance->accBias[1] * 1000), (int)(MPU6050_instance->accBias[2] * 1000));
    MyPrintf("MPU calib gyroBias: %d, %d, %d\r\n", (int)(MPU6050_instance->gyroBias[0] * 1000), (int)(MPU6050_instance->gyroBias[1] * 1000), (int)(MPU6050_instance->gyroBias[2] * 1000));
}