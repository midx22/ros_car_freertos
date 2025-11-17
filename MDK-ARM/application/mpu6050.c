#include "mpu6050.h"

/* MPU6050 传感器灵敏度常数 */
#define MPU6050_ACCEL_SENS_2G       16384.0f    // LSB/g
#define MPU6050_ACCEL_SENS_4G       8192.0f
#define MPU6050_ACCEL_SENS_8G       4096.0f
#define MPU6050_ACCEL_SENS_16G      2048.0f
#define M_PI 3.14159265358979323846f
#define MPU6050_GYRO_SENS_250       131.0f      // LSB/(°/s)
#define MPU6050_GYRO_SENS_500       65.5f
#define MPU6050_GYRO_SENS_1000      32.8f
#define MPU6050_GYRO_SENS_2000      16.4f

/* 当前配置的灵敏度 */
static float accel_sensitivity = MPU6050_ACCEL_SENS_2G;
static float gyro_sensitivity = MPU6050_GYRO_SENS_250;

/* Kalman 滤波器实例 */
static Kalman_t KalmanX, KalmanY;

/**
 * @brief  MPU6050 初始化
 * @param  None
 * @retval 0: 成功, 1: 失败
 */
uint8_t MPU6050_Init(void)
{
    uint8_t check;
    
    // 检查设备ID
    check = MPU6050_ReadRegister(MPU6050_RA_WHO_AM_I);
    if (check == 0x68) // MPU6050的默认设备ID
    {
        // 复位设备
        MPU6050_WriteRegister(MPU6050_RA_PWR_MGMT_1, 0x80);
        HAL_Delay(100);
        
        // 唤醒MPU6050
        MPU6050_WriteRegister(MPU6050_RA_PWR_MGMT_1, 0x01); // 使用X轴陀螺仪作为时钟源
        HAL_Delay(10);
        
        // 设置采样率分频器 (采样率 = 陀螺仪输出速率 / (1 + SMPLRT_DIV))
        // 陀螺仪输出速率 = 1kHz (当DLPF启用时)
        MPU6050_WriteRegister(MPU6050_RA_SMPLRT_DIV, 0x07); // 采样率 = 1000/(1+7) = 125Hz
        
        // 配置低通滤波器
        MPU6050_WriteRegister(MPU6050_RA_CONFIG, MPU6050_DLPF_BW_42); // 42Hz低通滤波
        
        // 配置陀螺仪量程 ±250°/s
        MPU6050_WriteRegister(MPU6050_RA_GYRO_CONFIG, MPU6050_GYRO_FS_250);
        gyro_sensitivity = MPU6050_GYRO_SENS_250;
        
        // 配置加速度计量程 ±2g
        MPU6050_WriteRegister(MPU6050_RA_ACCEL_CONFIG, MPU6050_ACCEL_FS_2);
        accel_sensitivity = MPU6050_ACCEL_SENS_2G;
        
        // 禁用FIFO
        MPU6050_WriteRegister(MPU6050_RA_FIFO_EN, 0x00);
        
        // 禁用I2C主机模式
        MPU6050_WriteRegister(MPU6050_RA_USER_CTRL, 0x00);
        
        // 禁用中断
        MPU6050_WriteRegister(MPU6050_RA_INT_ENABLE, 0x00);
        
        // 初始化Kalman滤波器
        Kalman_Init(&KalmanX, 0.02f, 0.01f, 0.5f);
        Kalman_Init(&KalmanY, 0.02f, 0.01f, 0.5f);
        
        return 1; // 初始化成功
    }
    return 0; // 初始化失败
}

/**
 * @brief  测试MPU6050连接
 * @param  None
 * @retval 0: 连接正常, 1: 连接异常
 */
uint8_t MPU6050_TestConnection(void)
{
    uint8_t who_am_i = MPU6050_ReadRegister(MPU6050_RA_WHO_AM_I);
    if (who_am_i == 0x68)
        return 0;
    else
        return 1;
}

/**
 * @brief  读取所有传感器数据
 * @param  DataStruct: 数据结构指针
 * @retval None
 */
void MPU6050_Read_All(MPU6050_t *DataStruct)
{
    uint8_t rec_data[14];
    
    // 从0x3B开始连续读取14个字节
    MPU6050_ReadRegisters(MPU6050_RA_ACCEL_XOUT_H, rec_data, 14);
    
    // 组合高低字节获取原始数据
    DataStruct->Accel_X_RAW = (int16_t)(rec_data[0] << 8 | rec_data[1]);
    DataStruct->Accel_Y_RAW = (int16_t)(rec_data[2] << 8 | rec_data[3]);
    DataStruct->Accel_Z_RAW = (int16_t)(rec_data[4] << 8 | rec_data[5]);
    
    DataStruct->Temperature_RAW = (int16_t)(rec_data[6] << 8 | rec_data[7]);
    
    DataStruct->Gyro_X_RAW = (int16_t)(rec_data[8] << 8 | rec_data[9]);
    DataStruct->Gyro_Y_RAW = (int16_t)(rec_data[10] << 8 | rec_data[11]);
    DataStruct->Gyro_Z_RAW = (int16_t)(rec_data[12] << 8 | rec_data[13]);
    
    // 转换为物理单位
    DataStruct->Ax = DataStruct->Accel_X_RAW / accel_sensitivity;
    DataStruct->Ay = DataStruct->Accel_Y_RAW / accel_sensitivity;
    DataStruct->Az = DataStruct->Accel_Z_RAW / accel_sensitivity;
    
    DataStruct->Gx = DataStruct->Gyro_X_RAW / gyro_sensitivity;
    DataStruct->Gy = DataStruct->Gyro_Y_RAW / gyro_sensitivity;
    DataStruct->Gz = DataStruct->Gyro_Z_RAW / gyro_sensitivity;
    
    // 温度转换 (°C)
    DataStruct->Temperature = (float)DataStruct->Temperature_RAW / 340.0f + 36.53f;
    
    // 计算角度 (基于加速度计)
    float roll = atan2f(DataStruct->Ay, DataStruct->Az) * 180.0f / M_PI;
    float pitch = atan2f(-DataStruct->Ax, sqrtf(DataStruct->Ay * DataStruct->Ay + DataStruct->Az * DataStruct->Az)) * 180.0f / M_PI;
    
    // Kalman滤波 (假设dt = 0.008s, 对应125Hz采样率)
    DataStruct->KalmanAngleX = Kalman_GetAngle(&KalmanX, roll, DataStruct->Gx, 0.008f);
    DataStruct->KalmanAngleY = Kalman_GetAngle(&KalmanY, pitch, DataStruct->Gy, 0.008f);
}

/**
 * @brief  只读取加速度计数据
 * @param  DataStruct: 数据结构指针
 * @retval None
 */
void MPU6050_Read_Accel(MPU6050_t *DataStruct)
{
    uint8_t rec_data[6];
    
    // 读取加速度计数据
    MPU6050_ReadRegisters(MPU6050_RA_ACCEL_XOUT_H, rec_data, 6);
    
    DataStruct->Accel_X_RAW = (int16_t)(rec_data[0] << 8 | rec_data[1]);
    DataStruct->Accel_Y_RAW = (int16_t)(rec_data[2] << 8 | rec_data[3]);
    DataStruct->Accel_Z_RAW = (int16_t)(rec_data[4] << 8 | rec_data[5]);
    
    DataStruct->Ax = DataStruct->Accel_X_RAW / accel_sensitivity;
    DataStruct->Ay = DataStruct->Accel_Y_RAW / accel_sensitivity;
    DataStruct->Az = DataStruct->Accel_Z_RAW / accel_sensitivity;
}

/**
 * @brief  只读取陀螺仪数据
 * @param  DataStruct: 数据结构指针
 * @retval None
 */
void MPU6050_Read_Gyro(MPU6050_t *DataStruct)
{
    uint8_t rec_data[6];
    
    // 读取陀螺仪数据
    MPU6050_ReadRegisters(MPU6050_RA_GYRO_XOUT_H, rec_data, 6);
    
    DataStruct->Gyro_X_RAW = (int16_t)(rec_data[0] << 8 | rec_data[1]);
    DataStruct->Gyro_Y_RAW = (int16_t)(rec_data[2] << 8 | rec_data[3]);
    DataStruct->Gyro_Z_RAW = (int16_t)(rec_data[4] << 8 | rec_data[5]);
    
    DataStruct->Gx = DataStruct->Gyro_X_RAW / gyro_sensitivity;
    DataStruct->Gy = DataStruct->Gyro_Y_RAW / gyro_sensitivity;
    DataStruct->Gz = DataStruct->Gyro_Z_RAW / gyro_sensitivity;
}

/**
 * @brief  只读取温度数据
 * @param  DataStruct: 数据结构指针
 * @retval None
 */
void MPU6050_Read_Temp(MPU6050_t *DataStruct)
{
    uint8_t rec_data[2];
    
    // 读取温度数据
    MPU6050_ReadRegisters(MPU6050_RA_TEMP_OUT_H, rec_data, 2);
    
    DataStruct->Temperature_RAW = (int16_t)(rec_data[0] << 8 | rec_data[1]);
    DataStruct->Temperature = (float)DataStruct->Temperature_RAW / 340.0f + 36.53f;
}

/**
 * @brief  向MPU6050寄存器写入数据
 * @param  reg: 寄存器地址
 * @param  data: 要写入的数据
 * @retval None
 */
void MPU6050_WriteRegister(uint8_t reg, uint8_t data)
{
    HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDRESS, reg, I2C_MEMADD_SIZE_8BIT, &data, 1, 1000);
}

/**
 * @brief  从MPU6050寄存器读取数据
 * @param  reg: 寄存器地址
 * @retval 读取的数据
 */
uint8_t MPU6050_ReadRegister(uint8_t reg)
{
    uint8_t data;
    HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDRESS, reg, I2C_MEMADD_SIZE_8BIT, &data, 1, 1000);
    return data;
}

/**
 * @brief  从MPU6050连续读取多个寄存器
 * @param  reg: 起始寄存器地址
 * @param  data: 数据缓冲区指针
 * @param  length: 要读取的字节数
 * @retval None
 */
void MPU6050_ReadRegisters(uint8_t reg, uint8_t *data, uint8_t length)
{
    HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDRESS, reg, I2C_MEMADD_SIZE_8BIT, data, length, 1000);
}

/**
 * @brief  初始化Kalman滤波器
 * @param  Kalman: Kalman滤波器结构指针
 * @param  Q_angle: 角度噪声协方差
 * @param  Q_bias: 偏差噪声协方差
 * @param  R_measure: 测量噪声协方差
 * @retval None
 */
void Kalman_Init(Kalman_t *Kalman, float Q_angle, float Q_bias, float R_measure)
{
    Kalman->Q_angle = Q_angle;
    Kalman->Q_bias = Q_bias;
    Kalman->R_measure = R_measure;
    
    Kalman->angle = 0.0f;
    Kalman->bias = 0.0f;
    
    Kalman->P[0][0] = 0.0f;
    Kalman->P[0][1] = 0.0f;
    Kalman->P[1][0] = 0.0f;
    Kalman->P[1][1] = 0.0f;
}

/**
 * @brief  Kalman滤波器计算角度
 * @param  Kalman: Kalman滤波器结构指针
 * @param  newAngle: 新的角度测量值 (来自加速度计)
 * @param  newRate: 新的角速度测量值 (来自陀螺仪)
 * @param  dt: 时间间隔
 * @retval 滤波后的角度
 */
float Kalman_GetAngle(Kalman_t *Kalman, float newAngle, float newRate, float dt)
{
    float rate = newRate - Kalman->bias;
    Kalman->angle += dt * rate;
    
    Kalman->P[0][0] += dt * (dt*Kalman->P[1][1] - Kalman->P[0][1] - Kalman->P[1][0] + Kalman->Q_angle);
    Kalman->P[0][1] -= dt * Kalman->P[1][1];
    Kalman->P[1][0] -= dt * Kalman->P[1][1];
    Kalman->P[1][1] += Kalman->Q_bias * dt;
    
    float S = Kalman->P[0][0] + Kalman->R_measure;
    float K[2];
    K[0] = Kalman->P[0][0] / S;
    K[1] = Kalman->P[1][0] / S;
    
    float y = newAngle - Kalman->angle;
    Kalman->angle += K[0] * y;
    Kalman->bias += K[1] * y;
    
    float P00_temp = Kalman->P[0][0];
    float P01_temp = Kalman->P[0][1];
    
    Kalman->P[0][0] -= K[0] * P00_temp;
    Kalman->P[0][1] -= K[0] * P01_temp;
    Kalman->P[1][0] -= K[1] * P00_temp;
    Kalman->P[1][1] -= K[1] * P01_temp;
    
    return Kalman->angle;
}