/**
 * @file i2c_interface.c  
 * @brief I2C接口适配层，用于DMP库与STM32 HAL库的对接
 */

#include "i2c.h"
#include "main.h"
#include "DMP/inv_mpu.h"  // 添加这个头文件来获取struct int_param_s的定义
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os.h"

/**
 * @brief DMP库需要的I2C写函数
 * @param slave_addr 从设备地址
 * @param reg_addr 寄存器地址  
 * @param length 数据长度
 * @param data 数据指针
 * @return 0:成功 其他:失败
 */
int i2c_write(unsigned char slave_addr, unsigned char reg_addr, 
              unsigned char length, unsigned char const *data)
{
    // 将7位地址转换为8位地址
    uint16_t dev_addr = slave_addr << 1;
    
    if (HAL_I2C_Mem_Write(&hi2c1, dev_addr, reg_addr, I2C_MEMADD_SIZE_8BIT, 
                          (uint8_t*)data, length, 100) == HAL_OK) {
        return 0;
    }
    return -1;
}

/**
 * @brief DMP库需要的I2C读函数
 * @param slave_addr 从设备地址
 * @param reg_addr 寄存器地址
 * @param length 数据长度  
 * @param data 数据指针
 * @return 0:成功 其他:失败
 */
int i2c_read(unsigned char slave_addr, unsigned char reg_addr,
             unsigned char length, unsigned char *data)
{
    // 将7位地址转换为8位地址
    uint16_t dev_addr = slave_addr << 1;
    
    if (HAL_I2C_Mem_Read(&hi2c1, dev_addr, reg_addr, I2C_MEMADD_SIZE_8BIT, 
                         data, length, 100) == HAL_OK) {
        return 0;
    }
    return -1;
}

/**
 * @brief 获取系统时间戳(毫秒)
 * @param count 时间戳指针
 * @return 0
 */
int get_ms(unsigned long *count)
{
    *count = HAL_GetTick();
    return 0;
}

/**
 * @brief 延时函数，兼容FreeRTOS和裸机环境
 * @param num_ms 延时毫秒数
 */
void delay_ms(unsigned long num_ms)
{
    if (num_ms == 0) return;
    
    // 检查FreeRTOS调度器是否运行
    if (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) {
        // 在FreeRTOS环境中使用任务延时
        osDelay(pdMS_TO_TICKS(num_ms));
    } else {
        // 在初始化阶段使用HAL延时
        HAL_Delay(num_ms);
    }
}/**
 * @brief 中断回调注册函数(可选实现)
 */
int reg_int_cb(struct int_param_s *int_param)
{
    // 这里可以注册中断回调，暂时留空
    return 0;
}

// 为DMP库提供兼容的函数名别名
int i2cWrite(unsigned char slave_addr, unsigned char reg_addr, 
             unsigned char length, unsigned char const *data) {
    return i2c_write(slave_addr, reg_addr, length, data);
}

int i2cRead(unsigned char slave_addr, unsigned char reg_addr, 
            unsigned char length, unsigned char *data) {
    return i2c_read(slave_addr, reg_addr, length, data);
}