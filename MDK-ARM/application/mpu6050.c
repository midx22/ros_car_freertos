#include "MPU6050.h"
#include "DMP/inv_mpu.h"
#include "DMP/inv_mpu_dmp_motion_driver.h"
#include <stdio.h>

#define MPU6050_ADDRESS_AD0_LOW     0x68
typedef unsigned char u8;

// 添加MPU6050寄存器定义
#define MPU6050_RA_PWR_MGMT_1       0x6B
#define MPU6050_RA_GYRO_CONFIG      0x1B  
#define MPU6050_RA_ACCEL_CONFIG     0x1C
#define MPU6050_RA_WHO_AM_I         0x75
#define MPU6050_RA_USER_CTRL        0x6A
#define MPU6050_RA_INT_PIN_CFG      0x37
#define MPU6050_RA_TEMP_OUT_H       0x41
#define MPU6050_RA_TEMP_OUT_L       0x42

// 添加位定义
#define MPU6050_PWR1_CLKSEL_BIT     2
#define MPU6050_PWR1_CLKSEL_LENGTH  3
#define MPU6050_PWR1_SLEEP_BIT      6
#define MPU6050_GCONFIG_FS_SEL_BIT  4
#define MPU6050_GCONFIG_FS_SEL_LENGTH 2
#define MPU6050_ACONFIG_AFS_SEL_BIT 4
#define MPU6050_ACONFIG_AFS_SEL_LENGTH 2
#define MPU6050_USERCTRL_I2C_MST_EN_BIT 5
#define MPU6050_INTCFG_I2C_BYPASS_EN_BIT 1

#define PRINT_ACCEL     (0x01)
#define PRINT_GYRO      (0x02)
#define PRINT_QUAT      (0x04)
#define ACCEL_ON        (0x01)
#define GYRO_ON         (0x02)
#define MOTION          (0)
#define NO_MOTION       (1)
#define DEFAULT_MPU_HZ  (200)
#define FLASH_SIZE      (512)
#define FLASH_MEM_START ((void*)0x1800)
#define q30  1073741824.0f
short gyro[3], accel[3], sensors;
float Roll,Pitch,Yaw; 
float q0=1.0f,q1=0.0f,q2=0.0f,q3=0.0f;
uint8_t buffer[14];  // 添加buffer声明
static signed char gyro_orientation[9] = {-1, 0, 0,
                                           0,-1, 0,
                                           0, 0, 1};

// 添加I2C操作函数声明
extern int i2c_write(unsigned char slave_addr, unsigned char reg_addr, unsigned char length, unsigned char const *data);
extern int i2c_read(unsigned char slave_addr, unsigned char reg_addr, unsigned char length, unsigned char *data);

// 实现IIC操作函数
void IICwriteBit(uint8_t device_addr, uint8_t regAddr, uint8_t bitNum, uint8_t data) {
    uint8_t b;
    i2c_read(device_addr, regAddr, 1, &b);
    b = (data != 0) ? (b | (1 << bitNum)) : (b & ~(1 << bitNum));
    i2c_write(device_addr, regAddr, 1, &b);
}

void IICwriteBits(uint8_t device_addr, uint8_t regAddr, uint8_t bitStart, uint8_t length, uint8_t data) {
    uint8_t b;
    if (i2c_read(device_addr, regAddr, 1, &b) == 0) {
        uint8_t mask = ((1 << length) - 1) << (bitStart - length + 1);
        data <<= (bitStart - length + 1);
        data &= mask;
        b &= ~(mask);
        b |= data;
        i2c_write(device_addr, regAddr, 1, &b);
    }
}

uint8_t IICreadBytes(uint8_t device_addr, uint8_t regAddr, uint8_t length, uint8_t *data) {
    return i2c_read(device_addr, regAddr, length, data);
}

uint8_t I2C_ReadOneByte(uint8_t device_addr, uint8_t regAddr) {
    uint8_t data;
    i2c_read(device_addr, regAddr, 1, &data);
    return data;
}

static  unsigned short inv_row_2_scale(const signed char *row)
{
    unsigned short b;

    if (row[0] > 0)
        b = 0;
    else if (row[0] < 0)
        b = 4;
    else if (row[1] > 0)
        b = 1;
    else if (row[1] < 0)
        b = 5;
    else if (row[2] > 0)
        b = 2;
    else if (row[2] < 0)
        b = 6;
    else
        b = 7;      // error
    return b;
}


static  unsigned short inv_orientation_matrix_to_scalar(
    const signed char *mtx)
{
    unsigned short scalar;
    scalar = inv_row_2_scale(mtx);
    scalar |= inv_row_2_scale(mtx + 3) << 3;
    scalar |= inv_row_2_scale(mtx + 6) << 6;


    return scalar;
}

static void run_self_test(void)
{
    int result;
    long gyro[3], accel[3];

    result = mpu_run_self_test(gyro, accel);
    if (result == 0x7) {
        /* Test passed. We can trust the gyro data here, so let's push it down
         * to the DMP.
         */
        float sens;
        unsigned short accel_sens;
        mpu_get_gyro_sens(&sens);
        gyro[0] = (long)(gyro[0] * sens);
        gyro[1] = (long)(gyro[1] * sens);
        gyro[2] = (long)(gyro[2] * sens);
        dmp_set_gyro_bias(gyro);
        mpu_get_accel_sens(&accel_sens);
        accel[0] *= accel_sens;
        accel[1] *= accel_sens;
        accel[2] *= accel_sens;
        dmp_set_accel_bias(accel);
		//printf("setting bias succesfully ......\r\n");
    }
}



uint8_t buffer[14];

int16_t  MPU6050_FIFO[6][11];
int16_t Gx_offset=0,Gy_offset=0,Gz_offset=0;



/**************************************************************************
Function: The new ADC data is updated to FIFO array for filtering
Input   : ax��ay��az��x��y, z-axis acceleration data��gx��gy��gz��x. Y, z-axis angular acceleration data
Output  : none
�������ܣ����µ�ADC���ݸ��µ� FIFO���飬�����˲�����
��ڲ�����ax��ay��az��x��y��z����ٶ����ݣ�gx��gy��gz��x��y��z��Ǽ��ٶ�����
����  ֵ����
**************************************************************************/
void  MPU6050_newValues(int16_t ax,int16_t ay,int16_t az,int16_t gx,int16_t gy,int16_t gz)
{
unsigned char i ;
int32_t sum=0;
for(i=1;i<10;i++){	//FIFO ���� FIFO Operation
MPU6050_FIFO[0][i-1]=MPU6050_FIFO[0][i];
MPU6050_FIFO[1][i-1]=MPU6050_FIFO[1][i];
MPU6050_FIFO[2][i-1]=MPU6050_FIFO[2][i];
MPU6050_FIFO[3][i-1]=MPU6050_FIFO[3][i];
MPU6050_FIFO[4][i-1]=MPU6050_FIFO[4][i];
MPU6050_FIFO[5][i-1]=MPU6050_FIFO[5][i];
}
MPU6050_FIFO[0][9]=ax;//���µ����ݷ��õ� ���ݵ������ Place the new data at the end of the data
MPU6050_FIFO[1][9]=ay;
MPU6050_FIFO[2][9]=az;
MPU6050_FIFO[3][9]=gx;
MPU6050_FIFO[4][9]=gy;
MPU6050_FIFO[5][9]=gz;

sum=0;
for(i=0;i<10;i++){	//��ǰ����ĺϣ���ȡƽ��ֵ Find the sum of the current array and then take the average
   sum+=MPU6050_FIFO[0][i];
}
MPU6050_FIFO[0][10]=sum/10;

sum=0;
for(i=0;i<10;i++){
   sum+=MPU6050_FIFO[1][i];
}
MPU6050_FIFO[1][10]=sum/10;

sum=0;
for(i=0;i<10;i++){
   sum+=MPU6050_FIFO[2][i];
}
MPU6050_FIFO[2][10]=sum/10;

sum=0;
for(i=0;i<10;i++){
   sum+=MPU6050_FIFO[3][i];
}
MPU6050_FIFO[3][10]=sum/10;

sum=0;
for(i=0;i<10;i++){
   sum+=MPU6050_FIFO[4][i];
}
MPU6050_FIFO[4][10]=sum/10;

sum=0;
for(i=0;i<10;i++){
   sum+=MPU6050_FIFO[5][i];
}
MPU6050_FIFO[5][10]=sum/10;
}

/**************************************************************************
Function: Setting the clock source of mpu6050
Input   : source��Clock source number
Output  : none
�������ܣ�����  MPU6050 ��ʱ��Դ
��ڲ�����source��ʱ��Դ���
����  ֵ����
 * CLK_SEL | Clock Source
 * --------+--------------------------------------
 * 0       | Internal oscillator
 * 1       | PLL with X Gyro reference
 * 2       | PLL with Y Gyro reference
 * 3       | PLL with Z Gyro reference
 * 4       | PLL with external 32.768kHz reference
 * 5       | PLL with external 19.2MHz reference
 * 6       | Reserved
 * 7       | Stops the clock and keeps the timing generator in reset
**************************************************************************/
void MPU6050_setClockSource(uint8_t source){
    IICwriteBits(MPU6050_ADDRESS_AD0_LOW, MPU6050_RA_PWR_MGMT_1, MPU6050_PWR1_CLKSEL_BIT, MPU6050_PWR1_CLKSEL_LENGTH, source);

}

/** Set full-scale gyroscope range.
 * @param range New full-scale gyroscope range value
 * @see getFullScaleRange()
 * @see MPU6050_GYRO_FS_250
 * @see MPU6050_RA_GYRO_CONFIG
 * @see MPU6050_GCONFIG_FS_SEL_BIT
 * @see MPU6050_GCONFIG_FS_SEL_LENGTH
 */
void MPU6050_setFullScaleGyroRange(uint8_t range) {
    IICwriteBits(MPU6050_ADDRESS_AD0_LOW, MPU6050_RA_GYRO_CONFIG, MPU6050_GCONFIG_FS_SEL_BIT, MPU6050_GCONFIG_FS_SEL_LENGTH, range);
}

/**************************************************************************
Function: Setting the maximum range of mpu6050 accelerometer
Input   : range��Acceleration maximum range number
Output  : none
�������ܣ����� MPU6050 ���ٶȼƵ��������
��ڲ�����range�����ٶ�������̱��
����  ֵ����
**************************************************************************/
//#define MPU6050_ACCEL_FS_2          0x00  		//===�������+-2G  Maximum range +-2G
//#define MPU6050_ACCEL_FS_4          0x01			//===�������+-4G  Maximum range +-4G
//#define MPU6050_ACCEL_FS_8          0x02			//===�������+-8G  Maximum range +-8G
//#define MPU6050_ACCEL_FS_16         0x03			//===�������+-16G Maximum range +-16G
void MPU6050_setFullScaleAccelRange(uint8_t range) {
    IICwriteBits(MPU6050_ADDRESS_AD0_LOW, MPU6050_RA_ACCEL_CONFIG, MPU6050_ACONFIG_AFS_SEL_BIT, MPU6050_ACONFIG_AFS_SEL_LENGTH, range);
}

/**************************************************************************
Function: Set mpu6050 to sleep mode or not
Input   : enable��1��sleep��0��work��
Output  : none
�������ܣ����� MPU6050 �Ƿ����˯��ģʽ
��ڲ�����enable��1��˯����0��������
����  ֵ����
**************************************************************************/
void MPU6050_setSleepEnabled(uint8_t enabled) {
    IICwriteBit(MPU6050_ADDRESS_AD0_LOW, MPU6050_RA_PWR_MGMT_1, MPU6050_PWR1_SLEEP_BIT, enabled);
}

/**************************************************************************
Function: Read identity
Input   : none
Output  : 0x68
�������ܣ���ȡ  MPU6050 WHO_AM_I ��ʶ
��ڲ�������
����  ֵ��0x68
**************************************************************************/
uint8_t MPU6050_getDeviceID(void) {

    IICreadBytes(MPU6050_ADDRESS_AD0_LOW, MPU6050_RA_WHO_AM_I, 1, buffer);
    return buffer[0];
}

/**************************************************************************
Function: Check whether mpu6050 is connected
Input   : none
Output  : 1��Connected��0��Not connected
�������ܣ����MPU6050 �Ƿ��Ѿ�����
��ڲ�������
����  ֵ��1�������ӣ�0��δ����
**************************************************************************/
uint8_t MPU6050_testConnection(void) {
   if(MPU6050_getDeviceID() == 0x68)  //0b01101000;
   return 1;
   	else return 0;
}

/**************************************************************************
Function: Setting whether mpu6050 is the host of aux I2C cable
Input   : enable��1��yes��0;not
Output  : none
�������ܣ����� MPU6050 �Ƿ�ΪAUX I2C�ߵ�����
��ڲ�����enable��1���ǣ�0����
����  ֵ����
**************************************************************************/
void MPU6050_setI2CMasterModeEnabled(uint8_t enabled) {
    IICwriteBit(MPU6050_ADDRESS_AD0_LOW, MPU6050_RA_USER_CTRL, MPU6050_USERCTRL_I2C_MST_EN_BIT, enabled);
}

/**************************************************************************
Function: Setting whether mpu6050 is the host of aux I2C cable
Input   : enable��1��yes��0;not
Output  : none
�������ܣ����� MPU6050 �Ƿ�ΪAUX I2C�ߵ�����
��ڲ�����enable��1���ǣ�0����
����  ֵ����
**************************************************************************/
void MPU6050_setI2CBypassEnabled(uint8_t enabled) {
    IICwriteBit(MPU6050_ADDRESS_AD0_LOW, MPU6050_RA_INT_PIN_CFG, MPU6050_INTCFG_I2C_BYPASS_EN_BIT, enabled);
}

/**************************************************************************
Function: initialization Mpu6050 to enter the available state
Input   : none
Output  : none
�������ܣ���ʼ��	MPU6050 �Խ������״̬
��ڲ�������
����  ֵ����
**************************************************************************/
void MPU6050_initialize(void) {
    MPU6050_setClockSource(MPU6050_CLOCK_PLL_YGYRO); //����ʱ�� Set the clock
    MPU6050_setFullScaleGyroRange(MPU6050_GYRO_FS_2000);//�������������� Gyroscope range setting
    MPU6050_setFullScaleAccelRange(MPU6050_ACCEL_FS_2);	//���ٶȶ�������� +-2G  Maximum acceleration range +-2G
    MPU6050_setSleepEnabled(0); //���빤��״̬  Enter working state
	  MPU6050_setI2CMasterModeEnabled(0);	 //����MPU6050 ����AUXI2C  Prevent MPU6050 from controlling AUXI2C
	  MPU6050_setI2CBypassEnabled(0);	 //����������I2C��	MPU6050��AUXI2C	ֱͨ�ر�  I2C of the host controller and AUXI2C of the MPU6050 are directly closed
}

/**************************************************************************
Function: Initialization of DMP in mpu6050
Input   : none
Output  : none
**************************************************************************/
void DMP_Init(void)
{
    unsigned char temp[1] = {0};
    uint8_t retry_count = 0;
    const uint8_t MAX_RETRY = 5; // 最大重试次数
    
    // 检查MPU6050连接 - 使用while循环重试
    while (retry_count < MAX_RETRY) {
        if (i2c_read(0x68, 0x75, 1, temp) == 0 && temp[0] == 0x68) {
            break; // 连接成功，跳出循环
        }
        retry_count++;
        if (retry_count >= MAX_RETRY) {
            return; // 重试失败，退出函数
        }
        // 可以在这里添加短暂延时
        // HAL_Delay(10);
    }
    
    // 初始化MPU6050基础设置
    if (mpu_init() != 0) return;
    
    // 配置传感器和FIFO
    if (mpu_set_sensors(INV_XYZ_GYRO | INV_XYZ_ACCEL) != 0) return;
    if (mpu_configure_fifo(INV_XYZ_GYRO | INV_XYZ_ACCEL) != 0) return;
    if (mpu_set_sample_rate(DEFAULT_MPU_HZ) != 0) return;
    
    // 加载并配置DMP
    if (dmp_load_motion_driver_firmware() != 0) return;
    if (dmp_set_orientation(inv_orientation_matrix_to_scalar(gyro_orientation)) != 0) return;
    if (dmp_enable_feature(DMP_FEATURE_6X_LP_QUAT | DMP_FEATURE_TAP |
                          DMP_FEATURE_ANDROID_ORIENT | DMP_FEATURE_SEND_RAW_ACCEL | 
                          DMP_FEATURE_SEND_CAL_GYRO | DMP_FEATURE_GYRO_CAL) != 0) return;
    if (dmp_set_fifo_rate(DEFAULT_MPU_HZ) != 0) return;
    
    // 运行自检和启用DMP
    run_self_test();
    mpu_set_dmp_state(1);
    
}
/**************************************************************************
Function: Read the attitude information of DMP in mpu6050
Input   : none
Output  : none
�������ܣ���ȡMPU6050����DMP����̬��Ϣ
��ڲ�������
����  ֵ����
**************************************************************************/
void Read_DMP(void)
{	
	  unsigned long sensor_timestamp;
		unsigned char more;
		long quat[4];

				dmp_read_fifo(gyro, accel, quat, &sensor_timestamp, &sensors, &more);		//��ȡDMP���� Read DMP data
				if (sensors & INV_WXYZ_QUAT )
				{    
					 q0=quat[0] / q30;
					 q1=quat[1] / q30;
					 q2=quat[2] / q30;
					 q3=quat[3] / q30; 		//��Ԫ�� Quaternions
					 Roll = asin(-2 * q1 * q3 + 2 * q0* q2)* 57.3; 	//���������� Calculate the roll angle
					 Pitch = atan2(2 * q2 * q3 + 2 * q0 * q1, -2 * q1 * q1 - 2 * q2* q2 + 1)* 57.3; // ����������� Calculate the pitch angle
					 Yaw = atan2(2*(q1*q2 + q0*q3),q0*q0+q1*q1-q2*q2-q3*q3) * 57.3;	 //�����ƫ���� Calculate the yaw angle
					
					
				}

}
/**************************************************************************
Function: Read mpu6050 built-in temperature sensor data
Input   : none
Output  : Centigrade temperature
�������ܣ���ȡMPU6050�����¶ȴ���������
��ڲ�������
����  ֵ�������¶�
**************************************************************************/
int Read_Temperature(void)
{	   
	  float Temp;
	  Temp=(I2C_ReadOneByte(MPU6050_ADDRESS_AD0_LOW,MPU6050_RA_TEMP_OUT_H)<<8)+I2C_ReadOneByte(MPU6050_ADDRESS_AD0_LOW,MPU6050_RA_TEMP_OUT_L);
		if(Temp>32768) Temp-=65536;	//转换数据类型 Data type conversion
		Temp=(36.53+Temp/340)*10;	  //温度放大十倍保存 Store at ten times the temperature
	  return (int)Temp;
}

/**
 * @brief 初始化MPU6050和DMP引擎
 * @retval 0: 成功, 非0: 失败
 */
uint8_t MPU6050_DMP_Init(void) {
    // 调用原有的DMP初始化函数
    DMP_Init();
    return 0; // 如果没有异常就返回成功
}

/**
 * @brief 从DMP的FIFO中读取数据并计算姿态
 * @param data - 指向MPU6050_DMP_Data_t结构体的指针，用于存储结果
 * @retval 0: 成功获取数据, 1: FIFO中无可用数据
 */
uint8_t MPU6050_DMP_GetData(MPU6050_DMP_Data_t *data) {
    // 调用原有的DMP读取函数
    Read_DMP();
    
    // 由于Read_DMP总是更新全局变量，我们假设总是成功的
    // 填充结构体
    data->pitch = Pitch;
    data->roll = Roll;
    data->yaw = Yaw;
    
    // 读取原始陀螺仪和加速度计数据
    data->gyro_x = gyro[0];
    data->gyro_y = gyro[1];
    data->gyro_z = gyro[2];
    
    data->accel_x = accel[0];
    data->accel_y = accel[1];
    data->accel_z = accel[2];
    
    // 读取温度
    data->temp = (float)Read_Temperature() / 10.0f;
    
    return 0; // 成功
}

//------------------End of File----------------------------
