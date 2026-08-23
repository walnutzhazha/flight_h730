#include "Int_mpu6050.h"

// 保存偏移量的值
int32_t acc_x_offset = 0;
int32_t acc_y_offset = 0;
int32_t acc_z_offset = 0;

int32_t gyro_x_offset = 0;
int32_t gyro_y_offset = 0;
int32_t gyro_z_offset = 0;

/**
 * @brief 写入MPU6050寄存器
 *
 * @param reg 寄存器地址
 * @param data 寄存器数据
 */
void Int_mpu6050_Write_Reg(uint8_t reg, uint8_t data)
{
    // HAL库有固定的I2C读写函数
    //  1.句柄 2.设备地址 3.寄存器地址 reg 4.寄存器地址的位数 5.数据指针 6.写入的字节个数 7.超时时间
    HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR_WRITE, reg, I2C_MEMADD_SIZE_8BIT, &data, 1, 1000);
}

void Int_mpu6050_Read_Reg(uint8_t reg, uint8_t *data)
{
    // HAL库有固定的I2C读写函数
    //  1.句柄 2.设备地址 3.寄存器地址 reg 4.寄存器地址的位数 5.存放读取数据的地址 6.读取的字节个数 7.超时时间
    HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR_READ, reg, I2C_MEMADD_SIZE_8BIT, data, 1, 1000);
}


/**
 * @brief 在初始化MPU6050后 进行零偏校准
 * @param
 */
void Int_mpu6050_Calculate_offset(void)
{
    // 1.等待飞机停放平稳
    // 判断飞机是否停放平稳  判断前后两次加速度的值差值小于300 连续100次
    Accel_Struct current_accel;
    Accel_Struct last_accel;

    uint8_t acc_count = 0;
    Int_mpu6050_Get_Accel(&last_accel);

    while (acc_count < 100)
    {
        Int_mpu6050_Get_Accel(&current_accel);
        if (abs(current_accel.x - last_accel.x) < 600 && abs(current_accel.y - last_accel.y) < 600 && abs(current_accel.z - last_accel.z) < 600)
        {
            acc_count++;
        }
        else
        {
            acc_count = 0;
        }
        last_accel = current_accel;
        vTaskDelay(6);
    }

    // 2. 飞机已经平稳  开始计算零偏校准
    Gyro_Accel_Struct gyro_accel_data = {0};

    int32_t acc_x_sum = 0;
    int32_t acc_y_sum = 0;
    int32_t acc_z_sum = 0;

    int32_t gyro_x_sum = 0;
    int32_t gyro_y_sum = 0;
    int32_t gyro_z_sum = 0;


    for (uint8_t i = 0; i < 100; i++)
    {
        Int_mpu6050_Get_Data(&gyro_accel_data);
        acc_x_sum += (gyro_accel_data.accel.x) - 0;
        acc_y_sum += (gyro_accel_data.accel.y) - 0;
        // Z轴加速度的初始值就是1个g => 量程是±2g
        acc_z_sum += (gyro_accel_data.accel.z) - 16384;
        // 每次测量数据需要添加延时 多次测量取平均值才有意义

        gyro_x_sum += (gyro_accel_data.gyro.x) - 0;
        gyro_y_sum += (gyro_accel_data.gyro.y) - 0;
        gyro_z_sum += (gyro_accel_data.gyro.z) - 0;
        vTaskDelay(6);
    }

    // 3. 计算零偏校准值
    acc_x_offset = acc_x_sum / 100;
    acc_y_offset = acc_y_sum / 100;
    acc_z_offset = acc_z_sum / 100;

    gyro_x_offset = gyro_x_sum / 100;
    gyro_y_offset = gyro_y_sum / 100;
    gyro_z_offset = gyro_z_sum / 100;
}

/**
 * @brief 初始化MPU6050芯片
 *
 */
void Int_mpu6050_Init(void)
{
    // 1.重启MPU6050 写电源管理寄存器1 DEVICE_RESET
    Int_mpu6050_Write_Reg(0x6B, 0x80);

    uint8_t data = 0;
    // 重置完成之后0x6B寄存器的值为0x40  表上当前是低功耗模式
    while (data != 0x40)
    {
        Int_mpu6050_Read_Reg(0x6B, &data);
    }
    // 唤醒mpu6050  进入正常工作模式  0x6B寄存器的值为0x00
    Int_mpu6050_Write_Reg(0x6B, 0x00);

    // 2.1 填写角速度量程为2000°/s
    Int_mpu6050_Write_Reg(0x1B, 3 << 3);

    // 2.2 填写加速度量程为±2g
    Int_mpu6050_Write_Reg(0x1C, 0x00);

    // 3. 关闭中断使能
    Int_mpu6050_Write_Reg(0x38, 0x00);

    // 4. 用户寄存器配置   不适用FIFO队列  不适用扩展的I2C
    Int_mpu6050_Write_Reg(0x6A, 0x00);

    // 5. 设置采样频率 => 陀螺仪监控三轴加速度和三轴角速度 => 默认1KHz 1ms采样一次
    // 基本逻辑 => 采样率必须大于后续数据使用频率 否则失真 => 香农定律 采样率 >= 2 * 使用频率
    // 设置采样分频为2
    Int_mpu6050_Write_Reg(0x19, 0x01);

    // 6. 设置系统滤波器的值为184Hz  188Hz
    Int_mpu6050_Write_Reg(0x1A, 1);

    // 7. 配置使用的系统时钟为添加PLL
    Int_mpu6050_Write_Reg(0x6B, 0x01);

    // 8. 使能加速度传感器和角速度传感器
    Int_mpu6050_Write_Reg(0x6C, 0x00);

    // 9. 进行零偏校准
    Int_mpu6050_Calculate_offset();
}

/**
 * @brief 获取MPU6050的三轴角速度数据
 * @param gyro 三轴角速度数据指针
 */
void Int_mpu6050_Get_Gyro(Gyro_Struct *gyro)
{
    uint8_t high_byte = 0;
    uint8_t low_byte = 0;
    // 存储角速度的寄存器地址 从0x43开始  高八位在前  XYZ的顺序

    // X轴
    Int_mpu6050_Read_Reg(MPU6050_REG_GYRO_XOUT_H, &high_byte);
    Int_mpu6050_Read_Reg(MPU6050_REG_GYRO_XOUT_L, &low_byte);
    gyro->x = ((high_byte << 8) | low_byte) - gyro_x_offset;
    // Y轴
    Int_mpu6050_Read_Reg(MPU6050_REG_GYRO_YOUT_H, &high_byte);
    Int_mpu6050_Read_Reg(MPU6050_REG_GYRO_YOUT_L, &low_byte);
    gyro->y = ((high_byte << 8) | low_byte) - gyro_y_offset;
    // Z轴
    Int_mpu6050_Read_Reg(MPU6050_REG_GYRO_ZOUT_H, &high_byte);
    Int_mpu6050_Read_Reg(MPU6050_REG_GYRO_ZOUT_L, &low_byte);
    gyro->z = ((high_byte << 8) | low_byte) - gyro_z_offset;
}

/**
 * @brief 获取MPU6050的三轴加速度数据
 * @param accel 三轴加速度数据指针
 */
void Int_mpu6050_Get_Accel(Accel_Struct *accel)
{
    uint8_t high_byte = 0;
    uint8_t low_byte = 0;
    // 存储加速度的寄存器地址 从0x3B开始  高八位在前  XYZ的顺序

    // X轴
    Int_mpu6050_Read_Reg(MPU6050_REG_ACCEL_XOUT_H, &high_byte);
    Int_mpu6050_Read_Reg(MPU6050_REG_ACCEL_XOUT_L, &low_byte);
    accel->x = ((high_byte << 8) | low_byte) - acc_x_offset;
    // Y轴
    Int_mpu6050_Read_Reg(MPU6050_REG_ACCEL_YOUT_H, &high_byte);
    Int_mpu6050_Read_Reg(MPU6050_REG_ACCEL_YOUT_L, &low_byte);
    accel->y = ((high_byte << 8) | low_byte) - acc_y_offset;
    // Z轴
    Int_mpu6050_Read_Reg(MPU6050_REG_ACCEL_ZOUT_H, &high_byte);
    Int_mpu6050_Read_Reg(MPU6050_REG_ACCEL_ZOUT_L, &low_byte);
    accel->z = ((high_byte << 8) | low_byte) - acc_z_offset;
}

void Int_mpu6050_Get_Data(Gyro_Accel_Struct *data)
{
    Int_mpu6050_Get_Gyro(&data->gyro);
    Int_mpu6050_Get_Accel(&data->accel);
}
