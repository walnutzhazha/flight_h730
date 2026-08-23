#ifndef __APP_FLIGHT_H__
#define __APP_FLIGHT_H__

#include "Int_mpu6050.h"
#include "Com_debug.h"
#include "Com_filter.h"
#include "math.h"
#include "Com_imu.h"
#include "Com_pid.h"
#include "Int_motor.h"


/**
 * @brief 初始化飞行控制模块  包括mpu6050初始化  和启动电机
 */
void App_flight_init(void);

/**
 * @brief 根据陀螺仪测量的数据计算欧拉角
 * 
 */
void App_flight_get_euler_angle(void);

/**
 * @brief 根据欧拉角 计算出pid的目标值
 * 
 */
void App_flight_pic_process(void);

/**
 * @brief 根据pid的目标值  设置电机的转速
 * 
 */
void App_flight_set_motor(void);

#endif
