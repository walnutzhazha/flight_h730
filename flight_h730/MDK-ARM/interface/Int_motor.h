#ifndef __Int_motor_H__
#define __Int_motor_H__


#include "tim.h"
#include "Com_debug.h"

typedef struct
{
    TIM_HandleTypeDef *tim;
    uint16_t channel;
    int16_t speed; // -32768到32767
}Motor_Struct;

/**
 * @brief 设置电机速度,传入的参数是比较值，范围0到1000，默认200
 * @param motor 电机结构体指针
 * @return None
 */
void Int_motor_set_speed(Motor_Struct *motor);

/**
 * @brief 启动电机PWM输出
 * @param motor 电机结构体指针
 * @return None
 */
void Int_motor_start(Motor_Struct *motor);

#endif
