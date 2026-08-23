#include "Int_motor.h"

void Int_motor_set_speed(Motor_Struct *motor)
{
    if(motor->speed > 1000)
    {
        motor->speed = 1000;
        debug_printf("Int_motor_set_speed: speed out of range, set to 1000\n");
    }
    __HAL_TIM_SET_COMPARE(motor->tim, motor->channel, motor->speed);
}

void Int_motor_start(Motor_Struct *motor)
{
    // __HAL_TIM_SET_COMPARE(motor->tim, motor->channel, 0);  //在STM32Cubemx设置比较值为0
    HAL_TIM_PWM_Start(motor->tim, motor->channel);
}

