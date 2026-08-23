#ifndef __INT_JOYSTICK_H__
#define __INT_JOYSTICK_H__

#include "adc.h"

typedef struct
{
    int16_t thr;
    int16_t yaw;
    int16_t pit;
    int16_t rol;
}Joystick_Struct;

/**
 * @brief 初始化摇杆 打开adc
 * 
 * 
 */
void Int_joystick_init(void);

/**
 * @brief 获取摇杆数据
 * 
 * @return Joystick_Struct 
 * 
 */
void Int_joystick_get(Joystick_Struct *joystick);

#endif
