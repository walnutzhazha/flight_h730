#include "Int_joystick.h"

uint16_t adc_buff[4] = {0};
/**
 * @brief 初始化摇杆 打开adc
 *
 *
 */
void Int_joystick_init(void)
{
    // 开启adc1
    // ADC是12位采样精度，32位数据，12位有效位
    HAL_ADC_Start_DMA(&hadc1,(uint32_t *)adc_buff,4);
}



/**
 * @brief 获取摇杆数据
 *
 * @return Joystick_Struct
 *
 */
void Int_joystick_get(Joystick_Struct *joystick)
{
    joystick->thr = adc_buff[0];
    joystick->yaw = adc_buff[1];
    joystick->pit = adc_buff[2];
    joystick->rol = adc_buff[3];
}
