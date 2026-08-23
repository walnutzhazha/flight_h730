#ifndef __COM_PID_H__
#define __COM_PID_H__
#include "main.h"

#define PID_PERIOD 0.006f
// Kp Ki Kd 在初始化时确定  目标值和测量值需要在运行计算时传递
// 定义PID结构体
typedef struct
{
    double Kp; // 比例系数  值越大响应速度越快
    double Ki; // 积分系数  解决稳态误差 值越大响应越平滑 无人机控制不需要
    double Kd; // 微分系数  解决过调震荡 值越大抑制效果越好
    double err; // 误差值
    double desire; // 目标值
    double measure; // 测量值
    double last_err; // 上一次误差值
    double integral; // 积分累积
    double output; // 输出值
} PID_Struct;


// 单级pid计算
void Com_PID_Calc(PID_Struct *pid);

// 串级pid计算
void Com_PID_Calc_Chain(PID_Struct *out_pid, PID_Struct *in_pid);

// 限制数值在正常范围内
int16_t Com_limit_speed(int16_t speed, int16_t max_speed, int16_t min_speed);

#endif
