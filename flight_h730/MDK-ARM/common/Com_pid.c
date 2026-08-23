#include "Com_pid.h"



// 单级pid计算
void Com_PID_Calc(PID_Struct *pid)
{
    // 1. 目标值和测量值 => 计算误差值
    pid->err = pid->measure - pid->desire; //测量值 - 目标值

    // 2. 计算积分误差
    pid->integral += pid->err;
    if (pid->last_err == 0.0)
    {
        pid->last_err = pid->err;  //第一次计算误差时, 上一次误差值为当前误差值
    }

    // 3. 计算微分误差
    double derr = pid->err - pid->last_err;

    // 4. 计算输出值
    pid->output = pid->Kp * pid->err + (pid->Ki * pid->integral * PID_PERIOD) + (pid->Kd * derr / PID_PERIOD);

    // 5. 保存上一次误差
    pid->last_err = pid->err;
}

// 串级pid计算
void Com_PID_Calc_Chain(PID_Struct *out_pid, PID_Struct *in_pid)
{
    // 1. 先计算外环
    Com_PID_Calc(out_pid);

    // 2. 将外环的输出值作为内环的目标值
    in_pid->desire = out_pid->output;
    Com_PID_Calc(in_pid);
}

// 限制数值在正常范围内
int16_t Com_limit_speed(int16_t speed, int16_t max_speed, int16_t min_speed)
{
    if (speed > max_speed)
    {
        speed = max_speed;
    }
    else if (speed < min_speed)
    {
        speed = min_speed;
    }
    return speed;
}
