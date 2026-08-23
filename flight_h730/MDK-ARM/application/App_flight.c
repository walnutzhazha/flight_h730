#include "App_flight.h"

extern Remote_Data remote_data;
extern Flight_State flight_state;

// 电机结构体
Motor_Struct left_top_motor = {.tim = &htim4, .channel = TIM_CHANNEL_4, .speed = 0};
Motor_Struct left_bottom_motor = {.tim = &htim4, .channel = TIM_CHANNEL_3, .speed = 0};
Motor_Struct right_top_motor = {.tim = &htim5, .channel = TIM_CHANNEL_1, .speed = 0};
Motor_Struct right_bottom_motor = {.tim = &htim5, .channel = TIM_CHANNEL_2, .speed = 0};

Gyro_Accel_Struct gyro_accel_data = {0};
Euler_Struct euler_angle = {0};
Gyro_Struct last_gyro = {0};
float gyro_z_sum = 0.0f;

/**
 * @brief 初始化飞行控制模块  包括mpu6050初始化  和启动电机
 */
void App_flight_init(void)
{
    // 1. 初始化mpu6050
    Int_mpu6050_Init();

    // 2. 启动电机
    Int_motor_start(&left_top_motor);
    Int_motor_start(&left_bottom_motor);
    Int_motor_start(&right_top_motor);
    Int_motor_start(&right_bottom_motor);
}

// PID的调参是先调节内环再调节外环
// 俯仰角pid结构体 => 后续需要进行专业的pid调参
PID_Struct pitch_pid = {.Kp = -7.0f, .Ki = 0.0000f, .Kd = 0.0f};     //调节外环  俯仰角回正
// y轴角速度结构体 => 对应俯仰角的内环
// 极性问题 => 参数的正负可以调节 => 作用于电机的时候正负也可以调节
PID_Struct gyro_y_pid = {.Kp = 3.0f, .Ki = 0.0000f, .Kd = 0.5f};     //调节内环  阻碍飞机前后移动

// 横滚角pid结构体
PID_Struct rol_pid = {.Kp = -7.0f, .Ki = 0.0000f, .Kd = 0.0f};       //调节外环  横滚角回正
// x轴角速度结构体 => 对应横滚角的内环
PID_Struct gyro_x_pid = {.Kp = 3.0f, .Ki = 0.0000f, .Kd = 0.5f};     //调节内环  阻碍飞机左右移动

// 偏航角pid结构体 => 可以只通过比例部分来实现
PID_Struct yaw_pid = {.Kp = 0.0f, .Ki = 0.0000f, .Kd = 0.0f};       //调节外环  使飞机有明显回正效果
// z轴角速度结构体 => 对应偏航角的内环
PID_Struct gyro_z_pid = {.Kp = -5.0f, .Ki = 0.0000f, .Kd = 0.0f};   //调节内环  阻碍飞机转动  



/**
 * @brief 根据陀螺仪测量的数据计算欧拉角
 *
 */
void App_flight_get_euler_angle(void)
{
    // 1. 使用MPU6050的硬件接口得到六轴数据
    Int_mpu6050_Get_Data(&gyro_accel_data);

    // 2. 对角速度进行低通滤波  => 后续采集数据的使用是即时性比较高的
    // 对准确性要求没那么高  但是一定要计算迅速
    // output = 加权系数 * last_output + (1 - 加权系数) * 本次测量值
    gyro_accel_data.gyro.x = Common_Filter_LowPass(gyro_accel_data.gyro.x, last_gyro.x);
    gyro_accel_data.gyro.y = Common_Filter_LowPass(gyro_accel_data.gyro.y, last_gyro.y);
    gyro_accel_data.gyro.z = Common_Filter_LowPass(gyro_accel_data.gyro.z, last_gyro.z);

    last_gyro.x = gyro_accel_data.gyro.x;
    last_gyro.y = gyro_accel_data.gyro.y;
    last_gyro.z = gyro_accel_data.gyro.z;

    // 先打印角速度数据
    // debug_printf(":%d,%d,%d\n", gyro_accel_data.gyro.x, gyro_accel_data.gyro.y, gyro_accel_data.gyro.z);

    // 3.对波动变化比较大的加速度 使用更高级的滤波算法   卡尔曼滤波
    gyro_accel_data.accel.x = Common_Filter_KalmanFilter(&kfs[0], gyro_accel_data.accel.x);
    gyro_accel_data.accel.y = Common_Filter_KalmanFilter(&kfs[1], gyro_accel_data.accel.y);
    gyro_accel_data.accel.z = Common_Filter_KalmanFilter(&kfs[2], gyro_accel_data.accel.z);

    // 打印加速度数据
    // debug_printf(":%d,%d,%d\n", gyro_accel_data.accel.x, gyro_accel_data.accel.y, gyro_accel_data.accel.z);

    // 4.使用互补结算计算欧拉角 => 优先使用加速度结算 => 俯仰角和横滚角能够使用
    // 使用互补解算计算欧拉角 =>优先使用加速度解算=>俯仰角和横滚角能够使用

    // euler_angle.pitch = atan2(gyro_accel_data.accel.x * 1.0, gyro_accel_data.accel.y) * 180.0 / 3.1415926;
    // euler_angle.roll = atan2(gyro_accel_data.accel.z * 1.0, gyro_accel_data.accel.y) * 180.0 / 3.1415926;

    // // 偏航角只能使用角速度积分计算
    // // 16位ADC的值转换为°/s  量程是±2000°/s
    // gyro_z_sum += (gyro_accel_data.gyro.z * 2000.0f / 32768.0f) * 0.006;
    // euler_angle.yaw = gyro_z_sum;

    // 也可以使用移植的四元数姿态解算
    Common_IMU_GetEulerAngle(&gyro_accel_data, &euler_angle, 0.006);

    // debug_printf(":%.2f,%.2f,%.2f\n", euler_angle.pitch, euler_angle.roll, euler_angle.yaw);
}

/**
 * @brief 根据欧拉角 计算出pid的目标值
 *
 */
void App_flight_pic_process(void)
{
    // 俯仰角
    // 1.传入目标值和测量值
    // 外环的目标角度 => 如果是平稳飞行 => 目标角度是0 => 如果需要遥控飞行 => 目标角度是遥控器的输入角度
    // 数值转换  remote.pit(0-1000,500是中间点) 控制范围为±10°/s
    pitch_pid.desire = (remote_data.pit - 500) / 50.0f;
    // 内环的测量值 => 当前俯仰角
    pitch_pid.measure = euler_angle.pitch;
    // 外环的测量值 => 当前y轴角速度 => 单位要保持一致
    gyro_y_pid.measure = gyro_accel_data.gyro.y * 2000.0f / 32768.0f;

    // 2. 计算pid的目标值
    Com_PID_Calc_Chain(&pitch_pid, &gyro_y_pid);

    // 先观察内环 => 角速度控制 => 目标为角速度为0
    //debug_printf(":%.2f,%.2f\n", gyro_y_pid.err, gyro_y_pid.output);


    // 横滚角
    // 1. 传入目标值和测量值
    // 外环的目标角度 => 如果是平稳飞行 => 目标角度是0 => 如果需要遥控飞行 => 目标角度是遥控器的输入角度
    rol_pid.desire = (remote_data.rol - 500) / 50.0f;
    // 内环的测量值 => 当前横滚角
    rol_pid.measure = euler_angle.rol;
    // 外环的测量值 => 当前x轴角速度 => 单位要保持一致
    gyro_x_pid.measure = gyro_accel_data.gyro.x * 2000.0f / 32768.0f;

    // 2. 计算pid的目标值
    Com_PID_Calc_Chain(&rol_pid, &gyro_x_pid);

    // 偏航角
    // 1. 传入目标值和测量值
    // 外环的目标角度 => 如果是平稳飞行 => 目标角度是0 => 如果需要遥控飞行 => 目标角度是遥控器的输入角度
    yaw_pid.desire = (remote_data.yaw - 500) / 50.0f;
    // 内环的测量值 => 当前偏航角
    yaw_pid.measure = euler_angle.yaw;
    // 外环的测量值 => 当前z轴角速度 => 单位要保持一致
    gyro_z_pid.measure = gyro_accel_data.gyro.z * 2000.0f / 32768.0f;

    // 2. 计算pid的目标值
    Com_PID_Calc_Chain(&yaw_pid, &gyro_z_pid);

}

/**
 * @brief 根据pid的目标值  设置电机的转速
 *
 */
void App_flight_set_motor(void)
{
    // 1. 首先判断当前飞机的状态
    switch (flight_state)
    {
    case FLIGHT_IDLE:
        // 进入加锁状态 => 需要将电机速度设置为0
        left_top_motor.speed = 0;
        left_bottom_motor.speed = 0;
        right_top_motor.speed = 0;
        right_bottom_motor.speed = 0;
        break;
    case FLIGHT_NORMAL:
        // 俯仰角 => 向前飞有角速度 => 负误差 => 需要一个向前飞的反馈效果 => 前两个电机转的慢 后两个电机转的快
        left_top_motor.speed = remote_data.thr - gyro_y_pid.output - gyro_x_pid.output + gyro_z_pid.output;
        left_bottom_motor.speed = remote_data.thr + gyro_y_pid.output - gyro_x_pid.output - gyro_z_pid.output;
        right_top_motor.speed = remote_data.thr - gyro_y_pid.output + gyro_x_pid.output - gyro_z_pid.output;
        right_bottom_motor.speed = remote_data.thr + gyro_y_pid.output + gyro_x_pid.output + gyro_z_pid.output;
        break;
    case FIX_HEIGHT:

        break;
    case FLIGHT_FAIL:

        break;
    default:
        break;
    }

    // 限制电机上限值
    left_top_motor.speed = Com_limit_speed(left_top_motor.speed, 600, 0);
    left_bottom_motor.speed = Com_limit_speed(left_bottom_motor.speed, 600, 0);
    right_top_motor.speed = Com_limit_speed(right_top_motor.speed, 600, 0);
    right_bottom_motor.speed = Com_limit_speed(right_bottom_motor.speed, 600, 0);

    // 安全限制 => 当前油门小于50时 => 强制将速度设置为0
    // if (remote_data.thr < 30.0f)
    // {
    //     left_top_motor.speed = 0;
    //     left_bottom_motor.speed = 0;
    //     right_top_motor.speed = 0;
    //     right_bottom_motor.speed = 0;
    // }

    // 2. 设置电机速度
    Int_motor_set_speed(&left_top_motor);
    Int_motor_set_speed(&left_bottom_motor);
    Int_motor_set_speed(&right_top_motor);
    Int_motor_set_speed(&right_bottom_motor);
}
