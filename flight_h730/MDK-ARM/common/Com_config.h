#ifndef __COM_CONFIG_H__
#define __COM_CONFIG_H__


#include "main.h"

// 遥控状态枚举
typedef enum
{
    REMOTE_CONNECTED = 0,
    REMOTE_DISCONNECTED,
}Remote_State;

// 飞行状态枚举
typedef enum
{
    FLIGHT_IDLE = 0,
    FLIGHT_NORMAL,
    FIX_HEIGHT,
    FLIGHT_FAIL,
}Flight_State;

// 油门解锁状态
typedef enum
{
    FREE = 0,
    MAX,
    LEAVE_MAX,
    MIN,
    UNLOCK,
}Thr_State;

typedef struct
{
    int16_t thr;
    int16_t yaw;
    int16_t pit;
    int16_t rol;
    uint8_t shutdown;   // 1:关机 0:不关机
    uint8_t fix_height; // 1:切换定高 0:不切换
} Remote_Data;

// 陀螺仪数据
typedef struct
{
    int16_t x;// 向左飞为正 横滚角
    int16_t y;// 向后飞为正 俯仰角
    int16_t z;// 逆时针转动为正 偏航角
} Gyro_Struct;

typedef struct
{
    int16_t x;//向后是加速度为正 
    int16_t y;//向左是加速度为正
    int16_t z;//向上加速度为正
} Accel_Struct;

typedef struct
{
    Gyro_Struct gyro;
    Accel_Struct accel;
} Gyro_Accel_Struct;

// 结算得到的欧拉角
typedef struct
{
    float yaw;
    float pitch;
    float rol;
} Euler_Struct;



#endif
