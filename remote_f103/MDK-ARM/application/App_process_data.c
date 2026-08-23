#include "App_process_data.h"

Joystick_Struct joystick = {0};
Remote_Data remote_data = {0};
int16_t key_pit_offset = 0;
int16_t key_rol_offset = 0;

// 记录摇杆偏移量
int16_t thr_offset = 0;
int16_t yaw_offset = 0;
int16_t pit_offset = 0;
int16_t rol_offset = 0;


// 校准摇杆函数
static void App_calibrate_joystick(void)
{
    // 零偏校准的逻辑就是减去零偏的值
    // 首先清空按键的微调值
    key_pit_offset = 0;
    key_rol_offset = 0;
    // 多次读取求平均值
    int16_t thr_sum = 0;
    int16_t yaw_sum = 0;
    int16_t pit_sum = 0;
    int16_t rol_sum = 0;
    for (uint8_t i = 0; i < 10; i++)
    {
        App_process_joystick_data();
        thr_sum += joystick.thr - 0;
        yaw_sum += joystick.yaw - 500;
        pit_sum += joystick.pit - 500;
        rol_sum += joystick.rol - 500;
        vTaskDelay(10);
    }
    // 零偏校准的偏移值没有累加的效果，会造成两次校准退回的情况
    thr_offset += thr_sum / 10;
    yaw_offset += yaw_sum / 10;
    pit_offset += pit_sum / 10;
    rol_offset += rol_sum / 10;
}



/**
 * @brief 处理按键数据
 *
 * @param key 对应键值
 *
 */
void App_process_key_data(void)
{
    Key_type key = Int_key_get();
    // 1.处理按键数据  如果进行摇杆校准  将按键的值调整为0
    if (key == KEY_UP)
    {
        key_pit_offset += 10; // 往前飞
    }
    else if (key == KEY_DOWN)
    {
        key_pit_offset -= 10; // 往后飞
    }
    else if (key == KEY_LEFT)
    {
        key_rol_offset -= 10; // 往左转
    }
    else if (key == KEY_RIGHT)
    {
        key_rol_offset += 10; // 往右转
    }
    else if (key == KEY_LEFT_X)
    {
        remote_data.shutdown = 1; // 关机
    }
    else if (key == KEY_RIGHT_X)
    {
        remote_data.fix_height = 1; // 固定高度
    }
    else if (key == KEY_RIGHT_X_LONG)
    {
        // 校准摇杆 => 写完摇杆之后再写校准
        // 触发校准之后 摇杆的值为thr为0,yaw为500,pit为500,rol为500
        App_calibrate_joystick();
    }
}

/**
 * @brief 处理摇杆数据  修正极性相位和标准值
 *
 */
void App_process_joystick_data(void)
{
    // 解决freeRTOS同优先级的任务切换问题
    // 使用临界区
    taskENTER_CRITICAL();

    // 1.获取摇杆监控的adc值
    Int_joystick_get(&joystick);

    // 2.处理范围和极性 想要使用的范围值0-1000 => ADC的范围是0-4095
    joystick.thr = 1000 - (joystick.thr * 1000 / 4095);
    joystick.yaw = 1000 - (joystick.yaw * 1000 / 4095);
    joystick.pit = 1000 - (joystick.pit * 1000 / 4095);
    joystick.rol = 1000 - (joystick.rol * 1000 / 4095);

    // 3.处理零偏校准
    joystick.thr -= thr_offset;
    joystick.yaw -= yaw_offset;
    joystick.pit -= pit_offset;
    joystick.rol -= rol_offset;

    // 4.处理按键微调数据
    joystick.pit += key_pit_offset;
    joystick.rol += key_rol_offset;

    // 5.超出范围  限制在0-1000
    joystick.thr = Com_limit(joystick.thr, 0, 1000);
    joystick.yaw = Com_limit(joystick.yaw, 0, 1000);
    joystick.pit = Com_limit(joystick.pit, 0, 1000);
    joystick.rol = Com_limit(joystick.rol, 0, 1000);

    // 6.退出临界区
    taskEXIT_CRITICAL();

    // 7.将摇杆数据赋值给remote_data
    remote_data.thr = joystick.thr;
    remote_data.yaw = joystick.yaw;
    remote_data.pit = joystick.pit;
    remote_data.rol = joystick.rol;

    // debug_printf(":%d,%d,%d,%d\n", joystick.thr, joystick.yaw, joystick.pit, joystick.rol);
}
