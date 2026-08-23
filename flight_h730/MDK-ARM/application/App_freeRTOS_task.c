#include "App_freeRTOS_task.h"

// LED结构体
LED_Struct left_top_led = {LED1_GPIO_Port, LED1_Pin};
LED_Struct left_bottom_led = {LED2_GPIO_Port, LED2_Pin};
LED_Struct right_bottom_led = {LED3_GPIO_Port, LED3_Pin};
LED_Struct right_top_led = {LED4_GPIO_Port, LED4_Pin};

// 遥控状态
Remote_State remote_state = REMOTE_DISCONNECTED;
// 飞行状态
Flight_State flight_state = FLIGHT_IDLE;
// 扩展获取接收到的遥控数据
Remote_Data remote_data = {.thr = 0, .yaw = 500, .pit = 500, .rol = 500, .fix_height = 0, .shutdown = 0};

// 任务1：电源管理任务
void power_task(void *pvParameters);
#define POWER_STACK_SIZE 128    // 任务堆栈大小，最小推荐值128
#define POWER_PRIORITY 4        // 任务优先级，0-4，4为最高优先级
#define POWER_TASK_PERIOD 10000 // 任务周期，单位：ms
TaskHandle_t power_task_handle = NULL;

// 任务2：飞行任务
void flight_task(void *pvParameters);
#define FLIGHT_STACK_SIZE 128 // 任务堆栈大小，最小推荐值128
#define FLIGHT_PRIORITY 3     // 任务优先级，0-4，4为最高优先级
#define FLIGHT_TASK_PERIOD 6  // 任务周期，单位：ms
TaskHandle_t flight_task_handle = NULL;

// 任务3：LED任务
void led_task(void *pvParameters);
#define LED_STACK_SIZE 128  // 任务堆栈大小，最小推荐值128
#define LED_PRIORITY 1      // 任务优先级，0-4，4为最高优先级
#define LED_TASK_PERIOD 100 // 任务周期，单位：ms
TaskHandle_t led_task_handle = NULL;

// 任务4：通讯任务
void comm_task(void *pvParameters);
#define COMM_STACK_SIZE 128 // 任务堆栈大小，最小推荐值128
#define COMM_PRIORITY 2     // 任务优先级，0-4，4为最高优先级
#define COMM_TASK_PERIOD 6  // 任务周期，单位：ms
TaskHandle_t comm_task_handle = NULL;

void App_freeRTOS_task_start(void)
{
    // 1. 创建任务
    xTaskCreate(power_task, "power_task", POWER_STACK_SIZE, NULL, POWER_PRIORITY, &power_task_handle);
    xTaskCreate(flight_task, "flight_task", FLIGHT_STACK_SIZE, NULL, FLIGHT_PRIORITY, &flight_task_handle);
    xTaskCreate(led_task, "led_task", LED_STACK_SIZE, NULL, LED_PRIORITY, &led_task_handle);
    xTaskCreate(comm_task, "comm_task", COMM_STACK_SIZE, NULL, COMM_PRIORITY, &comm_task_handle);

    // 2. 启动任务调度器
    vTaskStartScheduler();
}

void power_task(void *pvParameters)
{
    TickType_t xLastWakeTime = xTaskGetTickCount(); // 获取当前系统时间
    while (1)
    {
        // vTaskDelayUntil(&xLastWakeTime, POWER_TASK_PERIOD);
        // Int_tp4336_start();

        // 使用直接任务通知的接收方法实现10s处理一次
        // 一直等任务通知 直到收到通知或者超时res = 1或者超时 res = 0
        uint32_t res = ulTaskNotifyTake(pdTRUE, POWER_TASK_PERIOD);
        if (res != 0)
        {
            Int_power_shutdown();
        }
        else
        {
            // 不需要关机 => 正常执行启动
            Int_tp4336_start();
        }
    }
}

void flight_task(void *pvParameters)
{
    TickType_t xLastWakeTime = xTaskGetTickCount(); // 获取当前系统时间
    App_flight_init();                              // 初始化MPU6050
    while (1)
    {
        // 1. 根据mpu6050测量的数据  姿态解算得到欧拉角
        App_flight_get_euler_angle();

        // 2. 根据当前的欧拉角  进行PID计算控制
        App_flight_pic_process();

        // 3. 根据pid的目标值  对电机进行控制
        App_flight_set_motor();

        vTaskDelayUntil(&xLastWakeTime, FLIGHT_TASK_PERIOD);
    }
}

void led_task(void *pvParameters)
{
    TickType_t xLastWakeTime = xTaskGetTickCount(); // 获取当前系统时间
    uint8_t led_count = 0;
    while (1)
    {
        led_count++;
        // 前两个灯显示遥控状态，后两个灯显示飞行状态
        // 1.判断当前连接状态
        if (remote_state == REMOTE_CONNECTED)
        {
            Int_led_On(&left_top_led);
            Int_led_On(&right_top_led);
        }
        else if (remote_state == REMOTE_DISCONNECTED)
        {
            Int_led_Off(&left_top_led);
            Int_led_Off(&right_top_led);
        }

        // 2.判断当前飞行状态
        if (flight_state == FLIGHT_IDLE)
        {
            // 2.1 空闲状态 灯慢闪 500ms亮 500ms灭
            if (led_count % 5 == 0)
            {
                Int_led_Toggle(&left_bottom_led);
                Int_led_Toggle(&right_bottom_led);
            }
        }
        else if (flight_state == FLIGHT_NORMAL)
        {
            // 2.2 正常状态 灯快闪 200ms亮 200ms灭
            if (led_count % 2 == 0)
            {
                Int_led_Toggle(&left_bottom_led);
                Int_led_Toggle(&right_bottom_led);
            }
        }
        else if (flight_state == FIX_HEIGHT)
        {
            Int_led_On(&left_bottom_led);
            Int_led_On(&right_bottom_led);
        }
        else if (flight_state == FLIGHT_FAIL)
        {
            Int_led_Off(&left_bottom_led);
            Int_led_Off(&right_bottom_led);
        }

        // 将led_count重置为0
        if (led_count == 10)
        {
            led_count = 0;
        }

        vTaskDelayUntil(&xLastWakeTime, LED_TASK_PERIOD);
    }
}

void comm_task(void *pvParameters)
{
    TickType_t xLastWakeTime = xTaskGetTickCount(); // 获取当前系统时间
    while (1)
    {
        // 1.接收数据
        uint8_t res = App_Receive_Data();
        // 2.根据接收数据的返回值 处理当前飞机的连接状态
        App_Process_Connect_State(res);

        // 3.处理关机指令
        if (remote_data.shutdown == 1)
        {
            // 使用Int_power_shutdown 关机  功能可以实现，但是项目结构比较奇怪
            // Int_power_shutdown();

            // 使用freeRTOS直接任务通知 => 通知电源任务 => 执行关机
            xTaskNotifyGive(power_task_handle);
        }

        // 4.处理飞机的飞行状态
        App_Process_Flight_State();

        vTaskDelayUntil(&xLastWakeTime, COMM_TASK_PERIOD);
    }
}
