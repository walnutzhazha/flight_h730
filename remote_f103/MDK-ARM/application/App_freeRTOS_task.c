#include "App_freeRTOS_task.h"


// 电源任务
void power_task(void *args);
#define POWER_TASK_STACK_SIZE 128
#define POWER_TASK_PRIORITY 4
#define POWER_TASK_PERIOD 10000
TaskHandle_t power_task_handle = NULL;

// UART命令任务
static void uart_command_task(void *args);
#define UART_COMMAND_TASK_STACK_SIZE 128
#define UART_COMMAND_TASK_PRIORITY 1
#define UART_COMMAND_TASK_PERIOD_MS 10
TaskHandle_t uart_command_task_handle = NULL;

// 通讯任务
void comm_task(void *args);
#define COMM_TASK_STACK_SIZE 128
#define COMM_TASK_PRIORITY 3
#define COMM_TASK_PERIOD 6
TaskHandle_t comm_task_handle = NULL;

// 按键任务
void key_task(void *args);
#define KEY_TASK_STACK_SIZE 128
#define KEY_TASK_PRIORITY 2
#define KEY_TASK_PERIOD 20
TaskHandle_t key_task_handle = NULL;

// 摇杆任务
void joystick_task(void *args);
#define JOYSTICK_TASK_STACK_SIZE 128
#define JOYSTICK_TASK_PRIORITY 2
#define JOYSTICK_TASK_PERIOD 20
TaskHandle_t joystick_task_handle = NULL;

void App_freeRTOS_task_start(void)
{
    xTaskCreate(power_task, "power_task", POWER_TASK_STACK_SIZE, NULL, POWER_TASK_PRIORITY, &power_task_handle);
    xTaskCreate(uart_command_task, "uart_command_task", UART_COMMAND_TASK_STACK_SIZE, NULL, UART_COMMAND_TASK_PRIORITY, &uart_command_task_handle);
    xTaskCreate(comm_task, "comm_task", COMM_TASK_STACK_SIZE, NULL, COMM_TASK_PRIORITY, &comm_task_handle);
    xTaskCreate(key_task, "key_task", KEY_TASK_STACK_SIZE, NULL, KEY_TASK_PRIORITY, &key_task_handle);
    xTaskCreate(joystick_task, "joystick_task", JOYSTICK_TASK_STACK_SIZE, NULL, JOYSTICK_TASK_PRIORITY, &joystick_task_handle);

    vTaskStartScheduler();
}

void power_task(void *args)
{
    (void)args;
    TickType_t lastWakeTime = xTaskGetTickCount();
    while (1)
    {
        vTaskDelayUntil(&lastWakeTime, POWER_TASK_PERIOD);
        Int_tp4336_start();
    }
}

static void uart_command_task(void *args)
{
    (void)args;
    while (1)
    {
        if (USART1_ResetRequested())
        {
            NVIC_SystemReset();
        }
        vTaskDelay(pdMS_TO_TICKS(UART_COMMAND_TASK_PERIOD_MS));
    }
}

uint8_t comm_buff[TX_PLOAD_WIDTH] = {0};
void comm_task(void *args)
{
    (void)args;
    TickType_t lastWakeTime = xTaskGetTickCount();
    while (1)
    {
        // 将打包完成的数据发送到飞机
        App_transmit_data();
        vTaskDelayUntil(&lastWakeTime, COMM_TASK_PERIOD);
    }
}

void key_task(void *args)
{
    (void)args;
    TickType_t lastWakeTime = xTaskGetTickCount();
    while (1)
    {
        App_process_key_data();
        vTaskDelayUntil(&lastWakeTime, KEY_TASK_PERIOD);
    }
}

void joystick_task(void *args)
{
    (void)args;
    TickType_t lastWakeTime = xTaskGetTickCount();
    // 1.初始化摇杆
    Int_joystick_init();
    while (1)
    {
        App_process_joystick_data();
        vTaskDelayUntil(&lastWakeTime, JOYSTICK_TASK_PERIOD);
    }
}
