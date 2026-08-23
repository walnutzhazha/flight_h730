#include "App_receive_data.h"

// 遥控连接状态
extern Remote_Data remote_data;
// 飞机状态
extern Flight_State flight_state;
// 油门解锁状态
Thr_State thr_state = FREE;
// MAX状态进入时间
uint32_t max_enter_time = 0;
// MIN状态进入时间
uint32_t min_enter_time = 0;

uint8_t rx_buf[TX_PLOAD_WIDTH];
extern Remote_State remote_state;
uint8_t retry_count = 0;

/**
 * @brief 处理解锁指令
 *
 * @return uint8_t 0:解锁成功 1:解锁失败
 */
static uint8_t App_Process_unlock(void)
{
    // 1.考虑安全问题 => 解锁完成的最终状态应该是油门为0
    switch (thr_state)
    {
    case FREE:
        if (remote_data.thr >= 900)
        {
            // 2.进入MAX状态
            thr_state = MAX;
            // freeRTOS操作系统中以毫秒为单位计数的时间
            max_enter_time = xTaskGetTickCount();
        }
        break;
    case MAX:
        // 3.持续的时间应该是离开的时间减去进入的时间
        if(remote_data.thr < 900)
        {
            if(xTaskGetTickCount() - max_enter_time >= 1000)
            {
                // 4.油门保持最高状态超过1s => 进入LEAVE_MAX状态
                thr_state = LEAVE_MAX;
            }
            else
            {
                // 5.油门保持最高状态未超过1s => 退回free状态重新解锁
                thr_state = FREE;
            }
        }
        break;
    case LEAVE_MAX:
        // 6.油门回到0 => 进入MIN状态
        if(remote_data.thr <= 100)
        {
            thr_state = MIN;
            min_enter_time = xTaskGetTickCount();
        }
        break;
    case MIN:
        // 7.每次判断当前已经保持了多久
        if(xTaskGetTickCount() - min_enter_time <= 1000)
        {
            // 还不够1s
            if(remote_data.thr >= 100)
            {
                thr_state = FREE;
            }
        }
        else
        {
            // 8.油门保持超过1s => 进入UNLOCK状态
            thr_state = UNLOCK;
        }
        
        break;
    case UNLOCK:
        
        break;
    default:
        break;
    }
    if (thr_state == UNLOCK)
    {
        return 0;
    }
    return 1;
}

/**
 * @brief 接收遥控器发送的遥控数据  解析为结构体
 *
 * @return uint8_t 0:校验成功 是正常数据 1:没有接收到数据或者校验失败
 */
uint8_t App_Receive_Data(void)
{
    uint8_t rx_result;

    memset(rx_buf, 0, TX_PLOAD_WIDTH);
    rx_result = Int_SI24R1_RxPacket(rx_buf);

    if (rx_result != 0)
    {
        //debug_printf("No data received\n");
        return 1;
    }

    // 1.帧头校验
    if (rx_buf[0] != FRAME_HEADER_CHECK_1 || rx_buf[1] != FRAME_HEADER_CHECK_2 || rx_buf[2] != FRAME_HEADER_CHECK_3)
    {
        return 1;
    }

    // 2.帧尾校验
    uint32_t sum = 0;
    uint32_t sum_receive = 0;

    for (uint8_t i = 0; i < 13; i++)
    {
        sum += rx_buf[i];
    }
    // 高位在前
    sum_receive = rx_buf[13] << 24 | rx_buf[14] << 16 | rx_buf[15] << 8 | rx_buf[16];

    if (sum != sum_receive)
    {
        return 1;
    }

    // 3.解析数据
    remote_data.thr = rx_buf[3] << 8 | rx_buf[4];
    remote_data.yaw = rx_buf[5] << 8 | rx_buf[6];
    remote_data.pit = rx_buf[7] << 8 | rx_buf[8];
    remote_data.rol = rx_buf[9] << 8 | rx_buf[10];
    remote_data.shutdown = rx_buf[11];
    remote_data.fix_height = rx_buf[12];

    //debug_printf(":%d,%d,%d,%d,%d,%d\n", remote_data.thr, remote_data.yaw, remote_data.pit, remote_data.rol, remote_data.shutdown, remote_data.fix_height);
    return 0;
}

/**
 * @brief 处理遥控器连接状态
 *
 * @param ret 上一次数据的返回值 0:连接成功 1:连接失败或未连接
 */
void App_Process_Connect_State(uint8_t ret)
{
    if (ret == 0)
    {
        // 接收数据成功一次即为连接成功
        // 此处使用的全局变量 只有当前一个地方会修改 LED灯控任务是读取使用
        remote_state = REMOTE_CONNECTED;
        retry_count = 0;
    }
    else if (ret == 1)
    {
        // 接收数据失败 即为连接失败
        retry_count++;
        if (retry_count >= MAX_RETRY_TIMES)
        {
            remote_state = REMOTE_DISCONNECTED;
            retry_count = 0;
        }
    }
}

/**
 * @brief 处理飞机的飞行状态
 *
 */
void App_Process_Flight_State(void)
{
    // 使用状态机逻辑实现
    // 1.轮询调用判断当前所处的状态
    switch (flight_state)
    {
    case FLIGHT_IDLE:
        if (App_Process_unlock() == 0)
        {
            flight_state = FLIGHT_NORMAL;
            // 每次解锁成功后 需要将解锁状态重置
            thr_state = FREE;
        }
        break;
    case FLIGHT_NORMAL:
        if (remote_data.fix_height == 1)
        {
            flight_state = FIX_HEIGHT;
            remote_data.fix_height = 0;
        }
        if (remote_state == REMOTE_DISCONNECTED)
        {
            flight_state = FLIGHT_FAIL;
        }
        break;
    case FIX_HEIGHT:
        if (remote_data.fix_height == 1)
        {
            flight_state = FLIGHT_NORMAL;
            remote_data.fix_height = 0;
        }
        break;
    case FLIGHT_FAIL:
        // 处理失联故障  缓慢停止电机
        // TO DO

        vTaskDelay(1);
        flight_state = FLIGHT_IDLE;
        
        break;
    default:
        break;
    }
}
