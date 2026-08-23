#ifndef __APP_RECEIVE_DATA_H__
#define __APP_RECEIVE_DATA_H__

#include "Int_SI24R1.h"
#include "Com_config.h"


/**
 * @brief 接收遥控器发送的遥控数据  解析为结构体
 *
 * @return uint8_t 0:校验成功 是正常数据 1:没有接收到数据或者校验失败
 */
uint8_t App_Receive_Data(void);

/**
 * @brief 处理遥控器连接状态
 * 
 * @param ret 上一次数据的返回值 0:连接成功 1:连接失败或未连接
 */
void App_Process_Connect_State(uint8_t ret);

/**
 * @brief 处理飞机的飞行状态
 * 
 */
void App_Process_Flight_State(void);

// 定义帧头校验的值
#define FRAME_HEADER_CHECK_1 'H'
#define FRAME_HEADER_CHECK_2 'J'
#define FRAME_HEADER_CHECK_3 'C'

//最大重试次数
#define MAX_RETRY_TIMES 10

#endif
