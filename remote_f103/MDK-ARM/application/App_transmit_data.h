#ifndef __APP_TRANSMIT_DATA_H__
#define __APP_TRANSMIT_DATA_H__


#include "Com_debug.h"
#include "Int_SI24R1.h"
#include "App_process_data.h"
#include "FreeRTOS.h"
#include "task.h"


// 定义帧头校验的值
#define FRAME_HEADER_CHECK_1 'H'
#define FRAME_HEADER_CHECK_2 'J'
#define FRAME_HEADER_CHECK_3 'C'



/**
 * @brief 自动切换SI24R1模式并打包遥控数据发送到飞机
 *
 */
void App_transmit_data(void);

#endif /* __APP_TRANSMIT_DATA_H__ */
