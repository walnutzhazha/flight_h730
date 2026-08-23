#include "App_transmit_data.h"

extern Remote_Data remote_data;
uint8_t transmit_buff[TX_PLOAD_WIDTH] = {0};
/**
 * @brief 自动切换SI24R1模式并打包遥控数据发送到飞机
 *
 */
void App_transmit_data(void)
{
    // 调用SI24R1接口发送数据
    // 1.进入TX模式
    Int_SI24R1_TX_Mode();
    // 2.发送数据  唯一性和可靠性  
    // (1)帧头校验指定发送给对应的设备  唯一性
    // (2)发送数据的结尾 => 校验和(将发送的数据累加值添加到数据结尾)  => 可靠性

    uint32_t checksum = 0;
    // 数据本身10字节+帧头校验设置3字节+校验和4字节  总长度17字节
    transmit_buff[0] = FRAME_HEADER_CHECK_1;
    transmit_buff[1] = FRAME_HEADER_CHECK_2;
    transmit_buff[2] = FRAME_HEADER_CHECK_3;

    // 高8位在前
    transmit_buff[3] = (remote_data.thr >> 8) & 0xFF;
    transmit_buff[4] = remote_data.thr & 0xFF;

    transmit_buff[5] = (remote_data.yaw >> 8) & 0xFF;
    transmit_buff[6] = remote_data.yaw & 0xFF;

    transmit_buff[7] = (remote_data.pit >> 8) & 0xFF;
    transmit_buff[8] = remote_data.pit & 0xFF;

    transmit_buff[9] = (remote_data.rol >> 8) & 0xFF;
    transmit_buff[10] = remote_data.rol & 0xFF;

    // 关机和定高的值只有0或者1两种状态
    taskENTER_CRITICAL();
    transmit_buff[11] = remote_data.shutdown;
    remote_data.shutdown = 0;
    transmit_buff[12] = remote_data.fix_height;
    remote_data.fix_height = 0;
    taskEXIT_CRITICAL();

    // 校验和
    for(uint8_t i = 0; i < 13; i++)
    {
        checksum += transmit_buff[i];
    }
    // 高位在前
    transmit_buff[13] = (checksum >> 24) & 0xFF;
    transmit_buff[14] = (checksum >> 16) & 0xFF;
    transmit_buff[15] = (checksum >> 8) & 0xFF;
    transmit_buff[16] = checksum & 0xFF;

    Int_SI24R1_TxPacket(transmit_buff);
    debug_printf(":%d,%d,%d,%d,%d,%d\n", remote_data.thr, remote_data.yaw, remote_data.pit, remote_data.rol, remote_data.shutdown, remote_data.fix_height);

    // 3.恢复到RX模式
    Int_SI24R1_RX_Mode();
}

