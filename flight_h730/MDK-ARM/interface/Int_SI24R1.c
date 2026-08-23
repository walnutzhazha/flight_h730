#include "Int_SI24R1.h"

// 定义静态发送地址 发送地址与接收地址相同
uint8_t TX_ADDRESS[TX_ADR_WIDTH] = {0x0A, 0x01, 0x06, 0x0E, 0x01}; // 发送地址与接收地址相同
#define CHANNEL 40

// SPI读写一个字节函数 写入的字节是传入的参数 byte
// 返回值是读取到的字节
static uint8_t SPI_RW(uint8_t byte)
{
	uint8_t rx_data = 0;
	HAL_SPI_TransmitReceive(&hspi2, &byte, &rx_data, 1, 1000);
	return (rx_data);
}



/********************************************************
函数功能：写入寄存器值
入口参数：reg:寄存器地址 value:要写入的值(格式：SI24R1_WRITE_REG | reg)
返回  值：状态寄存器的值 status
*********************************************************/
uint8_t Int_SI24R1_Write_Reg(uint8_t reg, uint8_t value)
{
	uint8_t status;

	CSN_LOW;
	status = SPI_RW(reg);
	SPI_RW(value);
	CSN_HIGH;

	return (status);
}

/********************************************************
函数功能：写入寄存器值(多字节)
入口参数：reg:寄存器地址 (格式：SI24R1_WRITE_REG | reg)
		pBuf:写数据的首地址
		bytes:要写入的字节数
返回值：status
*********************************************************/
uint8_t Int_SI24R1_Write_Buf(uint8_t reg, const uint8_t *pBuf, uint8_t size)
{
	uint8_t status, byte_ctr;

	CSN_LOW;
	status = SPI_RW(reg);
	for (byte_ctr = 0; byte_ctr < size; byte_ctr++)
	{
		SPI_RW(*pBuf++);
	}

	CSN_HIGH;

	return (status);
}

/********************************************************
函数功能：读取寄存器值(单字节)
入口参数：reg:寄存器地址(格式：SI24R1_READ_REG | reg)
返回值：寄存器值
*********************************************************/
uint8_t Int_SI24R1_Read_Reg(uint8_t reg)
{
	uint8_t value;

	CSN_LOW;
	SPI_RW(reg);
	value = SPI_RW(0);
	CSN_HIGH;

	return (value);
}

static uint8_t Int_SI24R1_Read_Status(void)
{
	uint8_t status;

	CSN_LOW;
	status = SPI_RW(NOP);
	CSN_HIGH;

	return status;
}

/********************************************************
函数功能：读取寄存器值(多字节)
入口参数：reg:寄存器地址 (格式：SI24R1_READ_REG | reg)
		pBuf:要读取的字节数组 bytes:要读取的字节数
返回值：status
*********************************************************/
uint8_t Int_SI24R1_Read_Buf(uint8_t reg, uint8_t *pBuf, uint8_t size)
{
	uint8_t status, byte_ctr;

	CSN_LOW;
	status = SPI_RW(reg);
	for (byte_ctr = 0; byte_ctr < size; byte_ctr++)
		pBuf[byte_ctr] = SPI_RW(0);
	CSN_HIGH;

	return (status);
}

/********************************************************
函数功能：SI24R1接收模式初始化
入口参数：无
返回值：无
*********************************************************/
void Int_SI24R1_RX_Mode(void)
{
	CE_LOW;
	Int_SI24R1_Write_Buf(SI24R1_WRITE_REG + RX_ADDR_P0, TX_ADDRESS, TX_ADR_WIDTH); // 接收设备接收通道0使用和发送设备相同的发送地址
	Int_SI24R1_Write_Reg(SI24R1_WRITE_REG + EN_AA, 0x01);						   // 使能接收通道0自动应答
	Int_SI24R1_Write_Reg(SI24R1_WRITE_REG + EN_RXADDR, 0x01);					   // 使能接收通道0
	Int_SI24R1_Write_Reg(SI24R1_WRITE_REG + RF_CH, CHANNEL);					   // 选择射频通道40
	Int_SI24R1_Write_Reg(SI24R1_WRITE_REG + RX_PW_P0, TX_PLOAD_WIDTH);			   // 接收通道0选择和发送通道相同有效数据宽度
	Int_SI24R1_Write_Reg(SI24R1_WRITE_REG + RF_SETUP, 0x06);					   // 数据传输率1Mbps，发射功率4dBm
	Int_SI24R1_Write_Reg(SI24R1_WRITE_REG + CONFIG, 0x0f);						   // CRC使能，16位CRC校验，上电，接收模式
	Int_SI24R1_Write_Reg(SI24R1_WRITE_REG + STATUS, 0xff);						   // 清除所有中断标志位
	CE_HIGH;																	   // 拉高CE启动接收设备
}

/********************************************************
函数功能：SI24R1发送模式初始化
入口参数：无
返回值：无
*********************************************************/
void Int_SI24R1_TX_Mode(void)
{
	CE_LOW;
	Int_SI24R1_Write_Buf(SI24R1_WRITE_REG + TX_ADDR, TX_ADDRESS, TX_ADR_WIDTH);	   // 发送地址
	Int_SI24R1_Write_Buf(SI24R1_WRITE_REG + RX_ADDR_P0, TX_ADDRESS, TX_ADR_WIDTH); // Ϊ��Ӧ������豸������ͨ��0��ַ�ͷ��͵�ַ��ͬ
	Int_SI24R1_Write_Reg(SI24R1_WRITE_REG + EN_AA, 0x01);						   // ʹ�ܽ���ͨ��0�Զ�Ӧ��
	Int_SI24R1_Write_Reg(SI24R1_WRITE_REG + EN_RXADDR, 0x01);					   // ʹ�ܽ���ͨ��0
	Int_SI24R1_Write_Reg(SI24R1_WRITE_REG + SETUP_RETR, 0x0a);					   // �Զ��ط���ʱ�ȴ�250us+86us���Զ��ط�10��
	Int_SI24R1_Write_Reg(SI24R1_WRITE_REG + RF_CH, CHANNEL);					   // ѡ����Ƶͨ��0x40
	Int_SI24R1_Write_Reg(SI24R1_WRITE_REG + RF_SETUP, 0x06);					   // 数据传输率1Mbps，发射功率4dBm
	Int_SI24R1_Write_Reg(SI24R1_WRITE_REG + CONFIG, 0x0e);						   // CRCʹ�ܣ�16λCRCУ�飬�ϵ�
	CE_HIGH;
}

/********************************************************
函数功能：读取接收数据  硬件直接接收数据保存到FIFO队列中
入口参数：rxbuf:接收数据存放首地址
返回值：0:接收到数据
		1:没有接收到数据
*********************************************************/
uint8_t Int_SI24R1_RxPacket(uint8_t *rxbuf)
{
	uint8_t state = Int_SI24R1_Read_Status();
	uint8_t fifo_status = Int_SI24R1_Read_Reg(SI24R1_READ_REG + FIFO_STATUS);

	if ((state & RX_DR) || ((fifo_status & 0x01U) == 0U)) // 接收到数据
	{
		Int_SI24R1_Read_Buf(RD_RX_PLOAD, rxbuf, TX_PLOAD_WIDTH); // 读取数据
		Int_SI24R1_Write_Reg(SI24R1_WRITE_REG + STATUS, RX_DR); // 清除RX_DR中断标志位
		return 0;
	}

	return 1; // 没有接收到数据
}

/********************************************************
函数功能：发送数据包
入口参数：txbuf:要发送到数据
返回值：	0：发送成功  1：发送失败
*********************************************************/
uint8_t Int_SI24R1_TxPacket(uint8_t *txbuf)
{
	uint8_t state;
	CE_LOW;													  // CE拉低，使能SI24R1配置
	Int_SI24R1_Write_Buf(WR_TX_PLOAD, txbuf, TX_PLOAD_WIDTH); // 写数据到TX FIFO寄存器，32个字节
	CE_HIGH;												  // CE置高，使能发送

	// while (IRQ == 1)
	// 	;										 // 等待发送完成

	state = Int_SI24R1_Read_Reg(STATUS); // 读取状态寄存器中的值
	while ((state & TX_DS) == 0 && (state & MAX_RT) == 0)
	{
		state = Int_SI24R1_Read_Reg(STATUS); // 读取状态寄存器中的值
		vTaskDelay(1); // 等待1ms
	}
	Int_SI24R1_Write_Reg(SI24R1_WRITE_REG + STATUS, state); // 清除TX_DS和MAX_RT中断标志位
	if (state & MAX_RT)										// 达到最大重试次数
	{
		Int_SI24R1_Write_Reg(FLUSH_TX, 0xff); // 清除TX FIFO寄存器
		return 1;
	}
	if (state & TX_DS) // 发送成功
	{
		return 0;
	}
	return 1; // 发送失败
}

uint8_t si24r1_rx_buff[TX_ADR_WIDTH] = {0};
/**
 * @brief 测试SI24R1是否正常工作
 *
 * @return uint8_t 0:正常 1:异常
 */
uint8_t Int_SI24R1_Check(void)
{
	// 1. 测试spi通信能否正常读写寄存器
	// 1.0 SI24R1芯片先读取一次 保证SPI正常之后再写入
	Int_SI24R1_Read_Buf(SI24R1_READ_REG + TX_ADDR, si24r1_rx_buff, TX_ADR_WIDTH);

	Int_SI24R1_Write_Buf(SI24R1_WRITE_REG + TX_ADDR, TX_ADDRESS, TX_ADR_WIDTH);
	
	// 读取同样的数据
	Int_SI24R1_Read_Buf(SI24R1_READ_REG + TX_ADDR, si24r1_rx_buff, TX_ADR_WIDTH);

	for(uint8_t i = 0; i < TX_ADR_WIDTH; i++)
	{
		if(si24r1_rx_buff[i] != TX_ADDRESS[i])
		{
			return 1;
		}
	}
	return 0;
}


/**
 * @brief 硬件接口层SI24R1初始化函数
 *
 */
void Int_SI24R1_Init(void)
{
	// 上电之后的芯片延时 >100ms 确保芯片稳定
	HAL_Delay(200);
	// 1.校验检测
	while(Int_SI24R1_Check() == 1)
	{
		// 每两次检测间隔10ms
		HAL_Delay(10);
	}
	// 设置默认状态为接收模式
	 Int_SI24R1_RX_Mode();
	 debug_printf("SI24R1_Init Success\n");
}
