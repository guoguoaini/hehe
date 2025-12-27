
#include "lora.h"
#include "delay.h"
#include "string.h"
#include "stdio.h"
#include "timer.h"

#include "usart.h"	
#include "control.h"
#include "followfocus.h"
#include "dji_sdk.h"

u8	LoraTxBuf[64]={0xA5,0x02,0x04};
u8	LoraRxBuf[0xFF];
u8	LancRxBuf[10];
u8 	LoraRxBufLen;
u8  lanc_cntl_cam_flag=0;
u16 rs485_uart_time_cnt=0;
u16  rs485_i_RX=0;
u8 REC_ON_Flag,lora_recv_done=1,rs485_recv_done;

u8  Fr_offset=0;
u8 rs485_uart_time_flag=0;
u8 lora_senddata_daley=0;
lora_reg_cfg_type_t lora_reg; //配置lora寄存器
u8 lora_rev_flag=0;
//GPIO配置
void lora_GPIO_init()
{
	GPIO_InitTypeDef GPIO_InitStructure;
	
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);  //使能GPIOD时钟
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE);  //使能GPIOB时钟
	
	//控制脚lora模式管脚M0
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_1; 					//GPIO
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;		   	//复用功能
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;	  //速度50MHz
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;		  //推挽复用输出
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;			//
	GPIO_Init(GPIOC, &GPIO_InitStructure);				   		//初始化
	//控制脚lora模式管脚M1
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0; 					//GPIO
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;		   	//复用功能
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;	  //速度50MHz
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;		  //推挽复用输出
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;			//
	GPIO_Init(GPIOC, &GPIO_InitStructure);				   		//初始化

	//指示灯
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_13 | GPIO_Pin_14; 					//GPIO
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;		   	//复用功能
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;	  //速度50MHz
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;		  //推挽复用输出
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;			//
	GPIO_Init(GPIOB, &GPIO_InitStructure);				   		//初始化
	
	Lora_M0_clr;
	Lora_M1_clr;//配置成传输模式

	//USART4端口配置
	GPIO_PinAFConfig(GPIOC, GPIO_PinSource10, GPIO_AF_UART4);
	GPIO_PinAFConfig(GPIOC, GPIO_PinSource11, GPIO_AF_UART4);
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10 | GPIO_Pin_11; //GPIOC10与GPIOC11
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;		   //复用功能
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;	   //速度50MHz
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;		   //推挽复用输出
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;		   //上拉
	GPIO_Init(GPIOC, &GPIO_InitStructure);				   //初始化PC10 PC11
	
	memset(&lora_reg,0,sizeof(lora_reg));//初始化结构体数据
}


//GPIO配置
void lora_E22_GPIO_init()
{
	GPIO_InitTypeDef GPIO_InitStructure;
	
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);  //使能GPIOC时钟
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);  //使能GPIOA时钟
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE);  //使能GPIOB时钟
	//控制脚lora模式管脚M0
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_7; 					//GPIO
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;		   	//复用功能
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;	  //速度50MHz
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;		  //推挽复用输出
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;			//
	GPIO_Init(GPIOB, &GPIO_InitStructure);				   		//初始化
	//控制脚lora模式管脚M1
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9; 					//GPIO
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;		   	//复用功能
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;	  //速度50MHz
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;		  //推挽复用输出
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;			//
	GPIO_Init(GPIOB, &GPIO_InitStructure);				   		//初始化
	
	Lora_E22_M0_clr;
	Lora_E22_M1_clr;//配置成传输模式
	
}
void lora_E28_GPIO_init()
{
	GPIO_InitTypeDef GPIO_InitStructure;
	//STARTGTIME_ 0322
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);  //使能GPIOC时钟
	
	//控制脚lora模式管脚M1
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0; 					//GPIO
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;		   	//复用功能
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;	  //速度50MHz
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;		  //推挽复用输出
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;			//
	GPIO_Init(GPIOC, &GPIO_InitStructure);				   		//初始化
	//控制脚lora模式管脚M0
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_1; 					//GPIO
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;		   	//复用功能
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;	  //速度50MHz
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;		  //推挽复用输出
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;			//
	GPIO_Init(GPIOC, &GPIO_InitStructure);				   		//初始化
	
	Lora_E28_M0_clr;
	Lora_E28_M1_clr;

	//USART4端口配置
	GPIO_PinAFConfig(GPIOC, GPIO_PinSource10, GPIO_AF_UART4);
	GPIO_PinAFConfig(GPIOC, GPIO_PinSource11, GPIO_AF_UART4);
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10 | GPIO_Pin_11; //GPIOC10与GPIOC11
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;		   //复用功能
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;	   //速度50MHz
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;		   //推挽复用输出
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;		   //上拉
	GPIO_Init(GPIOC, &GPIO_InitStructure);				   //初始化PC10 PC11
	
	memset(&lora_reg,0,sizeof(lora_reg));//初始化结构体数据
}

//修改模块波特率
void lora_baudrate_Change(uint32_t baudrate)		//修改模块串口波特率
{
	uint16_t Delay_Time;
	USART_InitTypeDef USART_InitStructure;
	Delay_Time=0;
	while((lora_reg.Uart_send_done==1)&& (++Delay_Time<500))delay_ms(1);//500ms超时
	delay_ms(5);
	USART_Cmd(UART4, DISABLE);//修改前先关闭
	
	USART_InitStructure.USART_BaudRate = baudrate;									//波特率设置
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;						//字长为8位数据格式
	USART_InitStructure.USART_StopBits = USART_StopBits_1;							//一个停止位
	USART_InitStructure.USART_Parity = USART_Parity_No;								//无奇偶校验位
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None; //无硬件数据流控制
	USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;					//收发模式
	USART_Init(UART4, &USART_InitStructure);										//初始化串口
	
	USART_Cmd(UART4, ENABLE);//修改后开启
}

//修改E22模块波特率
void lora_E22_baudrate_Change(uint32_t baudrate)
{
	uint16_t Delay_Time;
	USART_InitTypeDef USART_InitStructure;
	Delay_Time=0;
	while((lora_reg.Uart_send_done==1)&& (++Delay_Time<500))delay_ms(1);//500ms超时
	delay_ms(5);
	USART_Cmd(USART6, DISABLE);//修改前先关闭
	
	USART_InitStructure.USART_BaudRate = baudrate;									//波特率设置
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;						//字长为8位数据格式
	USART_InitStructure.USART_StopBits = USART_StopBits_1;							//一个停止位
	USART_InitStructure.USART_Parity = USART_Parity_No;								//无奇偶校验位
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None; //无硬件数据流控制
	USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;					//收发模式
	USART_Init(USART6, &USART_InitStructure);										//初始化串口
	
	USART_Cmd(USART6, ENABLE);//修改后开启
}
//修改E28模块波特率
void lora_E28_baudrate_Change(uint32_t baudrate)
{
	uint16_t Delay_Time;
	USART_InitTypeDef USART_InitStructure;
	Delay_Time=0;
	while((lora_reg.Uart_send_done==1)&& (++Delay_Time<500))delay_ms(1);//500ms超时
	delay_ms(5);
	USART_Cmd(UART4, DISABLE);//修改前先关闭
	
	USART_InitStructure.USART_BaudRate = baudrate;									//波特率设置
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;						//字长为8位数据格式
	USART_InitStructure.USART_StopBits = USART_StopBits_1;							//一个停止位
	USART_InitStructure.USART_Parity = USART_Parity_No;								//无奇偶校验位
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None; //无硬件数据流控制
	USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;					//收发模式
	USART_Init(UART4, &USART_InitStructure);										//初始化串口
	
	USART_Cmd(UART4, ENABLE);//修改后开启
}

void lora_E22_init(uint32_t baudrate)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	USART_InitTypeDef USART_InitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;
	DMA_InitTypeDef DMA_InitStructure;

	RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART6, ENABLE); //使能USART1时钟

	//STARTGTIME_ 0322
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);  //使能GPIOB时钟
	

	//USART6端口配置
	GPIO_PinAFConfig(GPIOC, GPIO_PinSource6, GPIO_AF_USART6);
	GPIO_PinAFConfig(GPIOC, GPIO_PinSource7, GPIO_AF_USART6);
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_7; //GPIOC6与GPIOC7
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;		   //复用功能
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;	   //速度50MHz
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;		   //推挽复用输出
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;		   //上拉
	GPIO_Init(GPIOC, &GPIO_InitStructure);				   //初始化PC6 PC7

	//Usart6 NVIC 配置
	NVIC_InitStructure.NVIC_IRQChannel = USART6_IRQn;		  //串口6中断通道
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = UART6_NVIC_IRQChannelPreemptionPriority ; //抢占优先级3
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = UART6_NVIC_IRQChannelSubPriority ;		  //子优先级3
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;			  //IRQ通道使能
	NVIC_Init(&NVIC_InitStructure);							  //根据指定的参数初始化VIC寄存器、

	//USART6 初始化设置
	USART_InitStructure.USART_BaudRate = baudrate;									//波特率设置
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;						//字长为8位数据格式
	USART_InitStructure.USART_StopBits = USART_StopBits_1;							//一个停止位
	USART_InitStructure.USART_Parity = USART_Parity_No;								//无奇偶校验位
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None; //无硬件数据流控制
	USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;					//收发模式
	USART_Init(USART6, &USART_InitStructure);										//初始化串口6

	/*  配置DMA中断优先级 */
	NVIC_InitStructure.NVIC_IRQChannel = DMA2_Stream6_IRQn;
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = UART6_DMA_TX_NVIC_IRQChannelPreemptionPriority ;
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = UART6_DMA_TX_NVIC_IRQChannelSubPriority ;
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
	NVIC_Init(&NVIC_InitStructure);

	/* 配置 DMA Stream ,配置Uart6_Tx */
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_DMA2, ENABLE); //DMA2时钟使能
	DMA_DeInit(DMA2_Stream6);
	DMA_InitStructure.DMA_Channel = DMA_Channel_5;							//通道选择
	DMA_InitStructure.DMA_PeripheralBaseAddr = (u32)(&(USART6->DR));		//DMA外设地址
	DMA_InitStructure.DMA_Memory0BaseAddr = (u32)LoraTxBuf;					//DMA 存储器0地址
	DMA_InitStructure.DMA_DIR = DMA_DIR_MemoryToPeripheral;					//存储器到外设模式
	DMA_InitStructure.DMA_BufferSize = sizeof(LoraTxBuf);									//数据传输量
	DMA_InitStructure.DMA_PeripheralInc = DMA_PeripheralInc_Disable;		//外设非增量模式
	DMA_InitStructure.DMA_MemoryInc = DMA_MemoryInc_Enable;					//存储器增量模式
	DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte; //外设数据长度:8位
	DMA_InitStructure.DMA_MemoryDataSize = DMA_MemoryDataSize_Byte;			//存储器数据长度:8位
	DMA_InitStructure.DMA_Mode = DMA_Mode_Normal;							// 使用普通模式
	DMA_InitStructure.DMA_Priority = DMA_Priority_VeryHigh;					//中等优先级
	DMA_InitStructure.DMA_FIFOMode = DMA_FIFOMode_Disable;
	DMA_InitStructure.DMA_FIFOThreshold = DMA_FIFOThreshold_Full;
	DMA_InitStructure.DMA_MemoryBurst = DMA_MemoryBurst_Single;			//存储器突发单次传输
	DMA_InitStructure.DMA_PeripheralBurst = DMA_PeripheralBurst_Single; //外设突发单次传输
	DMA_Init(DMA2_Stream6, &DMA_InitStructure);							//初始化DMA Stream
	DMA_ITConfig(DMA2_Stream6, DMA_IT_TC, ENABLE);						//使能DMA中断

	/* 配置 DMA Stream  ,配置Uart6_Rx*/
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_DMA2, ENABLE); //DMA2时钟使能
	DMA_DeInit(DMA2_Stream1);
	DMA_InitStructure.DMA_Channel = DMA_Channel_5;							//通道选择
	DMA_InitStructure.DMA_PeripheralBaseAddr = (u32)(&(USART6->DR));		//DMA外设地址
	DMA_InitStructure.DMA_Memory0BaseAddr = (u32)LoraRxBuf;					//DMA 存储器0地址
	DMA_InitStructure.DMA_DIR = DMA_DIR_PeripheralToMemory;					//存储器到外设模式
	DMA_InitStructure.DMA_BufferSize = sizeof(LoraRxBuf);		//数据传输量
	DMA_InitStructure.DMA_PeripheralInc = DMA_PeripheralInc_Disable;		//外设非增量模式
	DMA_InitStructure.DMA_MemoryInc = DMA_MemoryInc_Enable;					//存储器增量模式
	DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte; //外设数据长度:8位
	DMA_InitStructure.DMA_MemoryDataSize = DMA_MemoryDataSize_Byte;			//存储器数据长度:8位
	DMA_InitStructure.DMA_Mode = DMA_Mode_Normal;							// 使用普通模式
	DMA_InitStructure.DMA_Priority = DMA_Priority_VeryHigh;					//中等优先级
	DMA_InitStructure.DMA_FIFOMode = DMA_FIFOMode_Disable;
	DMA_InitStructure.DMA_FIFOThreshold = DMA_FIFOThreshold_HalfFull;
	DMA_InitStructure.DMA_MemoryBurst = DMA_MemoryBurst_Single;			//存储器突发单次传输
	DMA_InitStructure.DMA_PeripheralBurst = DMA_PeripheralBurst_Single; //外设突发单次传输
	DMA_Init(DMA2_Stream1, &DMA_InitStructure);
	DMA_Cmd(DMA2_Stream1, ENABLE);

	USART_DMACmd(USART6, USART_DMAReq_Tx, ENABLE); //采用DMA方式发送
	USART_DMACmd(USART6, USART_DMAReq_Rx, ENABLE); //采用DMA方式接收
	USART_ITConfig(USART6, USART_IT_IDLE, ENABLE);

	USART_Cmd(USART6, ENABLE); //使能串口6
	
}

void lora_init(uint32_t baudrate)
{
	USART_InitTypeDef USART_InitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;
	DMA_InitTypeDef DMA_InitStructure;

	RCC_APB1PeriphClockCmd(RCC_APB1Periph_UART4, ENABLE); //使能UART4时钟

	//Usart4 NVIC 配置
	NVIC_InitStructure.NVIC_IRQChannel = UART4_IRQn;		  //串口4中断通道
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = UART4_NVIC_IRQChannelPreemptionPriority; //抢占优先级3
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = UART4_NVIC_IRQChannelSubPriority;		  //子优先级3
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;			  //IRQ通道使能
	NVIC_Init(&NVIC_InitStructure);							  //根据指定的参数初始化VIC寄存器、

	//UART4 初始化设置
	USART_InitStructure.USART_BaudRate = baudrate;									//波特率设置
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;						//字长为8位数据格式
	USART_InitStructure.USART_StopBits = USART_StopBits_1;							//一个停止位
	USART_InitStructure.USART_Parity = USART_Parity_No;								//无奇偶校验位
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None; //无硬件数据流控制
	USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;					//收发模式
	USART_Init(UART4, &USART_InitStructure);										//初始化串口4

	/*  配置DMA中断优先级 */
	NVIC_InitStructure.NVIC_IRQChannel = DMA1_Stream4_IRQn;
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = UART4_DMA_TX_NVIC_IRQChannelPreemptionPriority;
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = UART4_DMA_TX_NVIC_IRQChannelSubPriority;
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE; 
	NVIC_Init(&NVIC_InitStructure);

	/* 配置 DMA Stream ,配置Uart4_Tx */
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_DMA1, ENABLE); //DMA1时钟使能
	DMA_DeInit(DMA1_Stream4);
	DMA_InitStructure.DMA_Channel = DMA_Channel_4;							//通道选择
	DMA_InitStructure.DMA_PeripheralBaseAddr = (u32)(&(UART4->DR));		//DMA外设地址
	DMA_InitStructure.DMA_Memory0BaseAddr = (u32)LoraTxBuf;						//DMA 存储器0地址
	DMA_InitStructure.DMA_DIR = DMA_DIR_MemoryToPeripheral;					//存储器到外设模式
	DMA_InitStructure.DMA_BufferSize = sizeof(LoraTxBuf);													//数据传输量
	DMA_InitStructure.DMA_PeripheralInc = DMA_PeripheralInc_Disable;			//外设非增量模式
	DMA_InitStructure.DMA_MemoryInc = DMA_MemoryInc_Enable;					//存储器增量模式
	DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte; //外设数据长度:8位
	DMA_InitStructure.DMA_MemoryDataSize = DMA_MemoryDataSize_Byte;			//存储器数据长度:8位
	DMA_InitStructure.DMA_Mode = DMA_Mode_Normal;							// 使用普通模式
	DMA_InitStructure.DMA_Priority = DMA_Priority_Medium;					//中等优先级
	DMA_InitStructure.DMA_FIFOMode = DMA_FIFOMode_Disable;
	DMA_InitStructure.DMA_FIFOThreshold = DMA_FIFOThreshold_Full;
	DMA_InitStructure.DMA_MemoryBurst = DMA_MemoryBurst_Single;			//存储器突发单次传输
	DMA_InitStructure.DMA_PeripheralBurst = DMA_PeripheralBurst_Single; //外设突发单次传输
	DMA_Init(DMA1_Stream4, &DMA_InitStructure);							//初始化DMA Stream
	DMA_ITConfig(DMA1_Stream4, DMA_IT_TC, ENABLE);						//使能DMA中断

	/* 配置 DMA Stream  ,配置Uart4_Rx*/
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_DMA1, ENABLE); //DMA2时钟使能
	DMA_DeInit(DMA1_Stream2);
	DMA_InitStructure.DMA_Channel = DMA_Channel_4;							//通道选择
	DMA_InitStructure.DMA_PeripheralBaseAddr = (u32)(&(UART4->DR));		//DMA外设地址
	DMA_InitStructure.DMA_Memory0BaseAddr = (u32)LoraRxBuf;					//DMA 存储器0地址
	DMA_InitStructure.DMA_DIR = DMA_DIR_PeripheralToMemory;					//存储器到外设模式
	DMA_InitStructure.DMA_BufferSize = sizeof(LoraRxBuf);						//数据传输量
	DMA_InitStructure.DMA_PeripheralInc = DMA_PeripheralInc_Disable;		//外设非增量模式
	DMA_InitStructure.DMA_MemoryInc = DMA_MemoryInc_Enable;					//存储器增量模式
	DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte; //外设数据长度:8位
	DMA_InitStructure.DMA_MemoryDataSize = DMA_MemoryDataSize_Byte;			//存储器数据长度:8位
	DMA_InitStructure.DMA_Mode = DMA_Mode_Normal;							// 使用循环模式
	DMA_InitStructure.DMA_Priority = DMA_Priority_Medium;					//中等优先级
	DMA_InitStructure.DMA_FIFOMode = DMA_FIFOMode_Disable;
	DMA_InitStructure.DMA_FIFOThreshold = DMA_FIFOThreshold_Full;
	DMA_InitStructure.DMA_MemoryBurst = DMA_MemoryBurst_Single;			//存储器突发单次传输
	DMA_InitStructure.DMA_PeripheralBurst = DMA_PeripheralBurst_Single; //外设突发单次传输
	DMA_Init(DMA1_Stream2, &DMA_InitStructure);
	DMA_Cmd(DMA1_Stream2, ENABLE);

	USART_DMACmd(UART4, USART_DMAReq_Tx, ENABLE); //采用DMA方式发送
	USART_DMACmd(UART4, USART_DMAReq_Rx, ENABLE); //采用DMA方式接收
	
	USART_ITConfig(UART4, USART_IT_IDLE, ENABLE);

	USART_Cmd(UART4, DISABLE); //使能串口4
}

void lora_E28_init(uint32_t baudrate)
{
	USART_InitTypeDef USART_InitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;
	DMA_InitTypeDef DMA_InitStructure;

	RCC_APB1PeriphClockCmd(RCC_APB1Periph_UART4, ENABLE); //使能UART4时钟

	//Usart4 NVIC 配置
	NVIC_InitStructure.NVIC_IRQChannel = UART4_IRQn;		  //串口4中断通道
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = UART4_NVIC_IRQChannelPreemptionPriority ; //抢占优先级2
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = UART4_NVIC_IRQChannelSubPriority ;		  //子优先级1
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;			  //IRQ通道使能
	NVIC_Init(&NVIC_InitStructure);							  //根据指定的参数初始化VIC寄存器、

	//UART4 初始化设置
	USART_InitStructure.USART_BaudRate = baudrate;									//波特率设置
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;						//字长为8位数据格式
	USART_InitStructure.USART_StopBits = USART_StopBits_1;							//一个停止位
	USART_InitStructure.USART_Parity = USART_Parity_No;								//无奇偶校验位
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None; //无硬件数据流控制
	USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;					//收发模式
	USART_Init(UART4, &USART_InitStructure);										//初始化串口4

	/*  配置DMA中断优先级 */
	NVIC_InitStructure.NVIC_IRQChannel = DMA1_Stream4_IRQn;
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = UART4_DMA_TX_NVIC_IRQChannelPreemptionPriority ;
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = UART4_DMA_TX_NVIC_IRQChannelSubPriority ;
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
	NVIC_Init(&NVIC_InitStructure);

	/* 配置 DMA Stream ,配置Uart4_Tx */
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_DMA1, ENABLE); //DMA1时钟使能
	DMA_DeInit(DMA1_Stream4);
	DMA_InitStructure.DMA_Channel = DMA_Channel_4;							//通道选择
	DMA_InitStructure.DMA_PeripheralBaseAddr = (u32)(&(UART4->DR));		//DMA外设地址
	DMA_InitStructure.DMA_Memory0BaseAddr = (u32)LoraTxBuf;					//DMA 存储器0地址
	DMA_InitStructure.DMA_DIR = DMA_DIR_MemoryToPeripheral;					//存储器到外设模式
	DMA_InitStructure.DMA_BufferSize = sizeof(LoraTxBuf);									//数据传输量
	DMA_InitStructure.DMA_PeripheralInc = DMA_PeripheralInc_Disable;		//外设非增量模式
	DMA_InitStructure.DMA_MemoryInc = DMA_MemoryInc_Enable;					//存储器增量模式
	DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte; //外设数据长度:8位
	DMA_InitStructure.DMA_MemoryDataSize = DMA_MemoryDataSize_Byte;			//存储器数据长度:8位
	DMA_InitStructure.DMA_Mode = DMA_Mode_Normal;							// 使用普通模式
	DMA_InitStructure.DMA_Priority = DMA_Priority_Medium;					//中等优先级
	DMA_InitStructure.DMA_FIFOMode = DMA_FIFOMode_Disable;
	DMA_InitStructure.DMA_FIFOThreshold = DMA_FIFOThreshold_Full;
	DMA_InitStructure.DMA_MemoryBurst = DMA_MemoryBurst_Single;			//存储器突发单次传输
	DMA_InitStructure.DMA_PeripheralBurst = DMA_PeripheralBurst_Single; //外设突发单次传输
	DMA_Init(DMA1_Stream4, &DMA_InitStructure);							//初始化DMA Stream
	DMA_ITConfig(DMA1_Stream4, DMA_IT_TC, ENABLE);						//使能DMA中断

	/* 配置 DMA Stream  ,配置Uart4_Rx*/
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_DMA1, ENABLE); //DMA2时钟使能
	DMA_DeInit(DMA1_Stream2);
	DMA_InitStructure.DMA_Channel = DMA_Channel_4;							//通道选择
	DMA_InitStructure.DMA_PeripheralBaseAddr = (u32)(&(UART4->DR));		//DMA外设地址
	DMA_InitStructure.DMA_Memory0BaseAddr = (u32)LancRxBuf;					//DMA 存储器0地址
	DMA_InitStructure.DMA_DIR = DMA_DIR_PeripheralToMemory;					//存储器到外设模式
	DMA_InitStructure.DMA_BufferSize = sizeof(LancRxBuf);		//数据传输量
	DMA_InitStructure.DMA_PeripheralInc = DMA_PeripheralInc_Disable;		//外设非增量模式
	DMA_InitStructure.DMA_MemoryInc = DMA_MemoryInc_Enable;					//存储器增量模式
	DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte; //外设数据长度:8位
	DMA_InitStructure.DMA_MemoryDataSize = DMA_MemoryDataSize_Byte;			//存储器数据长度:8位
	DMA_InitStructure.DMA_Mode = DMA_Mode_Normal;							// 使用循环模式
	DMA_InitStructure.DMA_Priority = DMA_Priority_Medium;					//中等优先级
	DMA_InitStructure.DMA_FIFOMode = DMA_FIFOMode_Disable;
	DMA_InitStructure.DMA_FIFOThreshold = DMA_FIFOThreshold_Full;
	DMA_InitStructure.DMA_MemoryBurst = DMA_MemoryBurst_Single;			//存储器突发单次传输
	DMA_InitStructure.DMA_PeripheralBurst = DMA_PeripheralBurst_Single; //外设突发单次传输
	DMA_Init(DMA1_Stream2, &DMA_InitStructure);
	DMA_Cmd(DMA1_Stream2, ENABLE);

	USART_DMACmd(UART4, USART_DMAReq_Tx, ENABLE); //采用DMA方式发送
	USART_DMACmd(UART4, USART_DMAReq_Rx, ENABLE); //采用DMA方式接收
	USART_ITConfig(UART4, USART_IT_IDLE, ENABLE);

	USART_Cmd(UART4, ENABLE); //使能串口4

}

void LOAR_DMA_tx(uint8_t *data,uint16_t size)  //DMA发送数据
{  
	unsigned int l_u16RetryCnt = 0;
	
	//这里区分是E22还是E28模块来选择发送的串口DMA
	//这里要区分是串口4还是串口6的Lora模块发送
	lora_reg.Uart_send_done=1;//正在发送数据
	memcpy(LoraTxBuf, data, size); //设置传输数据长度
	
	if(lora_reg.Lora_Change_Mode==0)//2.4G E28模块
	{
		l_u16RetryCnt = 0;
		DMA_Cmd(DMA1_Stream4, DISABLE); 
		while ((DMA_GetCmdStatus(DMA1_Stream4) != DISABLE) && (l_u16RetryCnt++ < 500));
		DMA_SetCurrDataCounter(DMA1_Stream4, size);
		DMA_Cmd(DMA1_Stream4, ENABLE); //打开DMA,开始发送
	}
	else //E22模块
	{
		l_u16RetryCnt = 0;
		DMA_Cmd(DMA2_Stream6, DISABLE); 
		while ((DMA_GetCmdStatus(DMA2_Stream6) != DISABLE) && (l_u16RetryCnt++ < 500));
		DMA_SetCurrDataCounter(DMA2_Stream6, size);
		DMA_Cmd(DMA2_Stream6, ENABLE); //打开DMA,开始发送
	}
	
} 
void DMA2_Stream6_IRQHandler(void) //DMA发送完成中断
{
	unsigned int times;
	
	if (DMA_GetITStatus(DMA2_Stream6, DMA_IT_TCIF6) != RESET)
	{
		DMA_ClearFlag(DMA2_Stream6, DMA_IT_TCIF6);
		while ((USART6->SR & 0X40) == 0)
		{
			times++;
			if(times > 0xFFFA) break;
		}
		DMA_Cmd(DMA2_Stream6, DISABLE);
		lora_reg.Uart_send_done=0;
			lora_reg.Uart_send_done=0;
				lora_reg.Uart_send_done=0;
				lora_reg.Uart_send_done=0;
				lora_reg.Uart_send_done=0;
				lora_reg.Uart_send_done=0;
				lora_reg.Uart_send_done=0;
				lora_reg.Uart_send_done=0;
				lora_reg.Uart_send_done=0;
				lora_reg.Uart_send_done=0;
		//for(int i=0;i<2;i++);
		//for(int i=0;i<2;i++);
		wait_rec_done =0;
	}
}

void DMA1_Stream4_IRQHandler(void) //DMA发送完成中断
{
	unsigned int times=0;	
	
	if (DMA_GetITStatus(DMA1_Stream4, DMA_IT_TCIF4) != RESET)
	{
		DMA_ClearFlag(DMA1_Stream4, DMA_IT_TCIF4);
		while ((UART4->SR & 0X40) == 0)
		{
			 times++;
			if(times > 0xFFFA) break;
		}
		DMA_Cmd(DMA1_Stream4, DISABLE);
		lora_reg.Uart_send_done=0;
			
		//USART_ClearFlag(UART4, USART_FLAG_TC); //清除发送完成标志	
		//USART_ClearFlag(UART4, USART_IT_TC);
		//USART_ITConfig(UART4, USART_IT_TC, ENABLE);
	}

}

unsigned char lora_check_locat(unsigned char *check_dat)
{
	unsigned char loop = 0;
	unsigned short len = sizeof(LoraRxBuf);
	unsigned char times = 0;
	unsigned char data_len = sizeof(lora_data_rx);
	for(loop=0;loop<len;loop++)
	{
		if( ( check_dat[loop]== 0xa5 ) || check_dat[loop]==0xa8/*分包发送指令头*/)
		{
			times++;
			if(times==1)break;
		}
		else ;
	}
	if(loop>=len)
		return 0xff;
	else 
		return loop;
}

unsigned int test[32];
unsigned char test_pos;
unsigned char locat = 0;
unsigned char data_ok = 0;
void lora_rx_data_handle(void)
{
	uint8_t BuffLen = 0;
	{	//数据处理
		if ( lora_reg.Reg_Comm_Flag == 0 )
		{
			
			locat = lora_check_locat(&LoraRxBuf[0]);	
			if( locat != 0xFF )
			{
				if( (LoraRxBuf[locat+0] == 0xA5)&& (LoraRxBuf[locat+2] != 0)&&(LoraRxBuf[locat+1]==gAddr) && Rx_Check_Sums(LoraRxBuf+locat,LoraRxBuf[locat+2]) )//接收到有效信号
				{
					if(Rx_Buf[locat+1] == 0x11||Rx_Buf[locat+2] == 0x11){	
						goto skip; //如果是僚机的信号或者反馈信号忽略
					}
					data_ok = 1;
					locat = 0;
																		
				}			
				else 	if(LoraRxBuf[locat]==0xA5 && (LoraRxBuf[locat+1]==(0x11+gAddr)) && (LoraRxBuf[locat+2] == 0x12) && Rx_Check_Sums((LoraRxBuf+locat),LoraRxBuf[locat+2]))//接收到有效信号
					{
						data_ok =0;
						lora_recv_done =1;	//接收到数据
						if(LoraRxBuf[10] == 0x01)
						{
							LoraRxBuf[10] =0;
							//xxx++;
							//if(xxx ==1)
								//wait_rec_done =0;
						}
						else 
						{
						}
						
//						if((LoraRxBuf[5]&0x40) == 0x40)
//						{
//							REC_ON_Flag =0;
//						//	wait_rec_done =2;
//							lora_data_tx.key.REC_led = 1;
//						}
//						else
//						{
//							
//							REC_ON_Flag =1;
//							wait_rec_done =0;
//							zhuanTxBuf[9] &=0xFE;
//							lora_data_tx.key.REC_led = 0;
//						}
						goto skip; //如果是僚机的信号或者反馈信号忽略
					}
//				if( LoraRxBuf[locat]==0xA5){
//					data_ok = 1;
//				}else{
//					package_receive_handle(LoraRxBuf+locat,LoraRxBuf[locat+2]);
//					if( package_receive_data.state == 0xFF ){
//						package_receive_data.state = 0;
//						memcpy(LoraRxBuf,package_receive_data.package_buf,package_receive_data.package_buf_len);
//						locat = 0;
//						data_ok = 1;
//					}
//				}
					
				if( data_ok == 1 )
				{

					{
						unsigned char passwd[2] = {0};
						passwd[0] = LoraRxBuf[locat+2]+LoraRxBuf[locat+17];
						passwd[1] = LoraRxBuf[locat+2]+LoraRxBuf[locat+18]+1;
						data_decryption(LoraRxBuf+locat+1,1,passwd,2);
					}
					
					if(LoraRxBuf[locat]==0xA5 && (LoraRxBuf[locat+1]==gAddr) && (LoraRxBuf[locat+2] != 0) && Rx_Check_Sums((LoraRxBuf+locat),LoraRxBuf[locat+2]) )//接收到有效信号
					{
						i_RX=0;//接收定时计数清零
						RX_on_flage=0;//信号正常清零
						RX_sec_time_on_flage=0;
						lora_rev_flag =1; 
						
						if( test_pos < 32 ){
							test[test_pos] = lora_reg.tick;
							test_pos++;
						}else{
							test_pos = test_pos;
						}
						
						lora_reg.Lora_Communication_Flag = 1;
						lora_reg.RS485_LED_FLASH = 0;//指示灯
						lora_reg.Lora_LED_FLASH = 1;//指示灯
						memcpy(&lora_data_rx,LoraRxBuf+locat,LoraRxBuf[locat+2]-1);
											
						SetPoint();
						DeletePoint();
								
						if(UE155.tx_stop_422_flag==0)
						{
							Process_Go_Point();
						}
						if(UE155.tx_stop_422_flag==0)//
						{
							if(run_stucture.run_auto==0||lora_data_rx.key.syn_flag==0)
							{
//								UE155_video_Control();
							}
						}
						if(UE155.tx_stop_422_flag==0)//
						{
							KEY_Control(); //
						}
						if(UE155.tx_stop_422_flag==0)//
						{
							if(Check_v_AD_chuange(Record_data.v_pan,lora_data_rx.ad_val.v_pan))//检测限速，用于云台单独运行
							{
								Record_data.v_pan=lora_data_rx.ad_val.v_pan;//记录
								v_pan_max=40*lora_data_rx.ad_val.v_pan/255+8;
							}
							if(Check_v_AD_chuange(Record_data.v_titl,lora_data_rx.ad_val.v_titl))
							{
								Record_data.v_titl=lora_data_rx.ad_val.v_titl;//记录
								v_titl_max=40*lora_data_rx.ad_val.v_titl/255+8;
							}
							if(Check_v_AD_chuange(Record_data.v_zoom,lora_data_rx.ad_val.v_zoom))//调速ZOOM
							{
								Record_data.v_zoom=lora_data_rx.ad_val.v_zoom;//记录
								v_zoom_max=40*lora_data_rx.ad_val.v_zoom/255+8;
							}
							
							if(run_stucture.run_auto==0||lora_data_rx.key.syn_flag==0)//自动运行或不关联时球机云台才能手动控制
							{
//								UE155_YG_Control();
							}
						}
						
//						//外置跟焦器
//						follow_focus_command();
//						if( lora_data_rx.follow_focus_state != 0 )	//给镜头板上的跟焦器使用
//						{
//							lora_data_tx.follow_focus_state = 0;
//							lora_data_tx.follow_focus_target_point = 0;
//							memset(lora_data_tx.follow_focus_go_point_time,0,sizeof(lora_data_tx.follow_focus_go_point_time));
//						}
						
						// 大疆稳定器数据更新
						DJI_SDK_TX.camera_stabilizer_control = 1;
						
						//dolly、pan、titl轴相同切换点
						point_switch_command();
						
				//		lora_senddata_daley=1;
						//lora_reg.is_send_done = 1;
						
						lora_data_tx.head = 0xA5;
						if( lora_data_tx.head == 0xA5){
							BuffLen = sizeof(lora_txdata_type_t);
							lora_data_tx.dlen=BuffLen;
							lora_data_tx.addr =gAddr;
							memcpy(LoraTxBuf,&lora_data_tx,BuffLen);
							LoraTxBuf[BuffLen-1]=Tx_Check_Sums(LoraTxBuf,BuffLen-1);
							if(lora_reg.init_ok == 1 ){
								LOAR_DMA_tx(LoraTxBuf,BuffLen);//Lora传输返回数据
								lora_data_tx.back_tmp=0;
							}
						}
					}
					else 	//	接收信息错误
					{
						i_RX=0;//接收定时计数清零
						RX_on_flage=0;//信号正常清零
					}
				}
				skip: ;
			}
			else	//接收信息错误
			{
				lora_data_rx.ad_val.dolly=127;
				lora_data_rx.ad_val.tower=127;
				lora_data_rx.ad_val.pan=127;//记录
				lora_data_rx.ad_val.titl=127;//记录
				
				i_RX=0;//接收定时计数清零
				RX_on_flage=0;//信号正常清零
				RX_sec_time_on_flage=0;
			}
		}
		else if(lora_reg.Reg_Comm_Flag==1)	//模块配置
		{

			lora_reg.Reg_Comm_Flag = 0;
			if(LoraRxBuf[0]==0xc0)//判断返回的数据
			{
				lora_reg.Config_Flag=1;
			}
			else if(LoraRxBuf[0]==0xc1)//判断返回的数据
			{
				lora_reg.Config_Flag=2;
			}else{
			}
		}
		else;
	}
	///数据处理结束///
}

void USART6_IRQHandler(void) //串口6中断服务程序
{
	if (USART_GetITStatus(USART6, USART_IT_IDLE) != RESET)
	{
		USART6->SR;
		USART6->DR;
		USART_ReceiveData(USART6);
		DMA_Cmd(DMA2_Stream1, DISABLE);
		
		lora_rx_data_handle();
		
		DMA_SetCurrDataCounter(DMA2_Stream1, sizeof(LoraRxBuf)); //重置接收
		USART_ClearFlag(USART6, USART_IT_IDLE);
		DMA_ClearFlag(DMA2_Stream1, DMA_IT_TCIF1);
		DMA_Cmd(DMA2_Stream1, ENABLE);
	}
}
/////////////////////////////////////////////////
//add by hwz 20230504
u8 check_BBC(unsigned char *data,unsigned char len)		
{
	u8 i=0;
	u8 BBC=0;
	
	for(i=0;i<len-3;i++)
	{
		BBC ^=data[i+1];
	}
	
	return BBC;
}

void lanc_rx_data_handle(void)
{
	u8 BBX=0;

	if(LancRxBuf[0] == 0xAA && LancRxBuf[5]==0xBB)
	{
		BBX = check_BBC(LancRxBuf,6);
		if(LancRxBuf[4] == BBX)			//校验正确
		{
			if(LancRxBuf[3] == 0x01)			//正在录像
			{
				lora_data_tx.key.REC_led = 0;
			}
			else if(LancRxBuf[3] == 0x02)
			{
				lora_data_tx.key.REC_led = 1;
			}
			else if(LancRxBuf[3] == 0x03)					//表示lanc板控制相机
			{
				lanc_cntl_cam_flag = 1;
			}
			else if(LancRxBuf[3] == 0x04)					//表示lanc板控制相机
			{
				lanc_cntl_cam_flag = 0;
			}
		}
	}	
}

void UART4_IRQHandler(void) //串口4中断服务程序
{
	
	if( USART_GetITStatus(UART4, USART_IT_TC) != RESET )
	{
		USART_ClearITPendingBit(UART4, USART_FLAG_TC);	//清除发送完成中断标志
		USART_ClearITPendingBit(UART4, USART_IT_TC);	//清除发送完成中断标志
		USART_ITConfig(UART4, USART_IT_TC, DISABLE);
		lora_reg.Uart_send_done=0;
	}
	
	if( USART_GetITStatus(UART4, USART_IT_IDLE) != RESET )
	{
		unsigned char locat = 0;
		UART4->SR;
		UART4->DR;
		USART_ReceiveData(UART4);
		DMA_Cmd(DMA1_Stream2, DISABLE);	/* 关闭DMA ，防止干扰 */
		
		lanc_rx_data_handle();
		//lora_rx_data_handle();
		
		/* 重新赋值计数值，必须大于等于最大可能接收到的数据帧数目 */
		DMA_SetCurrDataCounter(DMA1_Stream2, sizeof(LoraRxBuf)); 
		/* 再次打开DMA接收*/
		DMA_ClearFlag(DMA1_Stream2, DMA_IT_TCIF2);
		DMA_Cmd(DMA1_Stream2, ENABLE);
	}
}

unsigned char Frequency_Hopping_Module_Init(void)
{
	uint8_t re_code;
	uint16_t Delay_Time;
	unsigned char LoopSent = 0;

	lora_reg.Lora_Change_Mode=0;
	lora_reg.Config_Gpio_Check_Falg=1;//防止重复进入配置
	
	lora_baudrate_Change(9600);//先配置串口为9600
	Lora_M0_set;
	Lora_M1_set;

	delay_ms(5);//延时让lora进入内部模式
	
	//lora_address
	if(lora_reg.Lora_Change_Mode==0)
	{
		lora_reg.Config_Lora_TX_Date[0]=0xC0;//针头
		lora_reg.Config_Lora_TX_Date[1]=0xF0;//地址H
		lora_reg.Config_Lora_TX_Date[2]=0x33;//地址L	//0x11 CS200一体机     //0x22 CS200_PT云台版    //0x33 CS200稳定器版     //0xFF CS20稳定器版 
		lora_reg.Config_Lora_TX_Date[3]=0x39;
		lora_reg.Config_Lora_TX_Date[4]=0x04;					//0x0A CS200一体机     //0x08 CS200_PT云台版    //0x04 CS200稳定器版     //0x02 CS20稳定器版 
		lora_reg.Config_Lora_TX_Date[5]=0x40;
	}
	
	for(LoopSent =0;LoopSent<4;LoopSent++)
	{
		lora_reg.Reg_Comm_Flag=1;
		lora_reg.Config_Flag=0;
		LOAR_DMA_tx(&lora_reg.Config_Lora_TX_Date[0],6);//发送数据
		Delay_Time=0;
		while((lora_reg.Config_Flag==0)&& (++Delay_Time<500))delay_ms(1);//500ms超时
		if(lora_reg.Config_Flag==1)
			break;
		else ;
	}
	
	if(lora_reg.Config_Flag==1)
	{
		re_code=1;
		#ifdef DEBUG
			if(lora_reg.Lora_Change_Mode==0)
				Sent_Uart_Err(0x09,0,0);
			else 
				Sent_Uart_Err(0x0a,Fre,0);
		#endif
		
	}
	else if(lora_reg.Config_Flag==2)
	{
		re_code=0;
		#ifdef DEBUG
			if(lora_reg.Lora_Change_Mode==0)
				Sent_Uart_Err(0x07,0,0);
			else 
				Sent_Uart_Err(0x08,0,0);
		#endif
	}
	else if(Delay_Time>=500)
	{
		re_code=0;
		#ifdef DEBUG
			if(lora_reg.Lora_Change_Mode==0)
					Sent_Uart_Err(0x05,0,0);
			else 
				Sent_Uart_Err(0x06,0,0);
		#endif
	}
	//lora_reg.Config_Flag=0;
	lora_reg.Reg_Comm_Flag=0;
	
	delay_ms(5);
	
	lora_baudrate_Change(115200);//配置串口	
	
	delay_ms(5);
	
	Lora_M0_set;
	// Lora_M0_clr;
	Lora_M1_clr;//恢复通讯,跳频模式
	
	delay_ms(5);
	
	return re_code;
}

//配置Lora频率 
//Fr
//返回0 参数错误或者超时，返回1正确,可以判断lora_reg.Sent_Flag为0来确保发送完成
//这个函数只适用E22-900T30S
unsigned char Config_Lora_Fre(uint16_t Fre,uint8_t rate)
{
	unsigned char LoopSent = 0;
	unsigned char pos = 0,len = 0;
	uint8_t re_code;
	uint16_t Delay_Time;
	if(lora_reg.Lora_Change_Mode==0)//2.4G E28模块
	{
		lora_E28_baudrate_Change(9600);//先配置串口为9600
		Lora_E28_M0_set;
		Lora_E28_M1_set;
	}
	else 
	{
		lora_E22_baudrate_Change(9600);//先配置串口为9600
		Lora_E22_M0_clr;
		Lora_E22_M1_set;//M1=1 ,M0=0 下配置寄存器
	}
	
	utlisDelay(500);//延时让lora进入内部模式
	utlisDelay(500);//延时让lora进入内部模式
	utlisDelay(500);//延时让lora进入内部模式
	utlisDelay(500);//延时让lora进入内部模式
	utlisDelay(500);//延时让lora进入内部模式
	utlisDelay(500);//延时让lora进入内部模式
	utlisDelay(500);//延时让lora进入内部模式
	utlisDelay(500);//延时让lora进入内部模式
	utlisDelay(500);//延时让lora进入内部模式
	utlisDelay(500);//延时让lora进入内部模式
	
	
	
	if(lora_reg.Lora_Change_Mode==0)
	{
		lora_reg.Config_Lora_TX_Date[0]=0xC0;//针头
		lora_reg.Config_Lora_TX_Date[1]=0x12;//地址	
		lora_reg.Config_Lora_TX_Date[2]=0x34;				
		lora_reg.Config_Lora_TX_Date[3]=0x2B;//115200
		lora_reg.Config_Lora_TX_Date[4]=0x18;			
		lora_reg.Config_Lora_TX_Date[5]=0x04;
	}
	else
	{
		lora_reg.Config_Lora_TX_Date[pos++]=0xc0;//针头
		lora_reg.Config_Lora_TX_Date[pos++]=0x00;	//寄存器地址
		len = pos;
		lora_reg.Config_Lora_TX_Date[pos++]= len;//数据长度
		lora_reg.Config_Lora_TX_Date[pos++]= lora_reg.change_address.addh;
		lora_reg.Config_Lora_TX_Date[pos++]= lora_reg.change_address.addl;
		lora_reg.Config_Lora_TX_Date[pos++]= lora_reg.change_address.netid;
//			lora_reg.Config_Lora_TX_Date[pos++]= 3;					//changge by hwz
//			lora_reg.Config_Lora_TX_Date[pos++]= 3;
//			lora_reg.Config_Lora_TX_Date[pos++]= 3;
//		lora_reg.Config_Lora_TX_Date[pos++]=0xe0|(rate&0x07);//115200
		lora_reg.Config_Lora_TX_Date[pos++]=0xe0|((rate-1)&0x07);//115200					//chuange by hwz 20230413
		//lora_reg.Config_Lora_TX_Date[pos++]=0xC0;
		lora_reg.Config_Lora_TX_Date[pos++]=0x80;						//不再分包，一次发64个字节
		
		{
			if( lora_reg.change_address.frequency_band < 850 || lora_reg.change_address.frequency_band > 930 )
			{
				lora_reg.change_address.frequency_band = 930;
			}
			unsigned char tmp = 0;
				tmp = (lora_reg.change_address.frequency_band - 850)+Fr_offset;
			lora_reg.Config_Lora_TX_Date[pos++]=(unsigned char)tmp;
		}
		
		lora_reg.Config_Lora_TX_Date[pos++]=0x00;
		lora_reg.Config_Lora_TX_Date[pos++]=0x01;	//密钥
		lora_reg.Config_Lora_TX_Date[pos++]=0x02;	//密钥
	}

	if(lora_reg.Lora_Change_Mode==0)
	{
		for(LoopSent=0;LoopSent<4;LoopSent++)
		{
			lora_reg.Reg_Comm_Flag=1;
			lora_reg.Config_Flag=0;
			LOAR_DMA_tx(&lora_reg.Config_Lora_TX_Date[0],6);//发送数据
			Delay_Time=0;
			while((lora_reg.Config_Flag==0)&& (++Delay_Time<500))utlisDelay(100);//超时
			if(lora_reg.Config_Flag==1)
				break;
			else;
		}
	}
	else
	{
		for(LoopSent=0;LoopSent<4;LoopSent++)
		{
			lora_reg.Reg_Comm_Flag=1;
			lora_reg.Config_Flag=0;
			lora_reg.Config_Lora_TX_Date[len] = pos - 3;
			LOAR_DMA_tx(&lora_reg.Config_Lora_TX_Date[0],pos);//发送数据
			Delay_Time=0;
			while((lora_reg.Config_Flag==0)&& (++Delay_Time<500))utlisDelay(100);//超时
			if( lora_reg.Config_Flag == 2 ){
				break;
			}
			else;
		}
	}

	
	if(lora_reg.Config_Flag==1)
	{
		re_code=1;
	}
	else if(lora_reg.Config_Flag==2)
	{
		re_code=0;
	}
	else if(Delay_Time>=500)
	{
		re_code=0;
	}
	//lora_reg.Config_Flag=0;
	lora_reg.Reg_Comm_Flag=0;
	
	if(lora_reg.Lora_Change_Mode==0)
	{
		Lora_E28_M0_clr;
		Lora_E28_M1_clr;//恢复通讯
	}
	else 
	{
		Lora_E22_M0_clr;
		Lora_E22_M1_clr;//恢复通讯
	}
	utlisDelay(500);
		utlisDelay(500);//延时让lora进入内部模式
	utlisDelay(500);//延时让lora进入内部模式
	utlisDelay(500);//延时让lora进入内部模式
	utlisDelay(500);//延时让lora进入内部模式
	utlisDelay(500);//延时让lora进入内部模式
	utlisDelay(500);//延时让lora进入内部模式
	utlisDelay(500);//延时让lora进入内部模式
	utlisDelay(500);//延时让lora进入内部模式
	utlisDelay(500);//延时让lora进入内部模式
	utlisDelay(500);//延时让lora进入内部模式
	if(lora_reg.Lora_Change_Mode==0)//2.4G E28模块
		lora_E28_baudrate_Change(115200);//先配置串口为115200
	else 
		lora_E22_baudrate_Change(115200);//先配置串口为115200
	return re_code;
}

void check_dip_switch_fre(void)	//拨码开关切换频段或地址
{
	unsigned char switch_value = 0; 
	//拨码开关
	#if XT5
	if(  Read_Switch1 == 0 )
	{
		switch_value |= 0x01;
	}
	if(  Read_Switch2 == 0 )
	{
		switch_value |= 0x02;
	}
	if(  Read_Switch3 == 0 )
	{
		switch_value |= 0x04;
	}
	#endif
	
	//#if (FM6)
	if(  Read_Switch1 == 1 ){
		switch_value |= 0x06;
	}else{
	}
	
//	if(  Read_Switch1 == 0 ){
//		switch_value |= 0x02;
//	}else{
//	}
	
	if(  Read_Switch3 == 1 ){
		switch_value |= 0x01;
	}else{
	}
//	if(  Read_Switch3 == 0 ){
//		switch_value |= 0x04;
//	}else{
//	}
//	
//	if(  Read_Switch1 == 1 ){
//		switch_value |= 0x01;
//	}else{
//	}
//	
//	if(  Read_Switch2 == 0 ){
//		switch_value |= 0x02;
//	}else{
//	}
	//#endif
	
	#if (DJI)
	if(  Read_Switch1 == 1 ){
		switch_value |= 0x01;
	}else{
	}
	
	if(  Read_Switch2 == 1 ){
		switch_value |= 0x02;
	}else{
	}
	
	if(  Read_Switch3 == 1 ){
		switch_value |= 0x04;
	}else{
	}
	#endif
	
	#if FM36
	if( GPIO_ReadInputDataBit(GPIOA,GPIO_Pin_15) == 0 ){
		switch_value |= 0x01;
	}
	switch_value |= 0x02;
	switch_value |= 0x04;
	#endif
	
	if( switch_value != lora_reg.change_address.value ){
		
		lora_reg.change_address.value = switch_value;
		if( switch_value & 0x01 ){
			lora_reg.change_address.frequency_band = 921;
		}else{
			lora_reg.change_address.frequency_band = 901;
		}
		
		unsigned char addr_tmp = 0;
		addr_tmp = switch_value>>1;
		if( addr_tmp == 0 )
		{
			lora_reg.change_address.addh = 0;
			lora_reg.change_address.addl = 0;
			lora_reg.change_address.netid = 0;
		  Fr_offset=0;
			gAddr = 0x01;
		}
		else if( addr_tmp == 1)
		{
			lora_reg.change_address.addh = 1;
			lora_reg.change_address.addl = 1;
			lora_reg.change_address.netid = 1;
		  Fr_offset=0;
			gAddr = 0x02;
		}
		else if( addr_tmp == 2)
		{
			lora_reg.change_address.addh = 2;
			lora_reg.change_address.addl = 2;
			lora_reg.change_address.netid = 2 ;
		  Fr_offset=0;
			gAddr = 0x03;
		}
		else if( addr_tmp == 3)
		{
				lora_reg.change_address.addh = 3;
				lora_reg.change_address.addl= 3;
				lora_reg.change_address.netid = 3;	
				gAddr =0x04;
			if(lora_reg.change_address.frequency_band == 901)
			{
				Fr_offset=9;
			}
			else if(lora_reg.change_address.frequency_band == 921)
			{	
				Fr_offset=9;
			}
			
			#if FM36
			lora_reg.change_address.addh = 62;
			lora_reg.change_address.addl = 62;
			lora_reg.change_address.netid = 6;
			#endif
		}
		lora_reg.init_ok = 0; 
		lora_reg.change_address.state = 1;
		lora_reg.change_address.tick = lora_reg.tick;
	}
	/////////
}

//无线模块地址、频段配置
void lora_address_change_handle(void)
{
	if( lora_reg.change_address.state == 1)
	{
		lora_reg.change_address.tick = lora_reg.tick;
		if( lora_reg.change_address.frequency_band == 901 )
		{
			lora_reg.change_address.state = 2;
		}
		else if( lora_reg.change_address.frequency_band == 921 )
		{
			lora_reg.change_address.state = 3;
		}else{
			lora_reg.change_address.state = 0x10;
		}
	}		
	
	if( lora_reg.change_address.state == 2)
	{
		if( lora_reg.tick - lora_reg.change_address.tick > 50 )
		{
			lora_reg.Lora_Change_Mode=1;
			lora_reg.Config_Gpio_Check_Falg=2;		//防止重复配置
			Config_Lora_Fre(901,7);								//配置频率
			lora_reg.change_address.tick = lora_reg.tick;
			lora_reg.change_address.state = 0x10;
		}
	}
	
	if( lora_reg.change_address.state == 3)
	{
		if( lora_reg.tick - lora_reg.change_address.tick > 50 )
		{
			lora_reg.Lora_Change_Mode=2;
			lora_reg.Config_Gpio_Check_Falg=3;		//防止重复配置
			Config_Lora_Fre(921,7);								//配置频率
			lora_reg.change_address.tick = lora_reg.tick;
			lora_reg.change_address.state = 0x10;
		}
	}
	
	if( lora_reg.change_address.state == 0x10)
	{
		if( lora_reg.tick - lora_reg.change_address.tick > 1000 )
		{
			lora_reg.init_ok = 1;
			lora_reg.change_address.tick = lora_reg.tick;
			lora_reg.change_address.state = 0;
		}
	}
	
}

/////////////////////////////////////////////////////////////////////
//void Chcek_switch_Fre()	//判断按键选择不同模式
//{
//	if(((Read_Switch1==1)&&(Read_Switch2==1))&&(lora_reg.Config_Gpio_Check_Falg!=1))//11  E28 2.4G模块
//	{
//		delay_ms(50);
//		if(((Read_Switch1==1)&&(Read_Switch2==1))&&(lora_reg.Config_Gpio_Check_Falg!=1))//11
//		{
//			lora_reg.Lora_Change_Mode=0;
//			lora_reg.Config_Gpio_Check_Falg=1;//防止重复进入配置
//			// Config_Lora_Fre(0,5);//配置频率
//			Frequency_Hopping_Module_Init();
//		}
//	}
//	else 	
//	
//	if(((Read_Switch1==0)&&(Read_Switch2==1))&&(lora_reg.Config_Gpio_Check_Falg!=2))//10  E22 868频率
//	{
//		delay_ms(50);
//		if(((Read_Switch1==0)&&(Read_Switch2==1))&&(lora_reg.Config_Gpio_Check_Falg!=2))//10
//		{
//			lora_reg.Lora_Change_Mode=1;
//			lora_reg.Config_Gpio_Check_Falg=2;//防止重复进入配置
//			Config_Lora_Fre(868,5);//配置频率
//		}
//	}
//	else 	if(((Read_Switch1==1)&&(Read_Switch2==0))&&(lora_reg.Config_Gpio_Check_Falg!=3))//01   E22 915频率
//	{
//		delay_ms(50);
//		if(((Read_Switch1==1)&&(Read_Switch2==0))&&(lora_reg.Config_Gpio_Check_Falg!=3))//01
//		{
//			lora_reg.Lora_Change_Mode=2;
//			lora_reg.Config_Gpio_Check_Falg=3;//防止重复进入配置
//			Config_Lora_Fre(915,5);//配置频率
//		}
//	}
//	else 
//	{
//	}
//}

/////////////////////////////////////////////////////////////////////
//指示灯
unsigned char connect_times = 0;
void led_display_handle(void)
{


	if( lora_reg.RS485_Communication_Flag == 0 && lora_reg.Lora_Communication_Flag == 0 ){
		connect_times++;
		rs485_i_RX++;
	  if(rs485_uart_time_flag ==1)
			{  
				if(rs485_i_RX >=40)		//有线断开
				{
						//   	USART_Cmd(USART6, ENABLE);
							rs485_uart_time_flag=0;
					    rs485_i_RX =0;
				}
			}
	}else{
		connect_times = 0;
		if( lora_reg.RS485_Communication_Flag ){
			  lora_reg.RS485_Communication_Flag = 0;
			//	USART_Cmd(USART6, DISABLE);
			
			  rs485_uart_time_flag=1;
		}
		if( lora_reg.Lora_Communication_Flag ){
			lora_reg.Lora_Communication_Flag = 0;
		}
	}
	if( connect_times >= 12 ){
		connect_times = 0;
		lora_reg.RS485_LED_FLASH = 0;
		lora_reg.Lora_LED_FLASH = 0;
		GPIO_ResetBits(GPIOB,GPIO_Pin_13);
		GPIO_SetBits(GPIOB,GPIO_Pin_12);
	}

	
	if( lora_reg.RS485_LED_FLASH == 1 )//判断通讯成功就执行LED闪烁
	{
		GPIO_ResetBits(GPIOB,GPIO_Pin_12);
		GPIO_ToggleBits(GPIOB,GPIO_Pin_13);//IO翻转闪烁
		
	}
		
	if( lora_reg.Lora_LED_FLASH == 1 )//判断通讯成功就执行LED闪烁
	{
		GPIO_ResetBits(GPIOB,GPIO_Pin_13);
		GPIO_ToggleBits(GPIOB, GPIO_Pin_12);//IO翻转闪烁
	}
		
}	

/////////////////////////////////////////////////////////////////////
//分包收
unsigned char package_data_check(unsigned char *padta, unsigned char len)
{
	unsigned char checksum = 0, i;
	for (i = 0; i < len; i++) //0~17
	{
		checksum += padta[i];
	}
	return (checksum > 0 ? 0 : 1);
}

package_receive package_receive_data;
unsigned char package_buf_pos;
unsigned int rec_start = 0,rec_end = 0;
unsigned char package_receive_handle(void *d,unsigned char l)
{
	
	unsigned char *buf = d;
	
	unsigned char ok = 0;
	unsigned char pos = 0;
	unsigned char head = 0;
	unsigned char package_num = 0;
	unsigned char len = 0;
	unsigned char check = 0;
	
	if( !(package_data_check(buf,l)) ){
		package_receive_data.state = 0x10;
		return 0;
	}
	
	head = (*(buf+pos++));
	package_num = (*(buf+pos++));
	len = (*(buf+pos++)) - 4;
	check = (*(buf+pos++));
	check = check;
	
	if( head == 0xA8 ){
	}
	
	if( package_num == 0xFF ){
		ok = 1;
		rec_start = 0;
		rec_end++;
	}else if( package_num == 0 ){
		package_buf_pos = 0;
		package_receive_data.package_buf_len = 0;
		package_receive_data.state = 1;
		rec_start++;
		rec_end = 0;
	}else;

	if( package_receive_data.state == 1 ){
		memcpy(package_receive_data.package_buf+package_buf_pos,buf+pos,len);
		package_buf_pos += len;
		
		if(  package_buf_pos != (sizeof(lora_data_rx)+1) ){
			ok = 0;
		}
		
		if( ok ){
			package_receive_data.state = 0xFF;
			package_receive_data.package_buf_len = package_buf_pos;
		}
	}
	
	return 1;
}
///////////////////////////////////////////////////////////////////////

