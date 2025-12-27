#include <stdlib.h>
#include "servo_motor.h"
#include "timer.h"
#include "control.h"

#include "io.h" 
u8	Tx2_Buf[8];
u8  get_motor_status[8]={0x01,0x03,0x00,0x0A,0x00,0x0A,0xE5,0xCF};	
u8  motor_out[8]={0x01,0x06,0x00,0x01,0x00,0x01,0x19,0xCA};
u8	Rx2_Buf[Rx2_Buf_len]={0x00};
u8 Current_alarm;

u8  set_motorspeed2[8]={0x01,0x06,0x00,0x0A,0x00,0xC8,0xA8,0x5E};
u8  set_motorspeed1[8]={0x01,0x06,0x00,0x0A,0x00,0x82,0x29,0xA9};
u8  save_parnt[8]={0x01,0x06,0x00,0x14,0x00,0x01,0x08,0x0E};
u8  MOTOR_get_all[8]={0x01,0x03,0x00,0x00,0x00,0x1A,0xC4,0x01};
u8  modbus_enable[8]={0x01,0x06,0x00,0x00,0x00,0x01,0x0A,0x48};
u8  modbus_dis[8]={0x01,0x06,0x00,0x00,0x00,0x00,0xCA,0x89};

u8  motor_speed_now=0;

Auto_limit AutoLimit;

uint16_t CRC16_MudBus(uint8_t *puchMsg, uint8_t usDataLen);

void UART2_DMA_Tx_Init(void)
{
	NVIC_InitTypeDef NVIC_InitStructure;
	DMA_InitTypeDef DMA_InitStructure;

    /* 使能DMA2时钟 */
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_DMA1, ENABLE);

    /* 配置使用DMA发送数据 */
    DMA_DeInit(DMA1_Stream6 ); 

    DMA_InitStructure.DMA_Channel             = DMA_Channel_4;               	/* 配置DMA通道 */
    DMA_InitStructure.DMA_PeripheralBaseAddr  = (uint32_t)(&(USART2->DR));   	/* 目的 */
    DMA_InitStructure.DMA_Memory0BaseAddr     = (uint32_t)Tx2_Buf;             	/* 源 */
    DMA_InitStructure.DMA_DIR                 = DMA_DIR_MemoryToPeripheral;    	/* 方向 */
    DMA_InitStructure.DMA_BufferSize          = Rx2_Buf_len;            	/* 长度 */                  
    DMA_InitStructure.DMA_PeripheralInc       = DMA_PeripheralInc_Disable;    	/* 外设地址是否自增 */
    DMA_InitStructure.DMA_MemoryInc           = DMA_MemoryInc_Enable;         	/* 内存地址是否自增 */
    DMA_InitStructure.DMA_PeripheralDataSize  = DMA_MemoryDataSize_Byte;      	/* 目的数据带宽 */
    DMA_InitStructure.DMA_MemoryDataSize      = DMA_MemoryDataSize_Byte;      	/* 源数据宽度 */
    DMA_InitStructure.DMA_Mode                = DMA_Mode_Normal;              	/* 单次传输模式/循环传输模式 */
    DMA_InitStructure.DMA_Priority            = DMA_Priority_High;             	/* DMA优先级 */
    DMA_InitStructure.DMA_FIFOMode            = DMA_FIFOMode_Disable;          	/* FIFO模式/直接模式 */
    DMA_InitStructure.DMA_FIFOThreshold       = DMA_FIFOThreshold_HalfFull; 	/* FIFO大小 */
    DMA_InitStructure.DMA_MemoryBurst         = DMA_MemoryBurst_Single;       	/* 单次传输 */
    DMA_InitStructure.DMA_PeripheralBurst     = DMA_PeripheralBurst_Single;

    /* 配置DMA */
    DMA_Init(DMA1_Stream6, &DMA_InitStructure);

    /* 使能DMA中断 */
    DMA_ITConfig(DMA1_Stream6, DMA_IT_TC, ENABLE);
    

    /* 配置DMA中断优先级 */
    NVIC_InitStructure.NVIC_IRQChannel                   = DMA1_Stream6_IRQn;           
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 3 ;          
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 1 ; 
    NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    /* 使能DMA */    
    DMA_Cmd(DMA1_Stream6, DISABLE);
}


void UART2_DMA_Rx_Init(void)
{
    DMA_InitTypeDef DMA_InitStructure;
	
    /* 使能DMA时钟 */
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_DMA1, ENABLE);

    /* 配置使用DMA接收数据 */
    DMA_DeInit(DMA1_Stream5); 

    DMA_InitStructure.DMA_Channel             = DMA_Channel_4;               	/* 配置DMA通道 */
    DMA_InitStructure.DMA_PeripheralBaseAddr  = (uint32_t)(&(USART2->DR));   	/* 源 */
    DMA_InitStructure.DMA_Memory0BaseAddr     = (uint32_t)Rx2_Buf;         		/* 目的 */
    DMA_InitStructure.DMA_DIR                 = DMA_DIR_PeripheralToMemory; 	/* 方向 */
    DMA_InitStructure.DMA_BufferSize          = sizeof(Rx2_Buf);           								/* 长度 */                  
    DMA_InitStructure.DMA_PeripheralInc       = DMA_PeripheralInc_Disable;    /* 外设地址是否自增 */
    DMA_InitStructure.DMA_MemoryInc           = DMA_MemoryInc_Enable;         /* 内存地址是否自增 */
    DMA_InitStructure.DMA_PeripheralDataSize  = DMA_MemoryDataSize_Byte;      /* 目的数据带宽 */
    DMA_InitStructure.DMA_MemoryDataSize      = DMA_MemoryDataSize_Byte;      /* 源数据宽度 */
    DMA_InitStructure.DMA_Mode                = DMA_Mode_Circular;           	/* 单次传输模式/循环传输模式 */
    DMA_InitStructure.DMA_Priority            = DMA_Priority_VeryHigh;        /* DMA优先级 */
    DMA_InitStructure.DMA_FIFOMode            = DMA_FIFOMode_Disable;          /* FIFO模式/直接模式 */
    DMA_InitStructure.DMA_FIFOThreshold       = DMA_FIFOThreshold_HalfFull; 	/* FIFO大小 */
    DMA_InitStructure.DMA_MemoryBurst         = DMA_MemoryBurst_Single;       /* 单次传输 */
    DMA_InitStructure.DMA_PeripheralBurst     = DMA_PeripheralBurst_Single;
		
    /* 配置DMA */
    DMA_Init(DMA1_Stream5, &DMA_InitStructure);

	// 清除DMA所有标志
	DMA_ClearFlag(DMA1_Stream5,DMA_IT_TCIF1);  
	DMA_ITConfig(DMA1_Stream5, DMA_IT_TE, ENABLE);

	DMA_Cmd(DMA1_Stream5,ENABLE);
}



void uart_init2(uint32_t baudrate)
{
	//GPIO端口设置
	GPIO_InitTypeDef GPIO_InitStructure;
	USART_InitTypeDef USART_InitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;

	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA,ENABLE); //使能GPIOA时钟
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2,ENABLE);//使能USART2时钟
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC,ENABLE); //使能GPIOA时钟

	//串口3对应引脚复用映射
	GPIO_PinAFConfig(GPIOA,GPIO_PinSource2,GPIO_AF_USART2); //GPIOa2复用为USART2
	GPIO_PinAFConfig(GPIOA,GPIO_PinSource3,GPIO_AF_USART2); //GPIOa3复用为USART2

	////////////////485管脚接收发送使能/////////////////////////////
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_1; //GPIOB1
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;//复用功能
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;	//速度50MHz
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP; //推挽复用输出
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP; //上拉
	GPIO_Init(GPIOA,&GPIO_InitStructure); //

	//USART2端口配置
	GPIO_InitStructure.GPIO_Pin =GPIO_Pin_2; //GPIO			// TX
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;//复用功能
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;	//速度50MHz
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP; //推挽复用输出
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP; //上拉
	GPIO_Init(GPIOA,&GPIO_InitStructure); //初始化GPIOB10

	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_3; //GPIO		// RX
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;//复用功能
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;	//速度50MHz
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP; //推挽复用输出
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP; //上拉
	GPIO_Init(GPIOA,&GPIO_InitStructure); //初始化PD2

	//USART2 初始化设置
	USART_InitStructure.USART_BaudRate = baudrate;//波特率设置
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;//字长为8位数据格式
	USART_InitStructure.USART_StopBits = USART_StopBits_1;//2个停止位
	USART_InitStructure.USART_Parity = USART_Parity_No;//偶校验位
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;//无硬件数据流控制
	USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;	//收发模式
	USART_Init(USART2, &USART_InitStructure); //初始化串口3

	USART_Cmd(USART2, ENABLE);  //使能串口

	USART_ClearFlag(USART2, USART_FLAG_TC); //清除发送完成标志	
	while(USART_GetFlagStatus(USART2, USART_FLAG_TC) == RESET);	//等待空闲帧发送完成后再清零发送完成标志
	USART_ClearFlag(USART2, USART_FLAG_TC);	//清除发送完成标志

	//中断
	USART_ITConfig(USART2, USART_IT_TC,   DISABLE);
	USART_ITConfig(USART2, USART_IT_TXE,  DISABLE);  
	USART_ITConfig(USART2, USART_IT_RXNE, DISABLE);
	USART_ITConfig(USART2, USART_IT_IDLE, ENABLE);//开启接收空闲中断

	//USART2 NVIC 配置
	NVIC_InitStructure.NVIC_IRQChannel = USART2_IRQn;//串口1中断通道
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority= 3 ;//抢占优先级2
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 3 ;		//子优先级2
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;			//IRQ通道使能
	NVIC_Init(&NVIC_InitStructure);	//根据指定的参数初始化VIC寄存器

	USART_DMACmd(USART2, USART_DMAReq_Rx, ENABLE);
	USART_DMACmd(USART2, USART_DMAReq_Tx, ENABLE);

	UART2_DMA_Tx_Init();
	UART2_DMA_Rx_Init();

  SERVO_MOTOR_RS485_RX_EN;
}




//发送检测电机转态是否堵转查询
void motor_alarm_query(void)
{
		SERVO_MOTOR_RS485_TX_EN;
		memcpy(Tx2_Buf,get_motor_status,8);
    DMA_SetCurrDataCounter(DMA1_Stream6,8);  
    /* 打开DMA,开始发送 */  
    DMA_Cmd(DMA1_Stream6,ENABLE);
}

//电机输出使能
void motor_output_enable(void)
{
		SERVO_MOTOR_RS485_TX_EN;
		memcpy(Tx2_Buf,motor_out,8);
    DMA_SetCurrDataCounter(DMA1_Stream6,8);  
    /* 打开DMA,开始发送 */  
    DMA_Cmd(DMA1_Stream6,ENABLE);
}

//设置电子齿轮比1
void motor_set_speed1(void)
{
		SERVO_MOTOR_RS485_TX_EN;
		memcpy(Tx2_Buf,set_motorspeed1,8);
    DMA_SetCurrDataCounter(DMA1_Stream6,8);  
    /* 打开DMA,开始发送 */  
    DMA_Cmd(DMA1_Stream6,ENABLE);
}

//设置电子齿轮比1
void motor_modbus_enable(void)
{
		SERVO_MOTOR_RS485_TX_EN;
		memcpy(Tx2_Buf,modbus_enable,8);
    DMA_SetCurrDataCounter(DMA1_Stream6,8);  
    /* 打开DMA,开始发送 */  
    DMA_Cmd(DMA1_Stream6,ENABLE);
}

//设置电子齿轮比1
void motor_modbus_dis(void)
{
		SERVO_MOTOR_RS485_TX_EN;
		memcpy(Tx2_Buf,modbus_dis,8);
    DMA_SetCurrDataCounter(DMA1_Stream6,8);  
    /* 打开DMA,开始发送 */  
    DMA_Cmd(DMA1_Stream6,ENABLE);
}

//设置电子齿轮比1
void motor_set_speed2(void)
{
		SERVO_MOTOR_RS485_TX_EN;
		memcpy(Tx2_Buf,set_motorspeed2,8);
    DMA_SetCurrDataCounter(DMA1_Stream6,8);  
    /* 打开DMA,开始发送 */  
    DMA_Cmd(DMA1_Stream6,ENABLE);
}
//电机参数保存
void motor_save_param(void)
{
		SERVO_MOTOR_RS485_TX_EN;
		memcpy(Tx2_Buf,save_parnt,8);
    DMA_SetCurrDataCounter(DMA1_Stream6,8);  
    /* 打开DMA,开始发送 */  
    DMA_Cmd(DMA1_Stream6,ENABLE);
}
//电机参数保存
void motor_get_all_param(void)
{
		SERVO_MOTOR_RS485_TX_EN;
		memcpy(Tx2_Buf,MOTOR_get_all,8);
    DMA_SetCurrDataCounter(DMA1_Stream6,8);  
    /* 打开DMA,开始发送 */  
    DMA_Cmd(DMA1_Stream6,ENABLE);
}

void USART2_IRQHandler(void) //串口2中断服务程序
{
	if (USART_GetITStatus(USART2, USART_IT_IDLE) != RESET)
	{
		USART2->SR;
		USART2->DR;
		USART_ReceiveData(USART2);
		DMA_Cmd(DMA1_Stream5, DISABLE);
	//	USART_Cmd(USART2, DISABLE);  //使能串口
		

		u8 RX_Len = Rx2_Buf_len-DMA_GetCurrDataCounter(DMA1_Stream5);
		if(RX_Len==57){//验算数据长度
			u16 crc = CRC16_MudBus(Rx2_Buf,RX_Len-2);//验算CRC
			if( crc ==((Rx2_Buf[56]<<8)+Rx2_Buf[55]))//比较CRC
			{
				if(Rx2_Buf[31] !=0 || Rx2_Buf[32]!=0)
				{
					motor_output_enable();
					goto Motor_stall_now;
				}
				u16 servo_I=(Rx2_Buf[33]<<8)+Rx2_Buf[34];	//脉宽（功率百分比）
				if(servo_I/2>=AutoLimit.I_MAX ){//2000MA
					Current_alarm++;
					if(Current_alarm>=2){
						Motor_stall_now:		
						if(run_stucture.run_auto==0)
						{
								TIM_Cmd(TIM10, DISABLE);
								AutoLimit.MOTO_Stall_Flag=1;
								motor_output_enable();
								dolly.yg_on =0;
						}
						else if(run_stucture.run_auto==1)				//自动运行
						{
							if(abs(dolly.p1-dolly.position)>abs(dolly.p4-dolly.position))			//在B点碰到
							{
									run_stucture.i_auto_start = 0;
									dolly.p4 =dolly.position;
									run_stucture.At_PD=1;						//到达A点
									run_stucture.auto_start_flag=1; 
									run_stucture.go_p1_flag=1;
									run_stucture.syn_flag=1;
						}
						else																	//在A点碰到
						{
									run_stucture.i_auto_start = 0;
									dolly.p1 = dolly.position;
									run_stucture.At_PA=1;						//到达A点
									run_stucture.auto_start_flag=1; 
									run_stucture.go_p4_flag=1;
									run_stucture.syn_flag=1;
						}
					}
				}
			}
			else{
					Current_alarm=0;
			}
		}
	}
	else if(RX_Len== 8)
	{
		u16 crc = CRC16_MudBus(Rx2_Buf,RX_Len-2);//验算CRC
		if( crc ==((Rx2_Buf[7]<<8)+Rx2_Buf[6]))//比较CRC
		{
			if(Rx2_Buf[0]== 0x01 && Rx2_Buf[1]== 0x06&&Rx2_Buf[2]== 0x00&&Rx2_Buf[3]== 0x0A)
			{
				if(Rx2_Buf[5] == 0xc8 || Rx2_Buf[5] == 0x82)
				{
					AutoLimit.chuange_motor_speed_flag=1;
				}
			}
		}
		
		
	}
//	else if(RX_Len== 8)
//	{
//		if(Rx2_Buf[0]== 0x01 && Rx2_Buf[1]== 0x06&&Rx2_Buf[2]== 0x00&&Rx2_Buf[3]== 0x0A)
//		{
//			if(Rx2_Buf[5]== 0xc8)
//			{
//				motor_speed_now=0x02;
//			}
//			else if(Rx2_Buf[5]== 0x82)
//			{
//				motor_speed_now=0x01;
//			}
//		}
//	}
		DMA_SetCurrDataCounter(DMA1_Stream5, sizeof(Rx2_Buf)); //重置接收
		USART_ClearFlag(USART2, USART_IT_IDLE);
		DMA_ClearFlag(DMA1_Stream5, DMA_IT_TCIF4);
		DMA_Cmd(DMA1_Stream5, ENABLE);
		//USART_Cmd(USART2, ENABLE);  //使能串口

	}
}

void DMA1_Stream6_IRQHandler(void) //DMA发送完成中断
{
		unsigned int itime=0;
	if (DMA_GetITStatus(DMA1_Stream6, DMA_IT_TCIF6) != RESET)
	{
		DMA_ClearFlag(DMA1_Stream6, DMA_IT_TCIF6);
		while ((USART2->SR & 0X40) == 0)
		{
			itime++;
			if(itime > 0xFFFA) break;
		}
		DMA_Cmd(DMA1_Stream6, DISABLE);
		SERVO_MOTOR_RS485_RX_EN;
		//USART_ClearFlag(UART4, USART_FLAG_TC); //清除发送完成标志	
		//USART_ClearFlag(UART4, USART_IT_TC);
		//USART_ITConfig(UART4, USART_IT_TC, ENABLE);
	}

}

//* 函数名 :CRC16
//* 描述 : 计算CRC16
//* 输入 : puchMsg---数据地址,usDataLen---数据长度
//* 输出 : 校验值
//
uint16_t CRC16_MudBus(uint8_t *puchMsg, uint8_t usDataLen){
	
	uint16_t uCRC = 0xffff;//CRC寄存器
	
	for(uint8_t num=0;num<usDataLen;num++){
		uCRC = (*puchMsg++)^uCRC;//把数据与16位的CRC寄存器的低8位相异或，结果存放于CRC寄存器。
		for(uint8_t x=0;x<8;x++){	//循环8次
			if(uCRC&0x0001){	//判断最低位为：“1”
				uCRC = uCRC>>1;	//先右移
				uCRC = uCRC^0xA001;	//再与0xA001异或
			}else{	//判断最低位为：“0”
				uCRC = uCRC>>1;	//右移
			}
		}
	}
	return uCRC;//返回CRC校验值

}


