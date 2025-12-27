
#include "followfocus.h"
#include "stepper_motor_follow_focus.h"
#include "lora.h"	
#include "control.h"

u16 i_Rx3_Buf;

u8	Tx3_Buf[64] = {0xA5,0x00,0x01};
u8	Rx3_Buf[64];

void FollowFocus1_Data_Init(void){
	FollowFocus1.FollowFocusHandlerCommand = 0;
	FollowFocus1.CompleteSetP1Flag = 0;
	FollowFocus1.CompleteSetP2Flag = 0;
	FollowFocus1.CompleteSetP3Flag = 0;
	FollowFocus1.CompleteSetP4Flag = 0;
	FollowFocus1.SetP1Flag = 0;
	FollowFocus1.SetP2Flag = 0;
	FollowFocus1.SetP3Flag = 0;
	FollowFocus1.SetP4Flag = 0;
	FollowFocus1.ResetP1Flag = 0;
	FollowFocus1.ResetP2Flag = 0;
	FollowFocus1.ResetP3Flag = 0;
	FollowFocus1.ResetP4Flag = 0;
	FollowFocus1.GoP1Flag = 0;
	FollowFocus1.GoP2Flag = 0;
	FollowFocus1.GoP3Flag = 0;
	FollowFocus1.GoP4Flag = 0;
}

void FollowFocus_Data_Init(void)
{
	//数据初始化
	FollowFocus1.FollowFocusAddress[0] = 0x00;
	FollowFocus1.FollowFocusAddress[1] = 0x00;
	FollowFocus1.FollowFocusAngle = 0xFFFFFFFF;
	FollowFocus1.FollowFocusMaxAngle = 0xFFFFFFFF;
	FollowFocus1.FollowFocusMinAngle = 0xFFFFFFFF;	
	FollowFocus1.FollowFocusMinAngleFlag = 0;
	FollowFocus1.FollowFocusMaxAngleFlag = 0;
	FollowFocus1.FollowFocusMinAngleAndMaxAngleSetFlag = 0;
	FollowFocus1.FollowFocusMinAngleAndMaxAngleCommandFlag = 0;
	
	FollowFocus1_Data_Init();
}

void UART3_DMA_Tx_Init(void);
void UART3_DMA_Rx_Init(void);
void uart_init3(u32 bound)
{
	//GPIO端口设置
	GPIO_InitTypeDef GPIO_InitStructure;
	USART_InitTypeDef USART_InitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;

	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB,ENABLE); //使能GPIOB时钟
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3,ENABLE);//使能USART3时钟

	//串口3对应引脚复用映射
	GPIO_PinAFConfig(GPIOB,GPIO_PinSource10,GPIO_AF_USART3); //GPIOB10复用为USART3
	GPIO_PinAFConfig(GPIOB,GPIO_PinSource11,GPIO_AF_USART3); //GPIOB10复用为USART3

	////////////////485管脚接收发送使能/////////////////////////////
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_1; //GPIOB1
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;//复用功能
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;	//速度50MHz
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP; //推挽复用输出
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP; //上拉
	GPIO_Init(GPIOB,&GPIO_InitStructure); //

	//USART3端口配置
	GPIO_InitStructure.GPIO_Pin =GPIO_Pin_10; //GPIOB10			// TX
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;//复用功能
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;	//速度50MHz
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP; //推挽复用输出
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP; //上拉
	GPIO_Init(GPIOB,&GPIO_InitStructure); //初始化GPIOB10

	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_11; //GPIOB11		// RX
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;//复用功能
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;	//速度50MHz
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP; //推挽复用输出
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP; //上拉
	GPIO_Init(GPIOB,&GPIO_InitStructure); //初始化PD2

	//USART3 初始化设置
	USART_InitStructure.USART_BaudRate = bound;//波特率设置
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;//字长为8位数据格式
	USART_InitStructure.USART_StopBits = USART_StopBits_1;//2个停止位
	USART_InitStructure.USART_Parity = USART_Parity_No;//偶校验位
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;//无硬件数据流控制
	USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;	//收发模式
	USART_Init(USART3, &USART_InitStructure); //初始化串口3

	USART_Cmd(USART3, ENABLE);  //使能串口

	USART_ClearFlag(USART3, USART_FLAG_TC); //清除发送完成标志	
	while(USART_GetFlagStatus(USART3, USART_FLAG_TC) == RESET);	//等待空闲帧发送完成后再清零发送完成标志
	USART_ClearFlag(USART3, USART_FLAG_TC);	//清除发送完成标志

	//中断
	USART_ITConfig(USART3, USART_IT_TC,   DISABLE);
	USART_ITConfig(USART3, USART_IT_TXE,  DISABLE);  
	USART_ITConfig(USART3, USART_IT_RXNE, DISABLE);
	USART_ITConfig(USART3, USART_IT_IDLE, ENABLE);//开启接收空闲中断

	//Usart3 NVIC 配置
	NVIC_InitStructure.NVIC_IRQChannel = USART3_IRQn;//串口1中断通道
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority= UART3_NVIC_IRQChannelPreemptionPriority ;//抢占优先级2
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = UART3_NVIC_IRQChannelSubPriority ;		//子优先级2
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;			//IRQ通道使能
	NVIC_Init(&NVIC_InitStructure);	//根据指定的参数初始化VIC寄存器

	USART_DMACmd(USART3, USART_DMAReq_Rx, ENABLE);
	USART_DMACmd(USART3, USART_DMAReq_Tx, ENABLE);

	UART3_DMA_Tx_Init();
	UART3_DMA_Rx_Init();

	MOTOR_RS485_RX_EN;
	
#if FOLLOW_FOCUS_ENABLE
	// 无刷直流电机版
	gFollowFocusCommandFlag = 1;
	// FollowFocus1.FollowFocusTxFlag = 0;
	FollowFocus_Data_Init();
#endif
	
#if STEPPER_MOTOR_FOLLOW_FOCUS_ENABLE
	// 步进电机版
	strpper_motor_follow_Focus_data_init();
#endif

}

void UART3_DMA_Tx_Init(void)
{
	NVIC_InitTypeDef NVIC_InitStructure;
	DMA_InitTypeDef DMA_InitStructure;

    /* 使能DMA2时钟 */
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_DMA1, ENABLE);

    /* 配置使用DMA发送数据 */
    DMA_DeInit(DMA1_Stream3); 

    DMA_InitStructure.DMA_Channel             = DMA_Channel_4;               	/* 配置DMA通道 */
    DMA_InitStructure.DMA_PeripheralBaseAddr  = (uint32_t)(&(USART3->DR));   	/* 目的 */
    DMA_InitStructure.DMA_Memory0BaseAddr     = (uint32_t)Tx3_Buf;             	/* 源 */
    DMA_InitStructure.DMA_DIR                 = DMA_DIR_MemoryToPeripheral;    	/* 方向 */
    DMA_InitStructure.DMA_BufferSize          = sizeof(Tx3_Buf);            	/* 长度 */                  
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
    DMA_Init(DMA1_Stream3, &DMA_InitStructure);

    /* 使能DMA中断 */
    DMA_ITConfig(DMA1_Stream3, DMA_IT_TC, ENABLE);
    

    /* 配置DMA中断优先级 */
    NVIC_InitStructure.NVIC_IRQChannel                   = DMA1_Stream3_IRQn;           
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = UART3_DMA_TX_NVIC_IRQChannelPreemptionPriority ;          
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = UART3_DMA_TX_NVIC_IRQChannelSubPriority ; 
    NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    /* 使能DMA */    
    DMA_Cmd(DMA1_Stream3, DISABLE);
}


void UART3_DMA_Rx_Init(void)
{
    DMA_InitTypeDef DMA_InitStructure;
	
    /* 使能DMA时钟 */
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_DMA1, ENABLE);

    /* 配置使用DMA接收数据 */
    DMA_DeInit(DMA1_Stream1); 

    DMA_InitStructure.DMA_Channel             = DMA_Channel_4;               	/* 配置DMA通道 */
    DMA_InitStructure.DMA_PeripheralBaseAddr  = (uint32_t)(&(USART3->DR));   	/* 源 */
    DMA_InitStructure.DMA_Memory0BaseAddr     = (uint32_t)Rx3_Buf;         		/* 目的 */
    DMA_InitStructure.DMA_DIR                 = DMA_DIR_PeripheralToMemory; 	/* 方向 */
    DMA_InitStructure.DMA_BufferSize          = sizeof(Rx3_Buf);           								/* 长度 */                  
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
    DMA_Init(DMA1_Stream1, &DMA_InitStructure);

	// 清除DMA所有标志
	DMA_ClearFlag(DMA1_Stream1,DMA_IT_TCIF1);  
	DMA_ITConfig(DMA1_Stream1, DMA_IT_TE, ENABLE);

	DMA_Cmd(DMA1_Stream1,ENABLE);
}

/******************************************************************************/
unsigned char check_data(unsigned char *data,unsigned short int len)
{
	unsigned char check = 0;
	unsigned short int i = 0;
	for( i = 0; i < len; i++){
		check = check + (*(data + i));
	}
	return check;
}
//数据:  0xA5 ADDR1 ADDR2 CLA INS LEN1 LEN2 + (DATA + CHECK)
//LEN = DATA + CHECK
void DMA_tx3(unsigned char *data,unsigned short int size)  //DMA发送数据
{  
	unsigned int l_u16RetryCnt = 0;
	
	memcpy(Tx3_Buf,data,size);
	MOTOR_RS485_TX_EN;
	// DMA_ClearFlag(DMA1_Stream3,DMA_IT_TCIF3);  
	
	DMA_Cmd(DMA1_Stream3, DISABLE); 
	while ((DMA_GetCmdStatus(DMA1_Stream3) != DISABLE) && (l_u16RetryCnt++ < 500));
	/* 设置传输数据长度 */  
	DMA_SetCurrDataCounter(DMA1_Stream3,size);  
	/* 打开DMA,开始发送 */  
	DMA_Cmd(DMA1_Stream3,ENABLE);  
}

void DMA1_Stream3_IRQHandler(void) //DMA发送完成中断
{
	if(DMA_GetITStatus(DMA1_Stream3,DMA_IT_TCIF3) != RESET) 
	{
		/* 清除标志位 */
		DMA_ClearFlag(DMA1_Stream3,DMA_IT_TCIF3);  
					
		/* 关闭DMA */
		DMA_Cmd(DMA1_Stream3,DISABLE);
		
		USART_ClearFlag(USART3, USART_FLAG_TC); //清除发送完成标志	
		USART_ITConfig(USART3, USART_IT_TC, ENABLE);
		
		/* 确保最后一个字节发送成功 */
//		while ((USART3->SR & 0X40) == 0){};//等待串口无数据
//		MOTOR_RS485_RX_EN;
		
	}
}

struct	Focus_Motor_Control	FollowFocus1;
//数据:  0xA5 ADDR1 ADDR2 CLA INS LEN1 LEN2 + (DATA + CHECK)
//LEN = DATA + CHECK
void usaet3_data_send(unsigned char addr1,unsigned char addr2,unsigned char cla,unsigned char ins,unsigned char *data,unsigned short int size)
{
	unsigned char pos = 0;
	unsigned short int len = 0;
	unsigned char tmp[64];
	
	tmp[pos++] = 0xA5;
	tmp[pos++] = addr1;
	tmp[pos++] = addr2;
	tmp[pos++] = (cla);		// CLA
	tmp[pos++] = (ins);		// INS
	len = size+1;							// data+check
	tmp[pos++] = ((len&0xFF00) >> 8);						//长度
	tmp[pos++] = (len&0x00FF);	
	
	
	if(size == 0){
	}else{
		//data_encryption(data,size,FollowFocus1.FollowFocusAddress,2);
	}
	
	memcpy(&(tmp[pos]),data,size);
	tmp[pos + size] = check_data(data,size);		//校验

//	{
//		MOTOR_RS485_TX_EN;
//		unsigned int i = 0;
//		unsigned int lenTmp = pos+len;
//		for( i = 0; i < lenTmp; i++){
//			while((USART3->SR&0X40)==0);//循环发送,直到发送完毕   
//			USART3->DR = (u8) tmp[i];      
//		}
//		while((USART3->SR&0X40)==0);//循环发送,直到发送完毕   
//		MOTOR_RS485_RX_EN;
//	}
	if( FollowFocus1.tx.state == 0){
		DMA_tx3(tmp,pos+len);
		FollowFocus1.tx.state = 1;
		FollowFocus1.tx.tick = FollowFocus1.tick;
	}
}

#define HEAD			(0)
#define ADDR1			(1)
#define ADDR2			(2)
#define CLA				(3)
#define INS				(4)
#define LEN1			(5)
#define LEN2			(6)
#define DATA			(7)

#if FOLLOW_FOCUS_ENABLE
void USART3_IRQHandler(void)     //串口中断服务程序
{

	if(USART_GetITStatus(USART3, USART_IT_TC) != RESET)	//若有发送完成中断  
	{  
		USART_ClearITPendingBit(USART3, USART_FLAG_TC);	//清除发送完成中断标志
		USART_ClearITPendingBit(USART3, USART_IT_TC);	//清除发送完成中断标志
		USART_ITConfig(USART3, USART_IT_TC, DISABLE);
		MOTOR_RS485_RX_EN; //切换为RS485接收模式
	}
		
	if(USART_GetITStatus(USART3, USART_IT_RXNE) != RESET) 
	{
		if(i_Rx3_Buf>=sizeof(Rx3_Buf)-1)
		{
				i_Rx3_Buf=0;
		}
		else ;

		Rx3_Buf[i_Rx3_Buf++]=USART_ReceiveData(USART3);
		USART_ClearFlag(USART3, USART_IT_RXNE);
	}
	
	if(USART_GetITStatus(USART3, USART_IT_IDLE) != RESET)  //接收中断(接收到的数据必须是结尾)
	{
		unsigned char check = 0;
		unsigned char cla = 0;
		unsigned char ins = 0;
		unsigned int pos = 0;
		unsigned int allLEN = i_Rx3_Buf;
		unsigned char flag = 0;
		unsigned int DataLen = 0;
		
		USART3->SR;  
		USART3->DR;
		i_Rx3_Buf = 0;
		
		FollowFocus1.tx.state = 0;
		FollowFocus1.tx.tick = FollowFocus1.tick;
		FollowFocus1.FollowFocusTxErrorTime = 0;
		
		/* 关闭DMA ，防止干扰 */
		DMA_Cmd(DMA1_Stream1, DISABLE);  /* 暂时关闭dma，数据尚未处理 */ 
		
		/* 获取接收到的数据长度 单位为字节*/
		allLEN = sizeof(Rx3_Buf) - DMA_GetCurrDataCounter(DMA1_Stream1);
		
		if(Rx3_Buf[HEAD] != 0xA5){	// 帧头
			flag = 1;
			return;
		}
		
		if( (allLEN - 7) != ((Rx3_Buf[LEN1] << 8 | Rx3_Buf[LEN2])))
		{
			flag = 1;
			return;
		}
		check = check_data(Rx3_Buf+DATA,allLEN-8);
		if(check != Rx3_Buf[allLEN-1])
		{
			flag = 1;
			return;
		}
		DataLen = (Rx3_Buf[LEN1] << 8 | Rx3_Buf[LEN2]);
	
		if(Rx3_Buf[ADDR1] == FollowFocus1.FollowFocusAddress[0] && Rx3_Buf[ADDR2] == FollowFocus1.FollowFocusAddress[1] ){
			// FollowFocus1.FollowFocusTxErrorTime = 0;ss
			// data_decryption(Rx3_Buf+DATA,allLEN - 8,FollowFocus1.FollowFocusAddress,2);	 //解密
		}
		
		if(flag == 0){
			cla = Rx3_Buf[CLA];
			ins = Rx3_Buf[INS];
			
			if(cla == 0x89){	//写数据,回复9000说明操作成功
				switch(ins)
				{
						
					case 0x20:{		// 写入设备地址
						unsigned int len = Rx3_Buf[DATA+pos++];
						unsigned char res = Rx3_Buf[DATA+pos++];
						if(Rx3_Buf[LEN2 + DataLen - 2] != 0x90 && Rx3_Buf[LEN2 + DataLen - 1] != 0x00){
							break;
						}
						
						if(len == 0x01){
							if(res == 0x01){
								FollowFocus1.FollowFocusAddress[0] = 0xde;
								FollowFocus1.FollowFocusAddress[1] = 0x01;
							}else{
							}
						}else{
						}
						
					}break;
					
					case 0x15:{		// 写入绝对位置
						
						if( Rx3_Buf[LEN2 + DataLen - 2] & 0x90){
							FollowFocus1.follow_focus_calibration_state = Rx3_Buf[LEN2 + DataLen - 2]&0x03;
						}else{
							FollowFocus1.follow_focus_calibration_state = 0x01;
							break;
						}
						if(Rx3_Buf[LEN2 + DataLen - 1] != 0x00){
							break;
						}
						
					}break;
						
					case 0xCA:{		// 写入目标角度
						unsigned int len = Rx3_Buf[DATA+pos++];
						
						if(Rx3_Buf[LEN2 + DataLen - 2] != 0x90 && Rx3_Buf[LEN2 + DataLen - 1] != 0x00){
							break;
						}
						
					}break;
					
					case 0xA1:{		// 同步转动
						unsigned int len = Rx3_Buf[DATA+pos++];
						
						if(Rx3_Buf[LEN2 + DataLen - 2] != 0x90 && Rx3_Buf[LEN2 + DataLen - 1] != 0x00){
							break;
						}
						
					}break;
					
					case 0xA2:{		// 寻找限位点功能
						unsigned int len = Rx3_Buf[DATA+pos++];
						
						if(Rx3_Buf[LEN2 + DataLen - 2] != 0x90 && Rx3_Buf[LEN2 + DataLen - 1] != 0x00){
							break;
						}
						
					}break;
					
					case 0xC1:{		// 设置预置点1
						unsigned int len = Rx3_Buf[DATA+pos++];
						
						if(Rx3_Buf[LEN2 + DataLen - 2] != 0x90 && Rx3_Buf[LEN2 + DataLen - 1] != 0x00){
							break;
						}
						
						FollowFocus1.FollowFocusAngle1 = ByteToFloat((Rx3_Buf+DATA+pos),len);	
						pos += len;
						FollowFocus1.CompleteSetP1Flag = 1;
						
						FollowFocus1.SetP1Flag = 0;
					}break;
					
					case 0xC2:{		// 设置预置点2
						unsigned int len = Rx3_Buf[DATA+pos++];
						
						if(Rx3_Buf[LEN2 + DataLen - 2] != 0x90 && Rx3_Buf[LEN2 + DataLen - 1] != 0x00){
							break;
						}
						
						FollowFocus1.FollowFocusAngle2 = ByteToFloat((Rx3_Buf+DATA+pos),len);	
						pos += len;
						FollowFocus1.CompleteSetP2Flag = 1;
						
						FollowFocus1.SetP2Flag = 0;
					}break;
					
					case 0xC3:{		// 设置预置点3
						unsigned int len = Rx3_Buf[DATA+pos++];
						
						if(Rx3_Buf[LEN2 + DataLen - 2] != 0x90 && Rx3_Buf[LEN2 + DataLen - 1] != 0x00){
							break;
						}
						
						FollowFocus1.FollowFocusAngle3 = ByteToFloat((Rx3_Buf+DATA+pos),len);	
						pos += len;
						FollowFocus1.CompleteSetP3Flag = 1;
						
						FollowFocus1.SetP3Flag = 0;
					}break;
					
					case 0xC4:{		// 设置预置点4
						unsigned int len = Rx3_Buf[DATA+pos++];
						
						if(Rx3_Buf[LEN2 + DataLen - 2] != 0x90 && Rx3_Buf[LEN2 + DataLen - 1] != 0x00){
							break;
						}
						
						FollowFocus1.FollowFocusAngle4 = ByteToFloat((Rx3_Buf+DATA+pos),len);	
						pos += len;
						FollowFocus1.CompleteSetP4Flag = 1;
						
						FollowFocus1.SetP4Flag = 0;
					}break;
					
					case 0xD0:{		// 运行停止
						unsigned int len = Rx3_Buf[DATA+pos++];
						
						if(Rx3_Buf[LEN2 + DataLen - 2] != 0x90 && Rx3_Buf[LEN2 + DataLen - 1] != 0x00){
							break;
						}
						
						FollowFocus1.GoPointStop = 0;
					}break;
					
					case 0xD1:{		// 运行到预设点1
						unsigned int len = Rx3_Buf[DATA+pos++];
						
						if(Rx3_Buf[LEN2 + DataLen - 2] != 0x90 && Rx3_Buf[LEN2 + DataLen - 1] != 0x00){
							break;
						}
						
						FollowFocus1.GoP1Flag = 0;
					}break;
						
					case 0xD2:{		// 运行到预设点2
						unsigned int len = Rx3_Buf[DATA+pos++];
						
						if(Rx3_Buf[LEN2 + DataLen - 2] != 0x90 && Rx3_Buf[LEN2 + DataLen - 1] != 0x00){
							break;
						}
						
						FollowFocus1.GoP2Flag = 0;
					}break;
					
					case 0xD3:{		// 运行到预设点3
						unsigned int len = Rx3_Buf[DATA+pos++];
						
						if(Rx3_Buf[LEN2 + DataLen - 2] != 0x90 && Rx3_Buf[LEN2 + DataLen - 1] != 0x00){
							break;
						}
						
						FollowFocus1.GoP3Flag = 0;
					}break;
					
					case 0xD4:{		// 运行到预设点4
						unsigned int len = Rx3_Buf[DATA+pos++];
						
						if(Rx3_Buf[LEN2 + DataLen - 2] != 0x90 && Rx3_Buf[LEN2 + DataLen - 1] != 0x00){
							break;
						}
						
						FollowFocus1.GoP4Flag = 0;
					}break;
					
					case 0xF1:{		// 限位点角度读取成功后下发确认指令
						unsigned int len = Rx3_Buf[DATA+pos++];
						
						if(Rx3_Buf[LEN2 + DataLen - 2] != 0x90 && Rx3_Buf[LEN2 + DataLen - 1] != 0x00){
							break;
						}
						
					}break;
					
					default:break;
				}
			}else if(cla == 0xB0){	//读数据
				switch(ins)
				{
					// 0xA5 0x00 0x01 0xB0 0xCA 0x00 0x00
					case 0x20:{		// 读取设备地址
						unsigned int len = Rx3_Buf[DATA+pos++];
						unsigned char addr1Tmp = Rx3_Buf[DATA+pos++];
						unsigned char addr2Tmp = Rx3_Buf[DATA+pos++];
						
						if( Rx3_Buf[LEN2 + DataLen - 2] & 0x90){
							FollowFocus1.follow_focus_calibration_state = Rx3_Buf[LEN2 + DataLen - 2]&0x03;
						}else{
							break;
						}
						if(Rx3_Buf[LEN2 + DataLen - 1] != 0x00){
							break;
						}
						
						if(addr1Tmp == 0xde && addr2Tmp == 0x01){
							if(FollowFocus1.FollowFocusAddress[0] == 0x00 && FollowFocus1.FollowFocusAddress[1] == 0x00){
								FollowFocus1.FollowFocusAddress[0] = addr1Tmp;
								FollowFocus1.FollowFocusAddress[1] = addr2Tmp;
								FollowFocus1.FollowFocusConectFlag = 1;
							}else{
							}
						}
					
					}break;
					
					case 0x10:{		// 读取是完成否校准
						unsigned int len = Rx3_Buf[DATA+pos++];
						
						if(Rx3_Buf[LEN2 + DataLen - 2] != 0x90 && Rx3_Buf[LEN2 + DataLen - 1] != 0x00){
							break;
						}
						// 0x01: 未校准		0x02: 校准中	0x03: 校准完成
						if(Rx3_Buf[ADDR1] == FollowFocus1.FollowFocusAddress[0] && Rx3_Buf[ADDR2] == FollowFocus1.FollowFocusAddress[1]){
							FollowFocus1.follow_focus_calibration_state = Rx3_Buf[DATA+pos++];
							if( FollowFocus1.follow_focus_calibration_state == 0x03 ){
								
							}
							if( FollowFocus1.follow_focus_calibration_state & 0x03){
								FollowFocus1.FollowFocusMinAngleAndMaxAngleSetFlag = 1;
							}
						}
						
					}break;
					
					
					case 0xCA:{		// 读取当前角度
						unsigned int len = Rx3_Buf[DATA+pos++];
						
						if(Rx3_Buf[LEN2 + DataLen - 2] != 0x90 && Rx3_Buf[LEN2 + DataLen - 1] != 0x00){
							break;
						}
						
						if(Rx3_Buf[ADDR1] == FollowFocus1.FollowFocusAddress[0] && Rx3_Buf[ADDR2] == FollowFocus1.FollowFocusAddress[1]){
							FollowFocus1.FollowFocusAngle = ByteToFloat((Rx3_Buf+DATA+pos),len);	
							pos += len;
						}

					}break;
					
					case 0xA2:{		// 寻找限位点完成
						unsigned int len = Rx3_Buf[DATA+pos++];
						
						if(Rx3_Buf[LEN2 + DataLen - 2] != 0x90 && Rx3_Buf[LEN2 + DataLen - 1] != 0x00){
							break;
						}
						
						if(Rx3_Buf[ADDR1] == FollowFocus1.FollowFocusAddress[0] && Rx3_Buf[ADDR2] == FollowFocus1.FollowFocusAddress[1]){
							// FollowFocus1.FollowFocusMinAngleAndMaxAngleSetFlag = Rx3_Buf[DATA];
							if(Rx3_Buf[DATA+pos++]){
								FollowFocus1.FollowFocusMinAngleAndMaxAngleSetFlag = 1;
								FollowFocus1.FollowFocusCommandFlag = 0;	// 指令完成
							}
						}
						
					}break;
					
					case 0xB1:{		// 读取限位点角度
						unsigned int len = Rx3_Buf[DATA+pos++];
						
						if(Rx3_Buf[LEN2 + DataLen - 2] != 0x90 && Rx3_Buf[LEN2 + DataLen - 1] != 0x00){
							break;
						}
						
						if(Rx3_Buf[ADDR1] == FollowFocus1.FollowFocusAddress[0] && Rx3_Buf[ADDR2] == FollowFocus1.FollowFocusAddress[1]){
							FollowFocus1.FollowFocusMinAngle = ByteToFloat((Rx3_Buf+DATA+pos),len);	
							pos += len;
							FollowFocus1.FollowFocusMinAngleFlag = 1;
						}
						
					}break;
					
					case 0xB2:{		// 读取限位点角度
						unsigned int len = Rx3_Buf[DATA+pos++];
						
						if(Rx3_Buf[LEN2 + DataLen - 2] != 0x90 && Rx3_Buf[LEN2 + DataLen - 1] != 0x00){
							break;
						}
						
						if(Rx3_Buf[ADDR1] == FollowFocus1.FollowFocusAddress[0] && Rx3_Buf[ADDR2] == FollowFocus1.FollowFocusAddress[1]){
							FollowFocus1.FollowFocusMaxAngle = ByteToFloat((Rx3_Buf+DATA+pos),len);	
							pos += len;
							FollowFocus1.FollowFocusMaxAngleFlag = 1;
						}
						
					}break;
					
					default:break;
				}
			}else{	//cla无设置
			}
		
		}else{	//数据错误或者回复的SW
		}
		
		/* 重新赋值计数值，必须大于等于最大可能接收到的数据帧数目 */
		DMA_SetCurrDataCounter(DMA1_Stream1,sizeof(Rx3_Buf));
		/* 再次打开DMA接收*/
		DMA_ClearFlag(DMA1_Stream3,DMA_IT_TCIF3);  
		DMA_Cmd(DMA1_Stream1, ENABLE);      
  }
} 

#endif

void FollowFocusGoPoint(unsigned char com,unsigned char addr1,unsigned char addr2,unsigned int AllTime,unsigned int IntervalTime)
{
	unsigned char dataTmpLen = 0;
	unsigned char dataTmp[32] = {0};
	
	dataTmp[dataTmpLen++] = 0x08;
	dataTmp[dataTmpLen++] = AllTime>>24;
	dataTmp[dataTmpLen++] = AllTime>>16;
	dataTmp[dataTmpLen++] = AllTime>>8;
	dataTmp[dataTmpLen++] = AllTime>>0;
	dataTmp[dataTmpLen++] = IntervalTime>>24;
	dataTmp[dataTmpLen++] = IntervalTime>>16;
	dataTmp[dataTmpLen++] = IntervalTime>>8;
	dataTmp[dataTmpLen++] = IntervalTime>>0;
	
	if(com == 0){
		usaet3_data_send(addr1,addr2,0x89,0xD0,dataTmp,dataTmpLen);
	}
	if(com == 1){
		usaet3_data_send(addr1,addr2,0x89,0xD1,dataTmp,dataTmpLen);
	}
	if(com == 2){
		usaet3_data_send(addr1,addr2,0x89,0xD2,dataTmp,dataTmpLen);
	}
	if(com == 3){
		usaet3_data_send(addr1,addr2,0x89,0xD3,dataTmp,dataTmpLen);
	}
	if(com == 4){
		usaet3_data_send(addr1,addr2,0x89,0xD4,dataTmp,dataTmpLen);
	}
	
}

//预置点设置与取消
void follow_focus_point_set_or_reset(void)
{
	if(lora_data_rx.is_set_PLEFT && run_stucture.set_left_flag ){
		FollowFocus1.SetP1Flag = 1;
	}
	if(lora_data_rx.key.is_set_PB){
		FollowFocus1.SetP2Flag = 1;
	}
	if(lora_data_rx.key.is_set_PC){
		FollowFocus1.SetP3Flag = 1;
	}
	if(lora_data_rx.is_set_PRIGHT && run_stucture.set_right_flag ){
		FollowFocus1.SetP4Flag = 1;
	}
	
	if(lora_data_rx.is_reset_PLEFT){
		FollowFocus1.ResetP1Flag = 1;
	}
	if(lora_data_rx.key.is_reset_PB){
		FollowFocus1.ResetP2Flag = 1;
	}
	if(lora_data_rx.key.is_reset_PC){
		FollowFocus1.ResetP3Flag = 1;
	}
	if(lora_data_rx.is_reset_PRIGHT){
		FollowFocus1.ResetP4Flag = 1;
	}
	
}

///////////////////////////////////
//跟焦器控制入口
void follow_focus_command(void)
{
#if FOLLOW_FOCUS_ENABLE
	// 无刷直流电机版
	gFollowFocusCommandFlag = 1;
	// FollowFocus1.FollowFocusTxFlag = 0;
#endif
	
#if STEPPER_MOTOR_FOLLOW_FOCUS_ENABLE
	// 步进电机版
	
#endif
	
}

//串口里处理
unsigned char gFollowFocusCommandInterval = 0;
unsigned char gFollowFocusCommandNum = 1;
unsigned char gFollowFocusCommandFlag = 0;
//跟焦器1指令处理
unsigned char gCommandTimeOutCount1 = 0;
void follow_focus_zoom_handle(void);
void follow_focus_command_handle(void)
{
	
	if( FollowFocus1.tick - FollowFocus1.tx.tick > 200)
	{
		FollowFocus1.tx.state = 0;
		FollowFocus1.tx.tick = FollowFocus1.tick;
	}
	
	if( gFollowFocusCommandFlag == 1)
	{
		gFollowFocusCommandFlag = 0;
		FollowFocus1.command.state = 1;
		FollowFocus1.tick = 0;
	}
	
	if( FollowFocus1.command.state == 1)
	{
		FollowFocus1.command.tick = FollowFocus1.tick;
		FollowFocus1.command.state = 2;
	}
	
	if( FollowFocus1.command.state == 2)
	{
		FollowFocus1.command.tick = FollowFocus1.tick;
		FollowFocus1.command.state = 3;
	}
	
	if( FollowFocus1.command.state == 3 )
	{
		FollowFocus1.command.tick = FollowFocus1.tick;
		FollowFocus1.command.state = 4;
		if( FollowFocus1.FollowFocusConectFlag == 0)
		{
			usaet3_data_send(0xde,0x01,0xB0,0x20,Tx3_Buf,0);
		}
		else
		{
			// 跟焦器同步开关,同步运行到点
			if(lora_data_rx.key.syn_flag)	
			{
				
			}
			else{
				FollowFocus1.FollowFocusHandlerCommand = 0;
			}

			// 设置预置点
			if(FollowFocus1.SetP1Flag == 1){
				FollowFocus1.FollowFocusHandlerCommand = 1;
			}
			if(FollowFocus1.SetP2Flag == 1){
				FollowFocus1.FollowFocusHandlerCommand = 2;
			}
			if(FollowFocus1.SetP3Flag == 1){
				FollowFocus1.FollowFocusHandlerCommand = 3;
			}
			if(FollowFocus1.SetP4Flag == 1){
				FollowFocus1.FollowFocusHandlerCommand = 4;
			}
				
			// 删除预置点
			if(FollowFocus1.ResetP1Flag == 1)
			{
				FollowFocus1.ResetP1Flag = 0;
				FollowFocus1.CompleteSetP1Flag = 0;
			}
			if(FollowFocus1.ResetP2Flag == 1)
			{
				FollowFocus1.ResetP2Flag = 0;
				FollowFocus1.CompleteSetP2Flag = 0;
			}
			if(FollowFocus1.ResetP3Flag == 1)
			{
				FollowFocus1.ResetP3Flag = 0;
				FollowFocus1.CompleteSetP3Flag = 0;
			}
			if(FollowFocus1.ResetP4Flag == 1)
			{
				FollowFocus1.ResetP4Flag = 0;
				FollowFocus1.CompleteSetP4Flag = 0;
			}
			Follow_Focus_Contral();
			
			if( FollowFocus1.FollowFocusHandlerCommand == 1){		// 预置点1
				FollowFocus1.FollowFocusHandlerCommand = 0;
				usaet3_data_send(FollowFocus1.FollowFocusAddress[0],FollowFocus1.FollowFocusAddress[1],0x89,0xC1,Tx3_Buf,0);
			}
			else if( FollowFocus1.FollowFocusHandlerCommand == 2){		// 预置点2
				FollowFocus1.FollowFocusHandlerCommand = 0;
				usaet3_data_send(FollowFocus1.FollowFocusAddress[0],FollowFocus1.FollowFocusAddress[1],0x89,0xC2,Tx3_Buf,0);
			}
			else if( FollowFocus1.FollowFocusHandlerCommand == 3){		// 预置点3
				FollowFocus1.FollowFocusHandlerCommand = 0;
				usaet3_data_send(FollowFocus1.FollowFocusAddress[0],FollowFocus1.FollowFocusAddress[1],0x89,0xC3,Tx3_Buf,0);
			}
			else if( FollowFocus1.FollowFocusHandlerCommand == 4){		// 预置点4
				FollowFocus1.FollowFocusHandlerCommand = 0;
				usaet3_data_send(FollowFocus1.FollowFocusAddress[0],FollowFocus1.FollowFocusAddress[1],0x89,0xC4,Tx3_Buf,0);
			}
			else if( FollowFocus1.FollowFocusHandlerCommand == 5){		// 停止
				FollowFocus1.FollowFocusHandlerCommand = 0;
				FollowFocusGoPoint(0,FollowFocus1.FollowFocusAddress[0],FollowFocus1.FollowFocusAddress[1],FollowFocus1.FollowTime,40);
			}
			else if( FollowFocus1.FollowFocusHandlerCommand == 6){		// 运行至点1
				FollowFocus1.FollowFocusHandlerCommand = 0xFF;
				FollowFocusGoPoint(1,FollowFocus1.FollowFocusAddress[0],FollowFocus1.FollowFocusAddress[1],FollowFocus1.FollowTime,40);
			}
			else if( FollowFocus1.FollowFocusHandlerCommand == 7){		// 运行至点2
				FollowFocus1.FollowFocusHandlerCommand = 0xFF;
				FollowFocusGoPoint(2,FollowFocus1.FollowFocusAddress[0],FollowFocus1.FollowFocusAddress[1],FollowFocus1.FollowTime,40);
			}
			else if( FollowFocus1.FollowFocusHandlerCommand == 8){		// 运行至点3
				FollowFocus1.FollowFocusHandlerCommand = 0xFF;
				FollowFocusGoPoint(3,FollowFocus1.FollowFocusAddress[0],FollowFocus1.FollowFocusAddress[1],FollowFocus1.FollowTime,40);
			}
			else if( FollowFocus1.FollowFocusHandlerCommand == 9){		// 运行至点4
				FollowFocus1.FollowFocusHandlerCommand = 0xFF;
				FollowFocusGoPoint(4,FollowFocus1.FollowFocusAddress[0],FollowFocus1.FollowFocusAddress[1],FollowFocus1.FollowTime,40);
			}
			else if( FollowFocus1.FollowFocusHandlerCommand == 0 ){
				follow_focus_zoom_handle();
				if( FollowFocus1.zoom_flag ){
					unsigned char sendBuf[4] = {0};
					FollowFocus1.zoom_flag = 0;
					sendBuf[0] = 3;
					sendBuf[1] = FollowFocus1.zoom_direction;
					sendBuf[2] = FollowFocus1.zoom_record_data;
					sendBuf[3] = lora_data_rx.ad_val.v_zoom;
					usaet3_data_send(FollowFocus1.FollowFocusAddress[0],FollowFocus1.FollowFocusAddress[1],0x89,0x13,sendBuf,4);
				}
				else
				{	//保持连接
					usaet3_data_send(0xde,0x01,0xB0,0x01,Tx3_Buf,0);
				}
			}
			else if( FollowFocus1.FollowFocusHandlerCommand == 0xFF ){	//	运行至预置点过程
				usaet3_data_send(FollowFocus1.FollowFocusAddress[0],FollowFocus1.FollowFocusAddress[1],0x89,0xDF,Tx3_Buf,0);
			}
			else{
			}
		}	//连接到跟焦器
		
	}
	
	if( FollowFocus1.command.state == 4 )
	{
		if( FollowFocus1.tick - FollowFocus1.command.tick > 88 )
		{
			FollowFocus1.command.state = 0;
			gFollowFocusCommandFlag = 1;
		}
	}
}

//go_point
unsigned char gFollowFocusGoPointCommandInterval = 0;
unsigned char gFollowFocusGoPointCommandNum = 1;
unsigned char gFollowFocusGoPointCommandFlag = 0;
//跟焦器1运行至预置点
unsigned char follow_focus_run_time(unsigned int time)
{
	if( FollowFocus1.FollowFocusConectFlag )
	{
		if(lora_data_rx.key.syn_flag)	//跟焦器同步开关
		{
			if( FollowFocus1.GoPointStop == 1 ){
				FollowFocus1.FollowFocusHandlerCommand = 5;
				// FollowFocusGoPoint(0,FollowFocus1.FollowFocusAddress[0],FollowFocus1.FollowFocusAddress[1],FollowFocus1.FollowTime,40);
			}
			if( FollowFocus1.GoP1Flag == 1 ){
				if(FollowFocus1.CompleteSetP1Flag){
					FollowFocus1.FollowFocusHandlerCommand = 6;
					// FollowFocusGoPoint(1,FollowFocus1.FollowFocusAddress[0],FollowFocus1.FollowFocusAddress[1],FollowFocus1.FollowTime,40);
				}else{
					FollowFocus1.GoP1Flag = 0;
				}
			}
			if( FollowFocus1.GoP2Flag == 1 ){
				if(FollowFocus1.CompleteSetP2Flag){
					FollowFocus1.FollowFocusHandlerCommand = 7;
					// FollowFocusGoPoint(2,FollowFocus1.FollowFocusAddress[0],FollowFocus1.FollowFocusAddress[1],FollowFocus1.FollowTime,40);
				}else{
					FollowFocus1.GoP2Flag = 0;
				}
			}
			if( FollowFocus1.GoP3Flag == 1 ){
				if(FollowFocus1.CompleteSetP3Flag){
					FollowFocus1.FollowFocusHandlerCommand = 8;
					// FollowFocusGoPoint(3,FollowFocus1.FollowFocusAddress[0],FollowFocus1.FollowFocusAddress[1],FollowFocus1.FollowTime,40);
				}else{
					FollowFocus1.GoP3Flag = 0;
				}
			}
			if(FollowFocus1.GoP4Flag == 1){
				if(FollowFocus1.CompleteSetP4Flag){
					FollowFocus1.FollowFocusHandlerCommand = 9;
					// FollowFocusGoPoint(4,FollowFocus1.FollowFocusAddress[0],FollowFocus1.FollowFocusAddress[1],FollowFocus1.FollowTime,40);
				}else{
					FollowFocus1.GoP4Flag = 0;
				}
			}
		}else{
		}
	}
	else{
	}
	return 1;
}

// 自复位电位器控制变焦
unsigned char Zoom_Check_YG_AD_chuange(unsigned char  data,unsigned char  record_data)
{
	if(data >= 120&& data <= 135)//在中间位置变化不动
	{
		if(record_data >= 120 && record_data <= 135)
		{
			return 0;
		}
	}
	if( data > record_data)	
	{
		if(data - record_data > 1)
		{
			return 1;
		}
		else
		{
			return 0;
		}
	}
	else
	{
		if( record_data - data > 1)
		{
			return 1;
		}
		else
		{	
			return 0;
		}
	}
}

void follow_focus_zoom_handle(void)
{
	FollowFocus1.zoom_record_data = lora_data_rx.ad_val.zoom;
	if( FollowFocus1.zoom_record_data  <= 110 )
	{
		FollowFocus1.zoom_flag = 1;
		FollowFocus1.zoom_direction = 1;
		if( FollowFocus1.zoom_record_data < 5)FollowFocus1.zoom_record_data = 5;
	}else if( FollowFocus1.zoom_record_data  >= 146 )
	{
		FollowFocus1.zoom_flag = 1;
		FollowFocus1.zoom_direction = 2;
	}else{
		//中间保持不动
		FollowFocus1.zoom_flag = 1;
		FollowFocus1.zoom_direction = 0;
	}
}

void Follow_Focus_Synchronous_Movement_Over(void)
{
	FollowFocus1.GoPointStop = 1;
	gFollowFocusGoPointCommandFlag = 1;
}

//跟焦器运行到点
void follow_focus_synchronous_movement_handle(void)
{
	if( gFollowFocusGoPointCommandFlag == 1)
	{
		gFollowFocusGoPointCommandFlag = 0;
		{
			// 云台上的外置跟焦器
			unsigned int tmp = 0;
			if( FollowFocus1.FollowTime > 300){
				tmp = FollowFocus1.FollowTime - 300;
			}else{
				tmp = FollowFocus1.FollowTime;
			}
			
			lora_data_tx.follow_focus_go_point_time[0] = tmp>>24;
			lora_data_tx.follow_focus_go_point_time[1] = tmp>>16;
			lora_data_tx.follow_focus_go_point_time[2] = tmp>>8;
			lora_data_tx.follow_focus_go_point_time[3] = tmp>>0;
//			if(FollowFocus1.GoP1Flag == 1){
//				lora_data_tx.follow_focus_state = 1;
//				lora_data_tx.follow_focus_target_point = 1;
//			}
//			if(FollowFocus1.GoP2Flag == 1){
//				lora_data_tx.follow_focus_state = 1;
//				lora_data_tx.follow_focus_target_point = 2;
//			}
//			if(FollowFocus1.GoP3Flag == 1){
//				lora_data_tx.follow_focus_state = 1;
//				lora_data_tx.follow_focus_target_point = 3;
//			}
//			if(FollowFocus1.GoP4Flag == 1){
//				lora_data_tx.follow_focus_state = 1;
//				lora_data_tx.follow_focus_target_point = 4;
//			}
//			if(FollowFocus1.GoPointStop == 1){
//				lora_data_tx.follow_focus_state = 1;
//				lora_data_tx.follow_focus_target_point = 5;
//			}
		}
		
		//	记录同步前电位器的值,同步后电位器的值变化很大才解锁
		{
			unsigned short positionTmp = 0;
			//positionTmp = (float)((float)lora_data_rx.decode.focus/(float)0xFF)*0xFFF;
			positionTmp = lora_data_rx.decode.focus_H << 8;
			positionTmp |= lora_data_rx.decode.focus;
			
			FollowFocus1.follow_focus_syschronous_movement_lock_position = positionTmp;
		}
	}
	follow_focus_run_time(FollowFocus1.FollowTime);
}

void Follow_Focus_Contral(void)
{
	follow_focus_synchronous_movement_handle();
	
//	if(FollowFocus1.FollowFocusHandlerCommand == 0xFF){		//同步后锁定跟焦器控制
//		unsigned short positionTmp = 0;
//		//positionTmp = (float)((float)lora_data_rx.decode.focus/(float)0xFF)*0xFFF;	//  4096/256=16
//		positionTmp = lora_data_rx.decode.focus_H << 8;
//		positionTmp |= lora_data_rx.decode.focus;
//		
//		if( positionTmp >= FollowFocus1.follow_focus_syschronous_movement_lock_position ){
//			if( positionTmp - FollowFocus1.follow_focus_syschronous_movement_lock_position >= 240 ){	//解锁
//				FollowFocus1.FollowFocusHandlerCommand = 0;
//			}
//		}else{
//			if( FollowFocus1.follow_focus_syschronous_movement_lock_position - positionTmp >= 240 ){	//解锁
//				FollowFocus1.FollowFocusHandlerCommand = 0;
//			}
//		}
//	}
}
