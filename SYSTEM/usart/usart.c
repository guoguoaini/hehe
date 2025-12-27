#include "sys.h"
#include "usart.h"	
#include "lora.h"	
#include "string.h"	
#include "control.h"
#include "followfocus.h"
#include "dji_sdk.h"
#include "addr_entry_device.h"
////////////////////////////////////////////////////////////////////////////////// 	 
//如果使用ucos,则包括下面的头文件即可.
#if SYSTEM_SUPPORT_OS
#include "includes.h"					//ucos 使用	  
#endif
  
#if 1
#pragma import(__use_no_semihosting)             
//标准库需要的支持函数                 
struct __FILE 
{ 
	int handle; 
}; 

FILE __stdout;       
//定义_sys_exit()以避免使用半主机模式    
void _sys_exit(int x) 
{ 
	x = x; 
} 
//重定义fputc函数 
/*int fputc(int ch, FILE *f)
{ 	
	while((USART1->SR&0X40)==0);//循环发送,直到发送完毕   
	USART1->DR = (u8) ch;      
	return ch;
}*/
//重定义fputc函数 
//int fputc(int ch, FILE *f)
//{ 	
//	
//    // 设置为发送模式
//    RS_485_TX_EN;
//    
//    USART_SendData(USART1, (uint8_t)ch);
//    while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET);
//    
//    // 发送完成后切换回接收模式
//    RS_485_RX_EN;
//    
//    return ch;
//}
#endif
 

//串口1中断服务程序
//注意,读取USARTx->SR能避免莫名其妙的错误   	

//u8 TX_BUF_LEN=32,RX_BUF_LEN=32;

unsigned char gAddr = 0x00;

//接收状态
//bit15，	接收完成标志
//bit14，	接收到0x0d
//bit13~0，	接收到的有效字节数目
extern u8 stop_auto_run_flag;					//add by hwz
extern u8 cs[66];
extern u16  rs485_i_RX;

u32 I_RX_CS,I_RX_CS2,I_RX_CS3;

//u8	Tx422_Buf[32]={'#','A','P','C','0','F','F','0','0','0','F','F',0x0D};

u8	Tx422_Buf[32]={'#','R','0','9',0x0D};//UPVS

u8	Rx422_Buf[32];

u8	P1_position[25],P2_position[25],P3_position[25],P4_position[25];
			
u8  Left_min=5,Left_max=114,Right_min=145,Right_max=250;//摇杆节点

u8	UE155_pan_V=50,UE155_titl_V=50,UE155_zoom_V=50;//球机速度

u8 	UE155_run_T;//球机运行速度

u8	v_pan_max=8,v_titl_max=8,v_zoom_max=8;//v_zoom_max原来是48

//u8 sum;

struct	RX_val	Record_data;
struct UE155_information	UE155;

u8 cs_422[15];

u8	zhuanTxBuf[64];
u8 wait_rec_done=0,timecnte=0;

u8	Tx_Buf[64]={0xA5,0x02,0x04};
u8	Rx_Buf[64];
u8 i_Rx_Buf,i_Rx_Buf2;
u32 I_RX_CS,I_RX_CS2,I_RX_CS3;
u8  none_times=0;
//初始化IO 串口1 
//bound:波特率
void uart_init(u32 bound)
{
   //GPIO端口设置
  GPIO_InitTypeDef GPIO_InitStructure;
	USART_InitTypeDef USART_InitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;

	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA,ENABLE); //使能GPIOA时钟
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB,ENABLE); //使能GPIOB时钟
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1,ENABLE);//使能USART1时钟

	//串口1对应引脚复用映射
	GPIO_PinAFConfig(GPIOA,GPIO_PinSource9,GPIO_AF_USART1); //GPIOA9复用为USART1
	GPIO_PinAFConfig(GPIOA,GPIO_PinSource10,GPIO_AF_USART1); //GPIOA10复用为USART1
	
	////////////////485管脚接收发送使能/////////////////////////////
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_15; //GPIOB15
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;//复用功能
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;	//速度50MHz
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP; //推挽复用输出
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP; //上拉
	GPIO_Init(GPIOB,&GPIO_InitStructure); //

	//USART1端口配置
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9 | GPIO_Pin_10; //GPIOA9与GPIOA10
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;//复用功能
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;	//速度50MHz
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP; //推挽复用输出
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP; //上拉
	GPIO_Init(GPIOA,&GPIO_InitStructure); //初始化PA9，PA10

   //USART1 初始化设置
	USART_InitStructure.USART_BaudRate = bound;//波特率设置
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;//字长为8位数据格式
	USART_InitStructure.USART_StopBits = USART_StopBits_1;//2个停止位
	USART_InitStructure.USART_Parity = USART_Parity_No;//偶校验位
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;//无硬件数据流控制
	USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;	//收发模式
  USART_Init(USART1, &USART_InitStructure); //初始化串口1
	
	//USART_ClearFlag(USART1, USART_FLAG_TC);
	
	//Usart1 NVIC 配置
  NVIC_InitStructure.NVIC_IRQChannel = USART1_IRQn;//串口1中断通道
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority= UART1_NVIC_IRQChannelPreemptionPriority ;//抢占优先级3
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = UART1_NVIC_IRQChannelSubPriority ;		//子优先级3
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;			//IRQ通道使能
	NVIC_Init(&NVIC_InitStructure);	//根据指定的参数初始化VIC寄存器
	
		
//开启接收空闲中断
	USART_ITConfig(USART1, USART_IT_RXNE, DISABLE);
	USART_ITConfig(USART1, USART_IT_TC,   DISABLE);
	USART_ITConfig(USART1, USART_IT_TXE,  DISABLE);  
	USART_ITConfig(USART1, USART_IT_IDLE, ENABLE);//开启接收空闲中断

	USART_Cmd(USART1, ENABLE); 

	lora_data_tx.head= 0xA5;
	lora_data_tx.addr= 0x01;
	lora_data_tx.dlen=sizeof(lora_txdata_type_t);	
  RS_485_RX_EN;
	
	DMA_Tx_Init();
	DMA_Rx_Init();
}

void DMA_Tx_Init(void)				//串口1
{
    NVIC_InitTypeDef NVIC_InitStructure;
    DMA_InitTypeDef DMA_InitStructure;

    /* 1.使能DMA2时钟 */
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_DMA2, ENABLE);

    /* 2.配置使用DMA发送数据 */
    DMA_DeInit(DMA2_Stream7); 

    DMA_InitStructure.DMA_Channel             = DMA_Channel_4;               /* 配置DMA通道 */
    DMA_InitStructure.DMA_PeripheralBaseAddr  = (uint32_t)(&(USART1->DR));   /* 目的 */
    DMA_InitStructure.DMA_Memory0BaseAddr     = (uint32_t)Tx_Buf;             /* 源 */
    DMA_InitStructure.DMA_DIR                 = DMA_DIR_MemoryToPeripheral;    /* 方向 */
    DMA_InitStructure.DMA_BufferSize          = sizeof(Tx_Buf);                    /* 长度 */                  
    DMA_InitStructure.DMA_PeripheralInc       = DMA_PeripheralInc_Disable;    /* 外设地址是否自增 */
    DMA_InitStructure.DMA_MemoryInc           = DMA_MemoryInc_Enable;         /* 内存地址是否自增 */
    DMA_InitStructure.DMA_PeripheralDataSize  = DMA_MemoryDataSize_Byte;      /* 目的数据带宽 */
    DMA_InitStructure.DMA_MemoryDataSize      = DMA_MemoryDataSize_Byte;      /* 源数据宽度 */
    DMA_InitStructure.DMA_Mode                = DMA_Mode_Normal;              /* 单次传输模式/循环传输模式 */
    DMA_InitStructure.DMA_Priority            = DMA_Priority_High;             /* DMA优先级 */
    DMA_InitStructure.DMA_FIFOMode            = DMA_FIFOMode_Disable;          /* FIFO模式/直接模式 */
    DMA_InitStructure.DMA_FIFOThreshold       = DMA_FIFOThreshold_HalfFull; /* FIFO大小 */
    DMA_InitStructure.DMA_MemoryBurst         = DMA_MemoryBurst_Single;       /* 单次传输 */
    DMA_InitStructure.DMA_PeripheralBurst     = DMA_PeripheralBurst_Single;

    /* 3. 配置DMA */
    DMA_Init(DMA2_Stream7, &DMA_InitStructure);

    /* 4.使能DMA中断 */
    DMA_ITConfig(DMA2_Stream7, DMA_IT_TC, ENABLE);

    /* 5.使能串口的DMA发送接口 */
    USART_DMACmd(USART1, USART_DMAReq_Tx, ENABLE);

    /* 6. 配置DMA中断优先级 */
    NVIC_InitStructure.NVIC_IRQChannel                   = DMA2_Stream7_IRQn;           
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = UART1_DMA_TX_NVIC_IRQChannelPreemptionPriority ;          
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = UART1_DMA_TX_NVIC_IRQChannelSubPriority ; 
    NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    /* 7.不使能DMA */    
    DMA_Cmd(DMA2_Stream7, DISABLE);
}


void DMA_Rx_Init(void)
{
    DMA_InitTypeDef DMA_InitStructure;
    /* 1.使能DMA2时钟 */
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_DMA2, ENABLE);

    /* 2.配置使用DMA接收数据 */
    DMA_DeInit(DMA2_Stream5); 

    DMA_InitStructure.DMA_Channel             = DMA_Channel_4;               /* 配置DMA通道 */
    DMA_InitStructure.DMA_PeripheralBaseAddr  = (uint32_t)(&(USART1->DR));   /* 源 */
    DMA_InitStructure.DMA_Memory0BaseAddr     = (uint32_t)Rx_Buf;             /* 目的 */
    DMA_InitStructure.DMA_DIR                 = DMA_DIR_PeripheralToMemory;    /* 方向 */
    DMA_InitStructure.DMA_BufferSize          = sizeof(Rx_Buf);                    /* 长度 */                  
    DMA_InitStructure.DMA_PeripheralInc       = DMA_PeripheralInc_Disable;    /* 外设地址是否自增 */
    DMA_InitStructure.DMA_MemoryInc           = DMA_MemoryInc_Enable;         /* 内存地址是否自增 */
    DMA_InitStructure.DMA_PeripheralDataSize  = DMA_MemoryDataSize_Byte;      /* 目的数据带宽 */
    DMA_InitStructure.DMA_MemoryDataSize      = DMA_MemoryDataSize_Byte;      /* 源数据宽度 */
    DMA_InitStructure.DMA_Mode                = DMA_Mode_Normal;              /* 单次传输模式/循环传输模式 */
    DMA_InitStructure.DMA_Priority            = DMA_Priority_High;        /* DMA优先级 */
    DMA_InitStructure.DMA_FIFOMode            = DMA_FIFOMode_Disable;          /* FIFO模式/直接模式 */
    DMA_InitStructure.DMA_FIFOThreshold       = DMA_FIFOThreshold_HalfFull; /* FIFO大小 */
    DMA_InitStructure.DMA_MemoryBurst         = DMA_MemoryBurst_Single;       /* 单次传输 */
    DMA_InitStructure.DMA_PeripheralBurst     = DMA_PeripheralBurst_Single;

    /* 3. 配置DMA */
    DMA_Init(DMA2_Stream5, &DMA_InitStructure);
    USART_DMACmd(USART1,USART_DMAReq_Rx,ENABLE);
    DMA_Cmd(DMA2_Stream5,ENABLE);
}

void uart_init5(u32 bound)
{
   //GPIO端口设置
  GPIO_InitTypeDef GPIO_InitStructure;
	USART_InitTypeDef USART_InitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;
	
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC,ENABLE); //使能GPIOC时钟
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOD,ENABLE); //使能GPIOD时钟
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_UART5,ENABLE);//使能USART5时钟
 
	//串口1对应引脚复用映射
	GPIO_PinAFConfig(GPIOC,GPIO_PinSource12,GPIO_AF_UART5); //GPIOC PC12复用为UART5
	GPIO_PinAFConfig(GPIOD,GPIO_PinSource2,GPIO_AF_UART5); //GPIOD PD2复用为UART5
	
	//USART1端口配置
  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_12; //GPIOC12
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;//复用功能
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;	//速度50MHz
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP; //推挽复用输出
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP; //上拉
	GPIO_Init(GPIOC,&GPIO_InitStructure); //初始化PC12
	
  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_2; //GPIOD2
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;//复用功能
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;	//速度50MHz
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP; //推挽复用输出
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP; //上拉
	GPIO_Init(GPIOD,&GPIO_InitStructure); //初始化PD2
	

   //UART5 初始化设置
	USART_InitStructure.USART_BaudRate = bound;//波特率设置
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;//字长为8位数据格式
	USART_InitStructure.USART_StopBits = USART_StopBits_1;//2个停止位
	USART_InitStructure.USART_Parity = USART_Parity_No;//偶校验位
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;//无硬件数据流控制
	USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;	//收发模式
  USART_Init(UART5, &USART_InitStructure); //初始化串口5
	
	//USART_ClearFlag(USART1, USART_FLAG_TC);

	//Usart1 NVIC 配置
  NVIC_InitStructure.NVIC_IRQChannel = UART5_IRQn;//串口1中断通道
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority= UART5_NVIC_IRQChannelPreemptionPriority ;//抢占优先级3
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = UART5_NVIC_IRQChannelSubPriority ;		//子优先级3
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;			//IRQ通道使能
	NVIC_Init(&NVIC_InitStructure);	//根据指定的参数初始化VIC寄存器、
	
		
	//开启接收空闲中断
	USART_ITConfig(UART5, USART_IT_RXNE, ENABLE);
	USART_ITConfig(UART5, USART_IT_TC,   DISABLE);
	USART_ITConfig(UART5, USART_IT_TXE,  DISABLE);  
	USART_ITConfig(UART5, USART_IT_IDLE, ENABLE);//开启接收空闲中断
	
	USART_Cmd(UART5, ENABLE);  //使能串口5
}
void DMA_Tx5_Init(void)
{
    NVIC_InitTypeDef NVIC_InitStructure;
    DMA_InitTypeDef DMA_InitStructure;

    /* 1.使能DMA2时钟 */
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_DMA1, ENABLE);

    /* 2.配置使用DMA发送数据 */
    DMA_DeInit(DMA1_Stream7); 

    DMA_InitStructure.DMA_Channel             = DMA_Channel_4;               /* 配置DMA通道 */
    DMA_InitStructure.DMA_PeripheralBaseAddr  = (uint32_t)(&(UART5->DR));   /* 目的 */
    DMA_InitStructure.DMA_Memory0BaseAddr     = (uint32_t)Tx422_Buf;             /* 源 */
    DMA_InitStructure.DMA_DIR                 = DMA_DIR_MemoryToPeripheral;    /* 方向 */
    DMA_InitStructure.DMA_BufferSize          = sizeof(Tx422_Buf);                    				/* 长度 */                  
    DMA_InitStructure.DMA_PeripheralInc       = DMA_PeripheralInc_Disable;    /* 外设地址是否自增 */
    DMA_InitStructure.DMA_MemoryInc           = DMA_MemoryInc_Enable;         /* 内存地址是否自增 */
    DMA_InitStructure.DMA_PeripheralDataSize  = DMA_MemoryDataSize_Byte;      /* 目的数据带宽 */
    DMA_InitStructure.DMA_MemoryDataSize      = DMA_MemoryDataSize_Byte;      /* 源数据宽度 */
    DMA_InitStructure.DMA_Mode                = DMA_Mode_Normal;              /* 单次传输模式/循环传输模式 */
    DMA_InitStructure.DMA_Priority            = DMA_Priority_High;             /* DMA优先级 */
    DMA_InitStructure.DMA_FIFOMode            = DMA_FIFOMode_Disable;          /* FIFO模式/直接模式 */
    DMA_InitStructure.DMA_FIFOThreshold       = DMA_FIFOThreshold_HalfFull; /* FIFO大小 */
    DMA_InitStructure.DMA_MemoryBurst         = DMA_MemoryBurst_Single;       /* 单次传输 */
    DMA_InitStructure.DMA_PeripheralBurst     = DMA_PeripheralBurst_Single;

    /* 3. 配置DMA */
    DMA_Init(DMA1_Stream7, &DMA_InitStructure);

    /* 4.使能DMA中断 */
    DMA_ITConfig(DMA1_Stream7, DMA_IT_TC, ENABLE);

    /* 5.使能串口的DMA发送接口 */
    USART_DMACmd(UART5, USART_DMAReq_Tx, ENABLE);

    /* 6. 配置DMA中断优先级 */
    NVIC_InitStructure.NVIC_IRQChannel                   = DMA1_Stream7_IRQn;           
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = UART5_DMA_TX_NVIC_IRQChannelPreemptionPriority ;          
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = UART5_DMA_TX_NVIC_IRQChannelSubPriority ; 
    NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    /* 7.不使能DMA */    
    DMA_Cmd(DMA1_Stream7, DISABLE);
}


void DMA_Rx5_Init(void)
{
    DMA_InitTypeDef DMA_InitStructure;
    /* 1.使能DMA2时钟 */
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_DMA1, ENABLE);

    /* 2.配置使用DMA接收数据 */
    DMA_DeInit(DMA1_Stream0); 

    DMA_InitStructure.DMA_Channel             = DMA_Channel_4;               	/* 配置DMA通道 */
    DMA_InitStructure.DMA_PeripheralBaseAddr  = (uint32_t)(&(UART5->DR));   	/* 源 */
    DMA_InitStructure.DMA_Memory0BaseAddr     = (uint32_t)Rx422_Buf;     			/* 目的 */
    DMA_InitStructure.DMA_DIR                 = DMA_DIR_PeripheralToMemory;		/* 方向 */
    DMA_InitStructure.DMA_BufferSize          = sizeof(Rx422_Buf);        		/* 长度 */                  
    DMA_InitStructure.DMA_PeripheralInc       = DMA_PeripheralInc_Disable;    /* 外设地址是否自增 */
    DMA_InitStructure.DMA_MemoryInc           = DMA_MemoryInc_Enable;         /* 内存地址是否自增 */
    DMA_InitStructure.DMA_PeripheralDataSize  = DMA_MemoryDataSize_Byte;      /* 目的数据带宽 */
    DMA_InitStructure.DMA_MemoryDataSize      = DMA_MemoryDataSize_Byte;      /* 源数据宽度 */
    DMA_InitStructure.DMA_Mode                = DMA_Mode_Normal;              /* 单次传输模式/循环传输模式 */
    DMA_InitStructure.DMA_Priority            = DMA_Priority_VeryHigh;        /* DMA优先级 */
    DMA_InitStructure.DMA_FIFOMode            = DMA_FIFOMode_Disable;          /* FIFO模式/直接模式 */
    DMA_InitStructure.DMA_FIFOThreshold       = DMA_FIFOThreshold_HalfFull; /* FIFO大小 */
    DMA_InitStructure.DMA_MemoryBurst         = DMA_MemoryBurst_Single;       /* 单次传输 */
    DMA_InitStructure.DMA_PeripheralBurst     = DMA_PeripheralBurst_Single;

    /* 3. 配置DMA */
    DMA_Init(DMA1_Stream0, &DMA_InitStructure);
    USART_DMACmd(UART5,USART_DMAReq_Rx,ENABLE);
    DMA_Cmd(DMA1_Stream0,ENABLE);
}

void UART5_IRQHandler(void)     //串口5中断服务程序
{
	if(USART_GetITStatus(UART5, USART_IT_RXNE) != RESET)  //????(?????????0x0d 0x0a??)
	{
		if(i_Rx_Buf2 >= sizeof(Rx422_Buf)-1)
		{
			i_Rx_Buf2 = 0;
		}
		
		Rx422_Buf[i_Rx_Buf2] = USART_ReceiveData(UART5);
		i_Rx_Buf2++;
		USART_ClearFlag(UART5, USART_IT_RXNE);
  } 
	
	//(接收完一帧后中断)
	if(USART_GetITStatus(UART5, USART_IT_IDLE) != RESET)  //接收中断(接收到的数据必须是结尾)
	{
		i_Rx_Buf2=0;
		UART5->SR;  
		UART5->DR; /* 清USART_IT_IDLE标志 */
		/* 关闭接收DMA  */
		cs_422[5]++;
	//	DMA_Cmd(DMA1_Stream0,DISABLE);  
		/* 清除标志位 */
		//DMA_ClearFlag(DMA1_Stream0,DMA_FLAG_TCIF0); 

	//	DMA_SetCurrDataCounter(DMA1_Stream0,sizeof(Rx422_Buf));//重置接收		
		
		//DMA_Cmd(DMA1_Stream0,ENABLE);	
		
		UE155.tx_stop_422_flag=0;//通讯完成标志
		UE155.i_stop_422_flag=0;//计数清零
		
		
		if(UE155.Check_wiring)//已经连接球机
		{
			if(Rx422_Buf[0]=='p'/*&&Rx422_Buf[1]=='p'*/)
			{
				UE155.Check_wiring=0;
				UE155.On_off=1;//已经连接球机标志
			}
		}
		
//		Record_Coordinates();//设置点时，记录坐标
//		if(UE155.check_position)//比较球机需要运行到的关键帧和现处位置
//		{
//			if(!compare_posiyion())//如果位置不相同则，运行
//			{
//				TX422_run_time(UE155.run_time);//输入运行时间，并启动运行
//			}
//		}
		
		if(run_stucture.stop_and_run==0)//防止不能（停止后启动操作复位）
		{
			if(lora_data_rx.key.syn_flag)//球机参与同步
			{
				Detection_position();//检测是否运行到目标位置（关键帧位置）
			}
		}
	}
}

u8 compare_position(void)
{
	u8 i_compare;
	UE155.check_position=0;
	if(run_stucture.go_p1_flag)
	{
		for(i_compare=0;i_compare<21;i_compare++)
		{	
			if(P1_position[4]=='p')
			{
				if(P1_position[i_compare+4]!=Rx422_Buf[i_compare])
				{
					return 0;
				}
			}
			else
			{
				if(P1_position[i_compare]!=Rx422_Buf[i_compare])
				{
					return 0;
				}
			}
		}
		return 1;
	}
	else	if(run_stucture.go_p2_flag)
	{
		for(i_compare=0;i_compare<21;i_compare++)
		{
			if(P2_position[4]=='p')
			{
				if(P2_position[i_compare+4]!=Rx422_Buf[i_compare])
				{
					return 0;
				}
			}
			else
			{
				if(P2_position[i_compare]!=Rx422_Buf[i_compare])
				{
					return 0;
				}
			}
		}
		return 1;
	}
	else	if(run_stucture.go_p3_flag)
	{
		for(i_compare=0;i_compare<24;i_compare++)
		{
			if(P3_position[4]=='p')
			{
				if(P3_position[i_compare+4]!=Rx422_Buf[i_compare])
				{
					return 0;
				}
			}
			else
			{
				if(P3_position[i_compare]!=Rx422_Buf[i_compare])
				{
					return 0;
				}
			}
		}
		return 1;
	}
	else	if(run_stucture.go_p4_flag)
	{
		for(i_compare=0;i_compare<24;i_compare++)
		{
			if(P4_position[4]=='p')
			{
				if(P4_position[i_compare+4]!=Rx422_Buf[i_compare])
				{
					return 0;
				}
			}
			else
			{
				if(P4_position[i_compare]!=Rx422_Buf[i_compare])
				{
					return 0;
				}
			}
		}
		return 1;
	}
	else
	{
		return 0;
	}
}

////////////////////////////////////////////////////////////
unsigned char check_locat(unsigned char *check_dat)
{
	unsigned char loop;
	unsigned char len = 5;
	for(loop=0;loop<len;loop++)
	{
			if(check_dat[loop]==0xa5 || check_dat[loop]==0xa8)
			{
			 break;
			}
			else ;
	}
	if(loop>=len)
		return 0xff;
	else 
		return loop;
}


void DMA_tx(uint8_t *data,uint16_t size)  //DMA发送数据
{  
		RS_485_TX_EN;
		/* 设置传输数据长度 */  
		DMA_SetCurrDataCounter(DMA2_Stream7,size);  
		/* 打开DMA,开始发送 */  
		DMA_Cmd(DMA2_Stream7,ENABLE);  
} 

void DMA2_Stream7_IRQHandler(void) //DMA发送完成中断
{
		unsigned long time=0;
	
	if(DMA_GetITStatus(DMA2_Stream7,DMA_IT_TCIF7) != RESET) 
	{
		/* 清除标志位 */
		DMA_ClearFlag(DMA2_Stream7,DMA_IT_TCIF7);  
		/* 关闭DMA */
		DMA_Cmd(DMA2_Stream7,DISABLE);
			
		/* 打开发送完成中断,确保最后一个字节发送成功 */
		while ((USART1->SR & 0X40) == 0)
		{
			time++;
			if(time >0xFFF0) break;
		}//等待串口无数据
		RS_485_RX_EN;
//		USART_ClearFlag(USART1, USART_FLAG_TC); //清除发送完成标志	
//		USART_ITConfig(USART1, USART_IT_TC, ENABLE);	//使能发送完成中断
	}
}
u16 ddd=0;
extern unsigned char data_ok ;
extern u8 lora_rev_flag; 
void USART1_IRQHandler(void)     //串口1中断服务程序
{
//	if(USART_GetITStatus(USART1, USART_IT_RXNE) != RESET)  //????(?????????0x0d 0x0a??)
//	{
//		if(i_Rx_Buf>=sizeof(Rx_Buf)-1)
//			{
//					i_Rx_Buf=0;
//			}
//			else ;
//		
//		Rx_Buf[i_Rx_Buf]=USART_ReceiveData(USART1);
//		i_Rx_Buf++;
//		USART_ClearFlag(USART1, USART_IT_RXNE);
//  } 
	
	if(USART_GetITStatus(USART1, USART_IT_TC) != RESET)	//若有发送完成中断  
	{  
		USART_ClearITPendingBit(USART1, USART_FLAG_TC);	//清除发送完成中断标志
		USART_ClearITPendingBit(USART1, USART_IT_TC);	//清除发送完成中断标志
		USART_ITConfig(USART1, USART_IT_TC, DISABLE);
		RS_485_RX_EN; //切换为RS485接收模式
	}
	
	if(USART_GetITStatus(USART1, USART_IT_IDLE) != RESET)  //接收中断(接收到的数据必须是结尾)
	{
		unsigned char locat = 0;
		USART1->SR;  
		USART1->DR; /* 清USART_IT_IDLE标志 */
		
		i_Rx_Buf=0;
		I_RX_CS++;
		
		/* 关闭DMA ，防止干扰 */
		DMA_Cmd(DMA2_Stream5, DISABLE);
		
		{	// DMA数据错位,找到帧头,拷贝数据
			locat = check_locat(&Rx_Buf[0]);	
		}
		
		if( locat!=0xff )
		{
			{
				unsigned char passwd[2] = {0};
				passwd[0] = Rx_Buf[locat+2]+Rx_Buf[17];
				passwd[1] = Rx_Buf[locat+2]+Rx_Buf[18]+1;
				data_decryption(Rx_Buf+locat+1,1,passwd,2);
			}
				
			//有线方式不区分地址
			if( (Rx_Buf[locat+0] == 0xA5) && (Rx_Buf[locat+1] == 0x01 ||Rx_Buf[locat+1] == 0x02||Rx_Buf[locat+1] == 0x03||Rx_Buf[locat+1] == 0x04) && (Rx_Buf[locat+2] != 0) && Rx_Check_Sums(Rx_Buf+locat,Rx_Buf[locat+2]) )//接收到有效信号
			{
				I_RX_CS2++;
				i_RX=0;//接收定时计数清零
				RX_on_flage=0;//信号正常清零
				RX_sec_time_on_flage=0;
				rs485_i_RX=0;
				lora_rev_flag =1; 
				
				lora_reg.RS485_Communication_Flag = 1;
				lora_reg.RS485_LED_FLASH = 1;//指示灯
				lora_reg.Lora_LED_FLASH = 0;//指示灯
				
				data_ok = 0;
				lora_reg.Reg_Comm_Flag = 1;  				
				
//				Rx_Buf[locat+1]=gAddr;  //遥控器网络号跟车体不一致,以车体为准
//				Rx_Buf[locat+6]=lora_reg.Config_Lora_TX_Date[8]; //遥控器频段跟车体不一致,以车体为准
				
				memcpy(&lora_data_rx,Rx_Buf+locat,Rx_Buf[locat+2]-1);
				memcpy(zhuanTxBuf,Rx_Buf+locat,Rx_Buf[locat+2]);
				
//				if(lora_recv_done == 1)
//				{
					zhuanTxBuf[locat+1]=gAddr;
					zhuanTxBuf[zhuanTxBuf[2]]=Tx_Check_Sums(zhuanTxBuf,zhuanTxBuf[2]);
					LOAR_DMA_tx(zhuanTxBuf,zhuanTxBuf[2]);
//				}
				
				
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
						UE155_video_Control();
					}
				}
				if(UE155.tx_stop_422_flag==0)//
				{
					KEY_Control();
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
						UE155_YG_Control();
					}
				}

//				//外置跟焦器
//				follow_focus_command();
//				if( lora_data_rx.follow_focus_state != 0 )	//给镜头板上的跟焦器使用
//				{
//					lora_data_tx.follow_focus_state = 0;
//					lora_data_tx.follow_focus_target_point = 0;
//					memset(lora_data_tx.follow_focus_go_point_time,0,sizeof(lora_data_tx.follow_focus_go_point_time));
//				}
				
				// 大疆稳定器数据更新
				DJI_SDK_TX.camera_stabilizer_control = 1;
	
				//dolly、pan、titl轴相同切换点
				point_switch_command();
				
				if( lora_data_tx.head == 0xA5 ){
					uint8_t BuffLen = sizeof(lora_data_tx);
					memcpy(Tx_Buf,&lora_data_tx,BuffLen);
					Tx_Buf[BuffLen-1]=Tx_Check_Sums(Tx_Buf,BuffLen-1);
					DMA_tx(Tx_Buf,BuffLen);//RS485返回数据
					lora_data_tx.back_tmp=0;
				}
			}
			else 	//	接收信息错误
			{
			}
		
		}
		else{
		}
		
		/* 重新赋值计数值，必须大于等于最大可能接收到的数据帧数目 */
		DMA_SetCurrDataCounter(DMA2_Stream5, sizeof(Rx_Buf)); 
		/* 再次打开DMA接收*/
		DMA_ClearFlag(DMA2_Stream5, DMA_IT_TCIF5);
		DMA_Cmd(DMA2_Stream5, ENABLE);
	}
}

void KEY_Control(void)
{
	//设置点
	if(lora_data_rx.key.is_set_PA)
	{
		Tx422_Buf[1]='M';
		Tx422_Buf[2]='0';
		Tx422_Buf[3]='1';
		Tx422_Buf[4]=0x0D;
		lora_data_tx.key.is_set_PA=1;
		run_stucture.At_PA=1;
		run_stucture.At_PB=0;
		run_stucture.At_PC=0;
		run_stucture.At_PD=0;
//		DMA_tx5(Tx422_Buf,5);
	}
	else if(lora_data_rx.key.is_set_PB)
	{
		Tx422_Buf[1]='M';
		Tx422_Buf[2]='0';
		Tx422_Buf[3]='2';
		Tx422_Buf[4]=0x0D;
		lora_data_tx.key.is_set_PB=1;
		run_stucture.At_PA=0;
		run_stucture.At_PB=1;
		run_stucture.At_PC=0;
		run_stucture.At_PD=0;
//		DMA_tx5(Tx422_Buf,5);
	}
	else if(lora_data_rx.key.is_set_PC)
	{
		Tx422_Buf[1]='M';
		Tx422_Buf[2]='0';
		Tx422_Buf[3]='3';
		Tx422_Buf[4]=0x0D;
		lora_data_tx.key.is_set_PC=1;
		run_stucture.At_PA=0;
		run_stucture.At_PB=0;
		run_stucture.At_PC=1;
		run_stucture.At_PD=0;
//		DMA_tx5(Tx422_Buf,5);
	}
	else if(lora_data_rx.key.is_set_PD)
	{
		Tx422_Buf[1]='M';
		Tx422_Buf[2]='0';
		Tx422_Buf[3]='4';
		Tx422_Buf[4]=0x0D;
		lora_data_tx.key.is_set_PD=1;
		run_stucture.At_PA=0;
		run_stucture.At_PB=0;
		run_stucture.At_PC=0;
		run_stucture.At_PD=1;
//		DMA_tx5(Tx422_Buf,5);
	}
	else
	{
		lora_data_tx.key.is_set_PA=0;
		lora_data_tx.key.is_set_PB=0;
		lora_data_tx.key.is_set_PC=0;
		lora_data_tx.key.is_set_PD=0;
	}
	
	//取消点
	if(lora_data_rx.key.is_reset_PA)
	{
		Tx422_Buf[1]='C';
		Tx422_Buf[2]='0';
		Tx422_Buf[3]='1';
		Tx422_Buf[4]=0x0D;
		lora_data_tx.key.is_reset_PA=1;
//		DMA_tx5(Tx422_Buf,5);
	}
	else if(lora_data_rx.key.is_reset_PB)
	{
		Tx422_Buf[1]='C';
		Tx422_Buf[2]='0';
		Tx422_Buf[3]='2';
		Tx422_Buf[4]=0x0D;
		lora_data_tx.key.is_reset_PB=1;
//		DMA_tx5(Tx422_Buf,5);
	}
	else if(lora_data_rx.key.is_reset_PC)
	{
		Tx422_Buf[1]='C';
		Tx422_Buf[2]='0';
		Tx422_Buf[3]='3';
		Tx422_Buf[4]=0x0D;
		lora_data_tx.key.is_reset_PC=1;
//		DMA_tx5(Tx422_Buf,5);
	}
	else if(lora_data_rx.key.is_reset_PD)
	{
		Tx422_Buf[1]='C';
		Tx422_Buf[2]='0';
		Tx422_Buf[3]='4';
		Tx422_Buf[4]=0x0D;
		lora_data_tx.key.is_reset_PD=1;
//		DMA_tx5(Tx422_Buf,5);
	}
	else
	{
		lora_data_tx.key.is_reset_PA=0;
		lora_data_tx.key.is_reset_PB=0;
		lora_data_tx.key.is_reset_PC=0;
		lora_data_tx.key.is_reset_PD=0;
	}
//	if(stop_auto_run_flag ==1 && run_stucture.run_auto==1)
//	{
//		lora_data_rx.key.run_auto=1;
//	}
		
	if(lora_data_rx.key.run_auto)//自动运行和停止
	{
		stop_auto_run_flag=0;
		lora_data_tx.key.run_auto=1;		//反馈
		if( dolly.yg_on==0 && ((pan.yg_on==0&&titl.yg_on==0 /*&&follow_focus_zoom.yg_on==0*/ )||run_stucture.syn_flag==0) )
		{
			if(run_stucture.run_auto)//车和云台停止（云台在不在运行停止都没有影响）
			{
				point_switch_struct.state = 0; //切换点状态清除
				run_stucture.run_auto=0;//往返运行标志清零		//往返运行标志
				lora_data_tx.decode.is_on_running=0;	//自动运行指示灯
				
				run_stucture.go_p1_flag=0;
				run_stucture.go_p2_flag=0;
				run_stucture.go_p3_flag=0;
				run_stucture.go_p4_flag=0;
				//修复A、B点与定点冲突问题
				run_stucture.go_left_flag=0;
				run_stucture.go_right_flag=0;
				
				Tx422_Buf[1]='P';
				Tx422_Buf[2]='5';
				Tx422_Buf[3]='0';
				Tx422_Buf[4]=0x0D;
				DMA_tx5(Tx422_Buf,5);//云台停止
				UE155.stop_flage=1;
				
				// 自复位电位器控制变焦停止
				Follow_Focus_Synchronous_Movement_Over();
				
				#ifdef STARTGTIME_0621		// 大疆稳定器同步停止1
				// DJI_SDK_TX.TxDataLen = 0;
				// DJI_SDK_TX.CommandReady = 1;
				Camera_Stabilizer_Speed_Control(0,0,0,0x80);
				DJI_Camera_Stabilizer_Synchronous_Movement_Over(0);
				DJI_SDK_DATA.follow_focus_syschronous_movement_state = 0;	// 跟焦器同步运行标志位
				#endif  //ENDGTIME_ 0621
				
				///////////////////////////////////////////
				if(run_stucture.ON)//车停止
				{
					if(dolly.lead)
					{
						dolly.dec=1;//车停止
						dolly.I_C=0;
					}
					else if(pan.lead)
					{
						pan.dec=1;
						pan.I_C=0;
					}
					else if(titl.lead)
					{
						titl.dec=1;
						titl.I_C=0;
					}
					else if(follow_focus_zoom.lead)
					{
						follow_focus_zoom.dec = 1;
						follow_focus_zoom.I_C = 0;
					}
				}
			}
			else
			{
				if(run_stucture.ON)//在运行时（运行到某个关键帧的过程）停止
				{
					Tx422_Buf[1]='P';
					Tx422_Buf[2]='5';
					Tx422_Buf[3]='0';
					Tx422_Buf[4]=0x0D;
		//			DMA_tx5(Tx422_Buf,5);//云台停止
					
					UE155.stop_flage=1;
					
					// 自复位电位器控制变焦
					Follow_Focus_Synchronous_Movement_Over();
					
					#ifdef STARTGTIME_0621		// 大疆稳定器同步停止2
					// DJI_SDK_TX.TxDataLen = 0;
					// DJI_SDK_TX.CommandReady = 1;
					Camera_Stabilizer_Speed_Control(0,0,0,0x80);
					DJI_Camera_Stabilizer_Synchronous_Movement_Over(0);
					DJI_SDK_DATA.follow_focus_syschronous_movement_state = 0;	// 跟焦器同步运行标志位
					#endif  //ENDGTIME_ 0621
					
					if(dolly.lead)
					{
						dolly.dec=1;
						dolly.I_C=0;
					}
					else if(pan.lead)
					{
						pan.dec=1;//车停止
						pan.I_C=0;
					}
					else if(titl.lead)
					{
						titl.dec=1;//车停止
						titl.I_C=0;
					}
					else if(follow_focus_zoom.lead)
					{
						follow_focus_zoom.dec = 1;
						follow_focus_zoom.I_C = 0;
					}
				}
				else
				{
					//启动时查看最近的点和停止时运行方向,设置目标点	
					find_near_point();
					
					////////////////////////////////////////////////////////////////////////////////////////////////////
					if(run_stucture.set_p1_flag&&run_stucture.go_p1_flag)//已经设置关键帧，暂停时，启动
					{
						run_stucture.run_auto=1;//往返运行标志
						lora_data_tx.decode.is_on_running=1;
						
						run_stucture.go_p1_flag=1;//运行到1点的标志
						run_stucture.go_p2_flag=0;//运行到2点的标志
						run_stucture.go_p3_flag=0;//运行到3点的标志
						run_stucture.go_p4_flag=0;//运行到4点的标志
						
						lora_data_tx.decode.At_PA=1;//按键显示灯
						lora_data_tx.decode.At_PB=0;//按键显示灯
						lora_data_tx.decode.At_PC=0;//按键显示灯
						lora_data_tx.decode.At_PD=0;//按键显示灯
						Go_Point(dolly.p1,pan.p1,titl.p1,tower.p1);
					}
					else if(run_stucture.set_p2_flag&&run_stucture.go_p2_flag)//已经设置关键帧，暂停时，启动
					{
						run_stucture.run_auto=1;//往返运行标志
						lora_data_tx.decode.is_on_running=1;
						
						run_stucture.go_p1_flag=0;//运行到1点的标志
						run_stucture.go_p2_flag=1;//运行到2点的标志
						run_stucture.go_p3_flag=0;//运行到3点的标志
						run_stucture.go_p4_flag=0;//运行到4点的标志
						
						lora_data_tx.decode.At_PA=0;//按键显示灯
						lora_data_tx.decode.At_PB=1;//按键显示灯
						lora_data_tx.decode.At_PC=0;//按键显示灯
						lora_data_tx.decode.At_PD=0;//按键显示灯
						Go_Point(dolly.p2,pan.p2,titl.p2,tower.p2);
					}
					else if(run_stucture.set_p3_flag&&run_stucture.go_p3_flag)//已经设置关键帧，暂停时，启动
					{
						run_stucture.run_auto=1;//往返运行标志
						lora_data_tx.decode.is_on_running=1;
						
						run_stucture.go_p1_flag=0;//运行到1点的标志
						run_stucture.go_p2_flag=0;//运行到2点的标志
						run_stucture.go_p3_flag=1;//运行到3点的标志
						run_stucture.go_p4_flag=0;//运行到4点的标志
						
						lora_data_tx.decode.At_PA=0;//按键显示灯
						lora_data_tx.decode.At_PB=0;//按键显示灯
						lora_data_tx.decode.At_PC=1;//按键显示灯
						lora_data_tx.decode.At_PD=0;//按键显示灯
						Go_Point(dolly.p3,pan.p3,titl.p3,tower.p3);
					}
					else if(run_stucture.set_p4_flag&&run_stucture.go_p4_flag)//已经设置关键帧，暂停时，启动
					{
						run_stucture.run_auto=1;//往返运行标志
						lora_data_tx.decode.is_on_running=1;
						
						run_stucture.go_p1_flag=0;//运行到1点的标志
						run_stucture.go_p2_flag=0;//运行到2点的标志
						run_stucture.go_p3_flag=0;//运行到3点的标志
						run_stucture.go_p4_flag=1;//运行到4点的标志
						lora_data_tx.decode.At_PA=0;//按键显示灯 
						lora_data_tx.decode.At_PB=0;//按键显示灯
						lora_data_tx.decode.At_PC=0;//按键显示灯
						lora_data_tx.decode.At_PD=1;//按键显示灯
						Go_Point(dolly.p4,pan.p4,titl.p4,tower.p4);
					}
					else if(run_stucture.set_p1_flag&&run_stucture.At_PA==0)//已经设置关键帧，启动运行到点1
					{
						run_stucture.run_auto=1;//往返运行标志
						lora_data_tx.decode.is_on_running=1;
						run_stucture.go_p1_flag=1;
						lora_data_tx.decode.At_PA=1;//按键显示灯
						lora_data_tx.decode.At_PB=0;//按键显示灯
						lora_data_tx.decode.At_PC=0;//按键显示灯
						lora_data_tx.decode.At_PD=0;//按键显示灯
						Go_Point(dolly.p1,pan.p1,titl.p1,tower.p1);		
					}
					else	if(run_stucture.set_p2_flag&&run_stucture.At_PB==0)
					{
						run_stucture.run_auto=1;//往返运行标志
						lora_data_tx.decode.is_on_running=1;
						run_stucture.go_p2_flag=1;
						lora_data_tx.decode.At_PA=0;//按键显示灯
						lora_data_tx.decode.At_PB=1;//按键显示灯
						lora_data_tx.decode.At_PC=0;//按键显示灯
						lora_data_tx.decode.At_PD=0;//按键显示灯
						Go_Point(dolly.p2,pan.p2,titl.p2,tower.p2);
					}
					else if(run_stucture.set_p3_flag&&run_stucture.At_PC==0)
					{
						run_stucture.run_auto=1;//往返运行标志
						lora_data_tx.decode.is_on_running=1;
						run_stucture.go_p3_flag=1;
						lora_data_tx.decode.At_PA=0;//按键显示灯
						lora_data_tx.decode.At_PB=0;//按键显示灯
						lora_data_tx.decode.At_PC=1;//按键显示灯
						lora_data_tx.decode.At_PD=0;//按键显示灯
						Go_Point(dolly.p3,pan.p3,titl.p3,tower.p3);
					}
					else if(run_stucture.set_p4_flag&&run_stucture.At_PD==0)
					{
						run_stucture.run_auto=1;//往返运行标志
						lora_data_tx.decode.is_on_running=1;
						run_stucture.go_p4_flag=1;
						lora_data_tx.decode.At_PA=0;//按键显示灯
						lora_data_tx.decode.At_PB=0;//按键显示灯
						lora_data_tx.decode.At_PC=0;//按键显示灯
						lora_data_tx.decode.At_PD=1;//按键显示灯
						Go_Point(dolly.p4,pan.p4,titl.p4,tower.p4);
					}
					
					else//没设关键帧时
					{
						run_stucture.run_auto=0;//往返运行标志
						lora_data_tx.decode.is_on_running=0;
					}
				}
			}
		}
	}
	else
	{
		lora_data_tx.key.run_auto=0;
	}
}

//运行到点
void UE155_GO_POINT(void)
{
	if(run_stucture.go_p1_flag)
	{
		Tx422_Buf[1]='R';
		Tx422_Buf[2]='0';
		Tx422_Buf[3]='1';
		Tx422_Buf[4]=0x0D;
		lora_data_tx.key.is_run_PA=1;
		DMA_tx5(Tx422_Buf,5);
		cs_422[8]++;
	}
	else if(run_stucture.go_p2_flag)
	{
		Tx422_Buf[1]='R';
		Tx422_Buf[2]='0';
		Tx422_Buf[3]='2';
		Tx422_Buf[4]=0x0D;
		lora_data_tx.key.is_run_PB=1;
		DMA_tx5(Tx422_Buf,5);
		cs_422[9]++;
	}
	else if(run_stucture.go_p3_flag)
	{
		Tx422_Buf[1]='R';
		Tx422_Buf[2]='0';
		Tx422_Buf[3]='3';
		Tx422_Buf[4]=0x0D;
		lora_data_tx.key.is_run_PC=1;
		DMA_tx5(Tx422_Buf,5);
		cs_422[10]++;
	}
	else if(run_stucture.go_p4_flag)
	{
		Tx422_Buf[1]='R';
		Tx422_Buf[2]='0';
		Tx422_Buf[3]='4';
		Tx422_Buf[4]=0x0D;
		lora_data_tx.key.is_run_PD=1;
		DMA_tx5(Tx422_Buf,5);
		cs_422[11]++;
	}
	else
	{
		lora_data_tx.key.is_run_PA=0;
		lora_data_tx.key.is_run_PB=0;
		lora_data_tx.key.is_run_PC=0;
		lora_data_tx.key.is_run_PD=0;
	}
}

void UE155_Get_Information(void)
{
	Tx422_Buf[1]='P';
	Tx422_Buf[2]='T';
	Tx422_Buf[3]='V';
	Tx422_Buf[4]=0x0D;
//	lora_data_tx.key.is_run_PB=1;
	DMA_chech_tx5(Tx422_Buf,5);
}

u8 Rx_Check_Sums(u8 *Rx_Data,u8 size)
{
	u8 Rx_i;
	u8 sum=0;
	for(Rx_i=0;Rx_i<size;Rx_i++)
	{
		sum=sum+Rx_Data[Rx_i];
	}
	if(sum==0)
		return 1;
	else
		return 0;	
}

u8 Tx_Check_Sums(u8 *Tx_Data,u8 size)
{
	u8 Tx_i=0,sum=0;
	for(;Tx_i<size;Tx_i++)
	{
		sum=sum+Tx_Data[Tx_i];
	}
		return ~sum+1;
}

u8 Check_v_AD_chuange(u8 data,u8 Record_data)
{
	if(data>Record_data)	
	{
		if(data-Record_data>1)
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
		if(Record_data-data>1)
		{
			return 1;
		}
		else
		{	
			return 0;
		}
	}
}
/*
*data:上一次摇杆的位置
*record_data:当前摇杆的位置
*
*/
u8 Check_YG_AD_chuange(u8 data,u8 Record_data)
{
	if(data>=Left_max&&data<=Right_min)//在中间位置变化不动
	{
		if(Record_data>=Left_max&&Record_data<=Right_min)
		{
			return 0; 
		}
	}
	if(data>Record_data)	
	{
		if(data-Record_data>1)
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
		if(Record_data-data>1)
		{
			return 1;
		}
		else
		{	
			return 0;
		}
	}
}
void UE155_video_Control(void)
{
	char buffer[10];
	u16	 iris_position,focus_position;
	
	unsigned char iris_ad_value = 0;
	unsigned char focus_ad_value = 0;
	unsigned short int ad_value_tmp = 0;
	ad_value_tmp = lora_data_rx.decode.iris;
	ad_value_tmp |= lora_data_rx.decode.iris_H << 8;
	iris_ad_value = ad_value_tmp >> 4;
	
	ad_value_tmp = lora_data_rx.decode.focus;
	ad_value_tmp |= lora_data_rx.decode.focus_H << 8;
	focus_ad_value = ad_value_tmp >> 4;
	
	
	if(Check_v_AD_chuange(Record_data.iris,iris_ad_value))
	{
		Record_data.iris=iris_ad_value;//记录
		iris_position=2730*iris_ad_value/255+0x555;
		sprintf(buffer, "%c%s%03X%c", 0x23, "AXF",iris_position,0x0D);
		memcpy(Tx422_Buf, buffer, strlen(buffer));
		DMA_tx5(Tx422_Buf,strlen(buffer));
	}
	else if(Check_v_AD_chuange(Record_data.focus,focus_ad_value))
	{
		Record_data.focus=focus_ad_value;//记录
		focus_position=2730*focus_ad_value/255+0x555;
		sprintf(buffer, "%c%s%03X%c", 0x23, "AXI",focus_position,0x0D);
		memcpy(Tx422_Buf, buffer, strlen(buffer));
		DMA_tx5(Tx422_Buf,strlen(buffer));
	}
	else if((lora_data_rx.key.focus_auto&&UE155.focus_auto==0)||(lora_data_rx.key.focus_auto==0&&UE155.focus_auto)||UE155.focus_auto==3)//对焦
	{
		if(lora_data_rx.key.focus_auto)//打开自动
		{
			UE155.focus_auto=1;
			lora_data_tx.key.focus_auto=1;
			Tx422_Buf[1]='D';
			Tx422_Buf[2]='1';
			Tx422_Buf[3]='1';
			Tx422_Buf[4]=0x0D;
			DMA_tx5(Tx422_Buf,5);//sizeof(Tx422_Buf)
		}
		else//打开手动
		{
			UE155.focus_auto=0;
			lora_data_tx.key.focus_auto=0;
			Tx422_Buf[1]='D';
			Tx422_Buf[2]='1';
			Tx422_Buf[3]='0';		
			Tx422_Buf[4]=0x0D;
			DMA_tx5(Tx422_Buf,5);//sizeof(Tx422_Buf)
			
		}
	}
	else if((lora_data_rx.key.iris_auto&&UE155.iris_auto==0)||(lora_data_rx.key.iris_auto==0&&UE155.iris_auto)||UE155.iris_auto==3)//对焦
	{
		if(lora_data_rx.key.iris_auto)//打开自动
		{
			UE155.iris_auto=1;
			lora_data_tx.key.iris_auto=1;
			Tx422_Buf[1]='D';
			Tx422_Buf[2]='3';
			Tx422_Buf[3]='1';
			Tx422_Buf[4]=0x0D;
			DMA_tx5(Tx422_Buf,5);//sizeof(Tx422_Buf)
		}
		else//打开手动
		{
			UE155.iris_auto=0;
			lora_data_tx.key.iris_auto=0;
			Tx422_Buf[1]='D';
			Tx422_Buf[2]='3';
			Tx422_Buf[3]='0';	
			Tx422_Buf[4]=0x0D;
			DMA_tx5(Tx422_Buf,5);//sizeof(Tx422_Buf)		
			
//			{
//				unsigned char pos = 0;
//				pos = 0;
//				Tx422_Buf[pos++] = 0x23;
//				Tx422_Buf[pos++] = 'I';
//				Tx422_Buf[pos++] = 'N';
//				Tx422_Buf[pos++] = 'S';
//				Tx422_Buf[pos++] = '0';
//				Tx422_Buf[pos++] = 0x0D;
//				DMA_tx5(Tx422_Buf,pos);
//				pos = 0;
//				Tx422_Buf[pos++] = 0x23;
//				Tx422_Buf[pos++] = 'D';
//				Tx、422_Buf[pos++] = '6';
//				Tx422_Buf[pos++] = '0';
//				Tx422_Buf[pos++] = 0x0D;
//				DMA_tx5(Tx422_Buf,pos);
//			}
		}
	}
}
void UE155_YG_Control(void)//DMA发送数据
{
	char buffer[20];
//	//限速
//	if(Check_v_AD_chuange(Record_data.v_pan,lora_data_rx.ad_val.v_pan))
//	{
//		Record_data.v_pan=lora_data_rx.ad_val.v_pan;//记录
//		v_pan_max=40*lora_data_rx.ad_val.v_pan/255+8;
//	}
//	if(Check_v_AD_chuange(Record_data.v_titl,lora_data_rx.ad_val.v_titl))
//	{
//		Record_data.v_titl=lora_data_rx.ad_val.v_titl;//记录
//		v_titl_max=40*lora_data_rx.ad_val.v_titl/255+8;
//	}
	
	//检测AD是否改变
	if(Check_YG_AD_chuange(Record_data.pan,lora_data_rx.ad_val.pan)||Check_YG_AD_chuange(Record_data.titl,lora_data_rx.ad_val.titl))
	{
		Record_data.pan=lora_data_rx.ad_val.pan;//记录
		Record_data.titl=lora_data_rx.ad_val.titl;//记录
		
		if(lora_data_rx.ad_val.pan<Left_max)//摇杆向左
		{
			if(lora_data_rx.ad_val.pan<Left_min)//最小值区域
			{
				lora_data_rx.ad_val.pan=Left_min;
			}
			UE155_pan_V=49-(Left_max-lora_data_rx.ad_val.pan)*v_pan_max/(Left_max-Left_min);//等比例映射	
		}
		else if(lora_data_rx.ad_val.pan>Right_min)//摇杆向右
		{
			if(lora_data_rx.ad_val.pan>Right_max)//最大值区域
			{
				lora_data_rx.ad_val.pan=Right_max;
			}
			UE155_pan_V=(lora_data_rx.ad_val.pan-Right_min)*v_pan_max/(Right_max-Right_min)+51;//等比例映射	
		}
		else//中间范围
		{
			UE155_pan_V=50;
		}
		
		if(lora_data_rx.ad_val.titl<Left_max)//摇杆向左
		{
			if(lora_data_rx.ad_val.titl<Left_min)//最小值区域
			{
				lora_data_rx.ad_val.titl=Left_min;
			}
			UE155_titl_V=49-(Left_max-lora_data_rx.ad_val.titl)*v_titl_max/(Left_max-Left_min);//等比例映射
//			UE155_titl_V=(lora_data_rx.ad_val.titl-Left_min)*48/(Left_max-Left_min)+1;//等比例映射
		}
		else if(lora_data_rx.ad_val.titl>Right_min)//摇杆向右
		{
			if(lora_data_rx.ad_val.titl>Right_max)//最大值区域
			{
				lora_data_rx.ad_val.titl=Right_max;
			}
			UE155_titl_V=(lora_data_rx.ad_val.titl-Right_min)*v_titl_max/(Right_max-Right_min)+51;//等比例映射	
		}
		else//中间范围
		{
			UE155_titl_V=50;
		}
		//	UPVSPan Tilt SpeedControl:	#PTS[Data1][Data2], UE155_pan_V, UE155_titl_V
		sprintf(buffer, "%c%s%02d%02d%c", 0x23, "PTS", UE155_pan_V,UE155_titl_V,0x0D);
		memcpy(Tx422_Buf, buffer, strlen(buffer));
		
		DMA_tx5(Tx422_Buf,strlen(buffer));
		//位置改变
		if(UE155.On_off)
		{
			run_stucture.At_PA=0;
			run_stucture.At_PB=0;
			run_stucture.At_PC=0;
			run_stucture.At_PD=0;
			lora_data_tx.decode.At_PA=0;//按键显示灯
			lora_data_tx.decode.At_PB=0;//按键显示灯
			lora_data_tx.decode.At_PC=0;//按键显示灯
			lora_data_tx.decode.At_PD=0;//按键显示灯
		}
	}
	else if(Check_YG_AD_chuange(Record_data.zoom,lora_data_rx.ad_val.zoom))
	{
		Record_data.zoom=lora_data_rx.ad_val.zoom;//记录当前值
		
		if(lora_data_rx.ad_val.zoom<Left_max)//摇杆向左
		{
			if(lora_data_rx.ad_val.zoom<Left_min)//最小值区域
			{
				lora_data_rx.ad_val.zoom=Left_min;
			}
		//	UE155_zoom_V=(Left_max-lora_data_rx.ad_val.zoom)*(48-v_zoom_max)/(Left_max-Left_min)+1;//等比例映射 
			UE155_zoom_V=49-(Left_max-lora_data_rx.ad_val.zoom)*v_zoom_max/(Left_max-Left_min);//等比例映射
		}
		else if(lora_data_rx.ad_val.zoom>Right_min)//摇杆向右
		{
			if(lora_data_rx.ad_val.zoom>Right_max)//最大值区域
			{
				lora_data_rx.ad_val.zoom=Right_max;
			}
			UE155_zoom_V=(lora_data_rx.ad_val.zoom-Right_min)*v_zoom_max/(Right_max-Right_min)+51;//等比例映射	
		}
		else//中间范围
		{
			UE155_zoom_V=50;
		}
		sprintf(buffer, "%c%s%02d%c", 0x23, "Z", UE155_zoom_V,0x0D);//把十六进制转ASCILL
		memcpy(Tx422_Buf, buffer, strlen(buffer));
		
		DMA_tx5(Tx422_Buf,strlen(buffer));
		
	}
}

void DMA_tx5(uint8_t *data,uint16_t size)  //DMA发送数据
{  
		if(UE155.On_off==1)//球机连接时才发送
		{
			/* 设置传输数据长度 */  
			DMA_SetCurrDataCounter(DMA1_Stream7,size);  
			/* 打开DMA,开始发送 */  
			DMA_Cmd(DMA1_Stream7,ENABLE);  
			UE155.tx_stop_422_flag=1;//已经发送标志，等待发送完才可以继续发送
			UE155.i_stop_422_flag=0;
		}
} 

//422
void DMA1_Stream7_IRQHandler(void) //DMA发送完成中断
{
	unsigned int tims=0;
	
	if(DMA_GetITStatus(DMA1_Stream7,DMA_IT_TCIF7) != RESET) 
	{
		/* 清除标志位 */
		DMA_ClearFlag(DMA1_Stream7,DMA_IT_TCIF7);  
		while ((UART5->SR & 0X40) == 0)
		{
			tims++;
			if(tims > 0xFFF0)break;
		}//等待串口无数据
		/* 关闭DMA */
		DMA_Cmd(DMA1_Stream7,DISABLE);

	}
}

void DMA_chech_tx5(uint8_t *data,uint16_t size) //用于检测是否连接球机的422发送
{
	/* 设置传输数据长度 */  
    DMA_SetCurrDataCounter(DMA1_Stream7,size);  
    /* 打开DMA,开始发送 */  
    DMA_Cmd(DMA1_Stream7,ENABLE);
}


void TX422(void)
{
	Tx422_Buf[1]='D';
	Tx422_Buf[2]='3';
	Tx422_Buf[3]='1';
	Tx422_Buf[4]=0x0D;
	DMA_tx5(Tx422_Buf,5);//sizeof(Tx422_Buf)
}
void TX422_run_time(u8 time)
{
	if(lora_data_rx.key.syn_flag)//球机同步开关
	{
		char buffer[10];
		sprintf(buffer, "%c%s%03X%c", 0x23, "UPVS", time,0x0D);
		memcpy(Tx422_Buf, buffer, strlen(buffer));
		DMA_tx5(Tx422_Buf,9);//sizeof(Tx422_Buf)
		UE155.go_point_flag=1;//定时启动标志
		run_stucture.At_PA=0;
		run_stucture.At_PB=0;
		run_stucture.At_PC=0;
		run_stucture.At_PD=0;
		
		cs_422[2]++;
	}
	
}

void Check_position(void)
{
	UE155_Get_Information();//获取球机当前位置
	UE155.check_position=1;
}

void Record_Coordinates(void)
{
	if(UE155.read_flge)
	{
		cs_422[6]++;
		if((Rx422_Buf[0]=='p'&&Rx422_Buf[1]=='T'&&Rx422_Buf[2]=='V')||(Rx422_Buf[4]=='p'&&Rx422_Buf[5]=='T'&&Rx422_Buf[6]=='V'))
		{
			UE155_time2=0;
			cs_422[7]++;
			if(UE155.read_flge1)
			{
				memcpy(P1_position,Rx422_Buf,25);
				UE155.read_flge1=UE155.read_flge=0;
			}
			else if(UE155.read_flge2)
			{
				memcpy(P2_position,Rx422_Buf,25);
				UE155.read_flge2=UE155.read_flge=0;
			}
			else if(UE155.read_flge3)
			{
				memcpy(P3_position,Rx422_Buf,25);
				UE155.read_flge3=UE155.read_flge=0;
			}
			else if(UE155.read_flge4)
			{
				memcpy(P4_position,Rx422_Buf,25);
				UE155.read_flge4=UE155.read_flge=0;
			}
		}
	}
}

void ABStop(){
	
	if(run_stucture.ON)//在运行时（运行到某个关键帧的过程）停止
	{
		Tx422_Buf[1]='P';
		Tx422_Buf[2]='5';
		Tx422_Buf[3]='0';
		Tx422_Buf[4]=0x0D;
		DMA_tx5(Tx422_Buf,5);//云台停止
		UE155.stop_flage=1;
		if(dolly.lead)
		{
			dolly.dec=1;
			dolly.I_C=0;
		}
		else if(tower.lead)
		{
			tower.dec=1;//车停止
			tower.I_C=0;
		}
	}
}


