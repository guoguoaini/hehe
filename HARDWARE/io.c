#include "io.h" 
#include "delay.h"
//初始化PF9和PF10为输出口.并使能这两个口的时钟		    
//LED IO初始化
u16 powertmp=0;

void Gpio_Init(void)	//B0控制正反向,B1接收运行错误信号
{    	 	
	GPIO_InitTypeDef  GPIO_InitStructure;

	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
  RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE);
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);
	 RCC_APB1PeriphClockCmd(RCC_APB1Periph_PWR  , ENABLE);
	
  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_1|GPIO_Pin_5|GPIO_Pin_6;		//伺服电机方向控制IO					
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;
  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;//100M
  GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_DOWN;//下拉;
  GPIO_Init(GPIOA, &GPIO_InitStructure);
	
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_4;		//伺服电机方向控制IO					
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;
  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;//100M
  GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;//上拉;
  GPIO_Init(GPIOA, &GPIO_InitStructure);
	
  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_5;		//步进电机方向控制IO					
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;
  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;//100M
  GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_DOWN;//下拉;
  GPIO_Init(GPIOB, &GPIO_InitStructure);
	
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_2|GPIO_Pin_3;			//Tower 限位
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_25MHz;//100M
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;//下拉;
	GPIO_Init(GPIOC, &GPIO_InitStructure);
	
//	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_4;									//pan右限制
//	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN;	
//	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_25MHz;//100M
//	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;//下拉;
//	GPIO_Init(GPIOC, &GPIO_InitStructure);

//	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_5;								//pan左限制
//	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN;
//	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_25MHz;//100M
//	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;//下拉;
//	GPIO_Init(GPIOC, &GPIO_InitStructure);
	
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_4;			//LORA_AUX
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN;
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;//100M
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;
	GPIO_Init(GPIOB, &GPIO_InitStructure);
	
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_11|GPIO_Pin_1;			
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN;
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
	GPIO_Init(GPIOB, &GPIO_InitStructure); 
	{	//拨码开关
		#if XT5
		GPIO_InitStructure.GPIO_Pin = GPIO_Pin_14; 					//GPIO	PC14 拨码开关1号
		GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN;		   	//复用功能
		GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;	  //速度50MHz
		GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;		  //推挽复用输出
		GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;				//上拉
		GPIO_Init(GPIOC, &GPIO_InitStructure);				   		//初始化
		
		GPIO_InitStructure.GPIO_Pin = GPIO_Pin_8; 					//GPIO	PC8 拨码开关2号
		GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN;		   	//复用功能
		GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;	  //速度50MHz
		GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;		  //推挽复用输出
		GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;				//上拉
		GPIO_Init(GPIOC, &GPIO_InitStructure);				   		//初始化	
		
		GPIO_InitStructure.GPIO_Pin = GPIO_Pin_15; 					//GPIO	PA15 拨码开关3号
		GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN;		   	//复用功能
		GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;	  //速度50MHz
		GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;		  //推挽复用输出
		GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;				//上拉
		GPIO_Init(GPIOA, &GPIO_InitStructure);				   		//初始化
		#endif
		
		#if (FM6||DJI)
	/*	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_4; 					//GPIO 拨码开关1号
		GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN;		   	//复用功能
		GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;	  //速度50MHz
		GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;		  //推挽复用输出
		GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;				//上拉
		GPIO_Init(GPIOC, &GPIO_InitStructure);				   		//初始化
		
		GPIO_InitStructure.GPIO_Pin = GPIO_Pin_5; 					//GPIO 拨码开关2号
		GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN;		   	//复用功能
		GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;	  //速度50MHz
		GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;		  //推挽复用输出
		GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;				//上拉
		GPIO_Init(GPIOC, &GPIO_InitStructure);				   		//初始化	
		
		GPIO_InitStructure.GPIO_Pin = GPIO_Pin_7; 					//GPIO 拨码开关3号
		GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN;		   	//复用功能
		GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;	  //速度50MHz
		GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;		  //推挽复用输出
		GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;				//上拉
		GPIO_Init(GPIOA, &GPIO_InitStructure);				   		//初始化*/
		PWR_BackupAccessCmd(ENABLE);
		RCC_LSEConfig(RCC_LSE_OFF);
		
		GPIO_InitStructure.GPIO_Pin = GPIO_Pin_14; 					//GPIO	PC14 拨码开关1号
		GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN;		   	//复用功能
		GPIO_InitStructure.GPIO_Speed = GPIO_Speed_2MHz;	  //速度50MHz
		GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;				//上拉
		GPIO_Init(GPIOC, &GPIO_InitStructure);				   		//初始化
		
		PWR_BackupAccessCmd(DISABLE);
		
		GPIO_InitStructure.GPIO_Pin = GPIO_Pin_8; 					//GPIO	PC8 拨码开关2号
		GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN;		   	//复用功能
		GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;	  //速度50MHz
		GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;		  //推挽复用输出
		GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;				//上拉
		GPIO_Init(GPIOC, &GPIO_InitStructure);				   		//初始化	
		
		GPIO_InitStructure.GPIO_Pin = GPIO_Pin_15; 					//GPIO	PA15 拨码开关3号
		GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN;		   	//复用功能
		GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;	  //速度50MHz
		GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;		  //推挽复用输出
		GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;				//上拉
		GPIO_Init(GPIOA, &GPIO_InitStructure);				   		//初始化
		#endif
		
		#if FM36
		GPIO_InitStructure.GPIO_Pin = GPIO_Pin_15; 					//GPIO	PA15 频段开关
		GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN;		   	//复用功能
		GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;	  //速度50MHz
		GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;		  //推挽复用输出
		GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;				//上拉
		GPIO_Init(GPIOA, &GPIO_InitStructure);				   		//初始化
		#endif
		
		GPIO_InitStructure.GPIO_Pin = GPIO_Pin_12;		//通信指示灯		
		GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;
		GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;//100M
		GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_DOWN;//下拉;
		GPIO_Init(GPIOB, &GPIO_InitStructure);
		
		GPIO_InitStructure.GPIO_Pin = GPIO_Pin_13;		//通信指示灯		
		GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;
		GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;//100M
		GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_DOWN;//下拉;
		GPIO_Init(GPIOB, &GPIO_InitStructure);
		
	}
}
//add by hwz adc init
//初始化ADC
void Adc_Init(void)
{
		GPIO_InitTypeDef GPIO_InitStructure;
		ADC_CommonInitTypeDef ADC_CommonInitStructure;
		NVIC_InitTypeDef NVIC_InitStructure;
		ADC_InitTypeDef ADC_InitStructure;
	
		RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB , ENABLE); //使能GPIOB时钟
		RCC_APB2PeriphClockCmd(RCC_APB2Periph_ADC1, ENABLE);    

		  //先初始化ADC1通道8IO口
		GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0 ; 							//PB0~1 通道
		GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AN;           //模拟输入
		GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;       //不带上下拉
		GPIO_Init(GPIOB, &GPIO_InitStructure);
	
	  RCC_APB2PeriphResetCmd(RCC_APB2Periph_ADC1, ENABLE);  //ADC1复位
		RCC_APB2PeriphResetCmd(RCC_APB2Periph_ADC1, DISABLE); //复位结束
	
		ADC_CommonInitStructure.ADC_Mode = ADC_Mode_Independent;                      //独立模式
		ADC_CommonInitStructure.ADC_TwoSamplingDelay = ADC_TwoSamplingDelay_5Cycles; //两个采样阶段之间的延迟5个时钟
		ADC_CommonInitStructure.ADC_DMAAccessMode = ADC_DMAAccessMode_Disabled; //DMA失能
		ADC_CommonInitStructure.ADC_Prescaler = ADC_Prescaler_Div4;                   //预分频4分频。ADCCLK=PCLK2/4=84/4=21Mhz,ADC时钟最好不要超过36Mhz
		ADC_CommonInit(&ADC_CommonInitStructure);                                     //初始化

		ADC_InitStructure.ADC_Resolution = ADC_Resolution_12b;                      //12位模式
		ADC_InitStructure.ADC_ScanConvMode = DISABLE;                                //非扫描（开启DMA传输要设置扫描）
		ADC_InitStructure.ADC_ContinuousConvMode = DISABLE;                          //开启连续转换（开启DMA传输要设置连续转换）
		ADC_InitStructure.ADC_ExternalTrigConvEdge = ADC_ExternalTrigConvEdge_None; //禁止触发检测，使用软件触发
	//	ADC_InitStructure.ADC_ExternalTrigConv=0;//可以正确右对齐
		ADC_InitStructure.ADC_DataAlign = ADC_DataAlign_Right;                      //右对齐
		ADC_InitStructure.ADC_NbrOfConversion = 1;                                 //16个转换在规则序列中
		ADC_Init(ADC1, &ADC_InitStructure);  

	//	ADC_RegularChannelConfig(ADC1, ADC_Channel_8, 9, ADC_SampleTime_144Cycles);   //res[8]-PB0
		ADC_Cmd(ADC1, ENABLE); //开启AD转换器
}

static u16 Get_Adc(void)   
{
	  	//设置指定ADC的规则组通道，一个序列，采样时间	ADC_RegularChannelConfig(ADC1, ch, 1, ADC_SampleTime_480Cycles );	//ADC1,ADC通道,480个周期,提高采样时间可以提高精确度			    
  ADC_RegularChannelConfig(ADC1, ADC_Channel_8, 1, ADC_SampleTime_480Cycles);   //res[8]-PB0
	ADC_SoftwareStartConv(ADC1);		//使能指定的ADC1的软件转换启动功能	
	 
	while(!ADC_GetFlagStatus(ADC1, ADC_FLAG_EOC ));//等待转换结束

	return ADC_GetConversionValue(ADC1);	//返回最近一次ADC1规则组的转换结果
}

//获取通道ch的转换值，取times次,然后平均 
//ch:通道编号
//times:获取次数
//返回值:通道ch的times次转换结果平均值
u16 Get_Adc_Average(void)
{
	u32 temp_val=0;
	u8 t;
	for(t=0;t<20;t++)
	{
		temp_val+=Get_Adc();
		delay_ms(5);
	}
	return temp_val/20;
}
