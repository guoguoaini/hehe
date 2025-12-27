#include "sys.h"
#include "delay.h"
#include "usart.h"
#include "io.h" 
#include "beep.h"
#include "timer.h"
#include "math.h"
#include "control.h"
#include "lora.h"
#include "dji_sdk.h"
#include "addr_entry_device.h"
#include "followfocus.h"
#include "stepper_motor_follow_focus.h"
#include "decode.h"
#include "servo_motor.h"
#include "iwdg.h"
#include "stepper_motor.h"

DJI_SDK_RX_STRUCT DJI_SDK_RX;
DJI_SDK_TX_STRUCT DJI_SDK_TX;
DJI_SDK_DATA_STRUCT DJI_SDK_DATA;
lora_rxdata_type_t lora_data_rx;
lora_txdata_type_t lora_data_tx = {0};
u8 dog_flag=0;
uint8_t last_syn_flag =0;
RCC_ClocksTypeDef get_rcc_clock;    //获取系统时钟状态

void sys_data_init(void);


int main(void)

{
	
	
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2); //设置系统中断优先级分组2
    delay_init(168);                                //延时初始化

    RCC_GetClocksFreq(&get_rcc_clock);  
		Gpio_Init();
		Adc_Init();																			//adc初始化
    uart_init(115200);                              //串口初始化波特率为115200 串口1 RS485
		lora_E22_GPIO_init();
		lora_E22_init(115200); // lora初始化 串口6
		lora_E28_GPIO_init(); //
		lora_E28_init(115200); //lora初始化 串口4
  //  lora_GPIO_init();				//引脚初始化
  //  lora_init(115200); // lora初始化 串口4

		uart_init2(19200);
   // uart_init5(9600); //串口初始化波特率为9600 跟球机串口有关 串口5网口
  //  DMA_Tx5_Init();
	
	//	uart_init3(115200);	//外置跟焦器,串口初始化
		{	// CAN初始化,波特率1000Kbps,大疆稳定器SDK通信
			#if DJI_ENABLE
			CAN1_Mode_Init(CAN_SJW_1tq, CAN_BS2_3tq, CAN_BS1_10tq, 3, CAN_Mode_Normal); //大疆稳定器，can通信
			#endif
		}
		// Decode_Init();	//编码器IO初始化
		
		//tick定时器
    TIM12_Int_Init(1000 - 1, 84 - 1); //定时器时钟 84 M，分频系数 84 ，所以84M/84=1000Khz的计数频率，计数1000次为1ms
    TIM7_Int_Init(100 - 1, 84 - 1);   // 100 ns 中断一次

    // 4M/
    // TIM9_CH2_PWM_Init(1000-1,21-1);	//定时器9PWM输出,dolly
//    TIM10_CH1_PWM_Init(1000 - 1, 21 - 1); //定时器10PWM输出,dolly，三个电机的PWM控制,4K
//    TIM2_CH2_PWM_Init(1000 - 1, 21 - 1);  //定时器2PWM输出,PAN
		#if XT5
    TIM3_CH2_PWM_Init(1000 - 1, 21 - 1);  //定时器3PWM输出,TITL
		#endif
//    TIM5_CH1_PWM_Init(1000 - 1, 21 - 1);  //定时器5PWM输出,tower
		
		//动态设置高电平的时间
    // TIM_SetCompare2(TIM9,100);	
    TIM_SetCompare1(TIM10, 100);		//设置pwm高电平时间
//    TIM_SetCompare2(TIM2, 200);
		#if XT5
    TIM_SetCompare2(TIM3, 200);
		#endif
//    TIM_SetCompare1(TIM5, 100);
   
    SetPWM(50000);  //设置dolly的频率		//设置pwm的频率
//    SetPWM2(50000); //设置PAN的频率
		#if XT5
    SetPWM3(50000); //设置TITL的频率
		#endif
//    SetPWM5(50000); //设置tower的频率
    
    TIM_Cmd(TIM10,DISABLE); 	//失能定时器   change by hwz 20230308
    // TIM_Cmd(TIM10, DISABLE); //失能定时器
//    TIM_Cmd(TIM2, DISABLE);  //失能定时器
		#if XT5
    TIM_Cmd(TIM3, DISABLE);  //失能定时器
		#endif
//    TIM_Cmd(TIM5, DISABLE);  //失能定时器
		
		#if STEPPER_MOTOR_FOLLOW_FOCUS_ENABLE // 步进电机版跟焦器
    TIM4_CH1_PWM_Init(1000 - 1, 21 - 1);  //定时器4PWM输出,,follow_focus_zoom
		TIM_SetCompare1(TIM4, 200);
		SetPWM4(50000); //设置 follow_focus_zoom 的频率
		TIM_Cmd(TIM4, DISABLE);  //失能定时器
		#endif
 		
    delay_ms(10);

//    UE155.focus_auto = 3; //复位
//    UE155.iris_auto = 3;
		
//    UE155.Check_wiring = 1;

    // dolly.M_max = 3588; //最大速度	//电子齿轮比分子 218，使用电压15V，得到最大转速
		dolly.M_max = 2500; //XT5-R	115	800
		//dolly.M_max = 400; //FM6	22	800

    // XT-30
    // dolly.M_max=1800;	//最大速度	//电子齿轮比分子85，使用电压15V，得到最大转速，数值在往下，就控制不了了
		// dolly.M_max = 1000; //最大速度	//电子齿轮比分子85，使用电压24V，得到最大转速，数值在往下，就控制不了了；24V的参数可以兼容到15V使用

//    tower.M_max = 2000;             //最大重装载值，值越小速度越快
//    pan.M_max = 1800;               //最大重装载值，值越小速度越快
 //   titl.M_max = 1800;              //最大重装载值，值越小速度越快
 //   follow_focus_zoom.M_max = 1200; //最大重装载值，值越小速度越快
    run_stucture.syn_flag = lora_data_rx.key.syn_flag;
		
		TIM_Cmd(TIM7, ENABLE);
		TIM_Cmd(TIM12, ENABLE); //使能计数，运行时间，球机第二条指令发送
		
		GPIO_ResetBits(GPIOA, GPIO_Pin_4);
		GPIO_ResetBits(GPIOB, GPIO_Pin_14);
		delay_ms(100);
		GPIO_SetBits(GPIOA, GPIO_Pin_4);
		GPIO_SetBits(GPIOB, GPIO_Pin_14);
		Camera_Stabilizer_Set_Push_Parameters_Flag(0x02); // 停止大疆稳定器数据推送,需要时自己读取
		delay_ms(800);
		sys_data_init();
			powertmp=Get_Adc_Average();
			if(powertmp < 2000)		//使用电池
			{
				AutoLimit.I_MAX=1800;
				AutoLimit.MOTO_Position=4000;
				motor_set_speed1();
			}
			else								//使用外部24V供电
			{
				AutoLimit.I_MAX=2500;
				AutoLimit.MOTO_Position=3000;
				motor_set_speed2();

			}
			delay_ms(150);
		

		
		systick_CountMode(); //不能再调用delay_us()和delay_ms()函数
			
		Motor_Direction_Init(); //步进电机方向引脚初始化
		TIM_Config();	        // 步进电机脉冲初始化15KHz,50%占空比	
			
		lora_data_tx.key.REC_led=1;
//		lora_data_rx.key.run_auto=0;	
//		run_stucture.run_auto = 0;
//		dolly.dec = 1;
//		dolly.I_C = 0; // 0则停止，1则运行到位置再停止				
		IWDG_Init(4,1000);//初始化看门狗喂狗  (4*2^4)*1000/32=1000ms=2s 设置看门狗的溢出时间为2秒
    while (1) {
			
		
			if (dolly.ON == 0 && pan.ON == 0 && titl.ON == 0) {					//都没运行就同步？
					run_stucture.syn_flag = lora_data_rx.key.syn_flag;
			}

			timer_event_handle();		//亮灯跟检测拨码开关，配置lora
//			MAX_V_calculation();  // 计算各个轴的限速值包括小车，云台左右垂直，和升降，计算速度，如果超过最大限速值，则
//			Set_zoom_cntl_focus_speed();
			if (RX_on_flage == 0) // 检测一段时间没有数据进入串口证明断开了	RX_on_flage置1（lora 收到数据正常，进行遥控控制
			{
					YG_control(); // 摇杆控制
			} else {
					if (dolly.yg_on) // 遥控器断线,停止运行
					{
							dolly.dec = 1;
							dolly.I_C = 0;
					} else
							;
			}
	
//			{	// 外置跟焦器
//				#if FOLLOW_FOCUS_ENABLE	// 无刷直流电机版跟焦器
//				follow_focus_command_handle();
//				#endif

//				#if STEPPER_MOTOR_FOLLOW_FOCUS_ENABLE // 步进电机版跟焦器
//				stepper_motor_control_hanedle(); 
//				#endif
//			}
		//	DJI_Follow_Focus_Moto_Set();
			Car_Auto_Set_Limit_Point();
			if(dog_flag ==1)
			{
				dog_flag=0;
				IWDG_FEED();//喂狗
			}
    }
}

void sys_data_init(void){
	
	//速度最小不能为零
	dolly.V_MAX_I_C = 1;
	pan.V_MAX_I_C = 1;
	titl.V_MAX_I_C = 1;
	tower.V_MAX_I_C = 1;
	follow_focus_zoom.V_MAX_I_C = 1;
	
	lora_data_rx.ad_val.zoom = 127;
	lora_reg.change_address.value = 0xFF;							//配置lora用的
	stepper_motor_control_data.limit.motor_ready = 1; //步进电机驱动准备完成(TIM4)
}

void System_Reset(void) {
	__set_FAULTMASK(1); //关闭所有中断
	NVIC_SystemReset(); //进行软件复位
}

