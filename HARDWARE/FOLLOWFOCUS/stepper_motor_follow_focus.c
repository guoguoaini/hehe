
#include "stepper_motor_follow_focus.h"
#include "followfocus.h"
#include "io.h" 
#include "lora.h"	
#include "timer.h"
#include "control.h"

/******************************************************************************/
rx_data_struct rx_motor_data;
tx_data_struct tx_motor_data;
usart_state_struct usart_state;
stepper_motor_control_struct stepper_motor_control_data;
/******************************************************************************/

void strpper_motor_follow_Focus_data_init(void)
{
	tx_motor_data.head = 0xAF;
	tx_motor_data.addr = 0x01;
	
	memset(&rx_motor_data,0,sizeof(rx_motor_data));
}

/******************************************************************************/
unsigned char motor_rx_check_sum( unsigned char *Rx_Data, unsigned int size)
{
	unsigned int Rx_i;
	unsigned char sum=0;
	for(Rx_i=0;Rx_i<size;Rx_i++)
	{
		sum=sum+Rx_Data[Rx_i];
	}
	if(sum==0)
		return 1;
	else
		return 0;	
}
/******************************************************************************/
unsigned char motor_check_locat(unsigned char *check_dat)
{
	unsigned char loop = 0;
	unsigned char len = 5;
	for(loop=0;loop<len;loop++)
	{
		if( check_dat[loop]==0xAF )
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
/******************************************************************************/
#if STEPPER_MOTOR_FOLLOW_FOCUS_ENABLE
void USART3_IRQHandler(void)     //串口中断服务程序
{
	if(USART_GetITStatus(USART3, USART_IT_TC) != RESET)	//若有发送完成中断  
	{  
		USART_ClearITPendingBit(USART3, USART_FLAG_TC);	//清除发送完成中断标志
		USART_ClearITPendingBit(USART3, USART_IT_TC);	//清除发送完成中断标志
		USART_ITConfig(USART3, USART_IT_TC, DISABLE);
		MOTOR_RS485_RX_EN; //切换为RS485接收模式
	}

	if(USART_GetITStatus(USART3, USART_IT_IDLE) != RESET)  //接收中断(接收到的数据必须是结尾)
	{
		unsigned char locat = 0;
		unsigned short allLen = 0;
		
		USART3->SR;  
		USART3->DR;
		i_Rx3_Buf = 0;
		
		/* 关闭DMA ，防止干扰 */
		DMA_Cmd(DMA1_Stream1, DISABLE);  /* 暂时关闭dma，数据尚未处理 */ 
		
		/* 获取接收到的数据长度 单位为字节*/
		allLen = sizeof(Rx3_Buf) - DMA_GetCurrDataCounter(DMA1_Stream1);
		
		locat = motor_check_locat(Rx3_Buf);
		
		if( locat != 0xFF )
		{
			{
				unsigned char passwd[2] = {0};
				passwd[0] = Rx3_Buf[locat+2]+Rx3_Buf[locat+17];
				passwd[1] = Rx3_Buf[locat+2]+Rx3_Buf[locat+18]+1;
				data_decryption(Rx3_Buf+locat+1,1,passwd,2);
			}
				
			if( Rx3_Buf[locat] == 0xAF && Rx3_Buf[locat+1] == 0x01 && Rx3_Buf[locat+2] != 0 && motor_rx_check_sum(&Rx3_Buf[locat],Rx3_Buf[locat+2]))//接收到有效信号
			{
				memcpy(&rx_motor_data,Rx3_Buf,sizeof(rx_motor_data));
				usart_state.connect.sign = 1;
				usart_state.connect.tick = usart_state.tick;
				
				if( rx_motor_data.limit.limit_A_set == 1 && rx_motor_data.limit.limit_B_set == 1 )
				{
					rx_motor_data.limit.limit_A_set = 0;
					rx_motor_data.limit.limit_B_set = 0;
					tx_motor_data.limit.limit_A_set = 1;
					tx_motor_data.limit.limit_B_set = 1;
				}
				rx_handle();
				tx_motor_data.limit.connect = 0;
			}
			else 	//	接收信息错误
			{
			}	
		}
		else{ 	//	接收信息错误
		}	
		
		/* 重新赋值计数值，必须大于等于最大可能接收到的数据帧数目 */
		DMA_SetCurrDataCounter(DMA1_Stream1,sizeof(Rx3_Buf));
		/* 再次打开DMA接收*/
		DMA_ClearFlag(DMA1_Stream3,DMA_IT_TCIF3);  
		DMA_Cmd(DMA1_Stream1, ENABLE);      
  }
}
#endif

/******************************************************************************/
unsigned char data_checksum(unsigned char *padta, unsigned char len)
{
	unsigned char checksum = 0, i;
	for (i = 0; i < len; i++)
	{
		checksum += padta[i];
	}
	return (unsigned char)(~checksum + 1);
}
/******************************************************************************/
/******************************************************************************/
//数据:  0xAF ADDR LEN + (DATA + CHECK)
//LEN = DATA + CHECK
unsigned char send_data(void)
{
	unsigned char return_flag = 0;
	unsigned char len = sizeof(tx_motor_data);
	
	tx_motor_data.dlen = len;
	memcpy(&(usart_state.tx_buf),&tx_motor_data,len);
	usart_state.tx_buf[len - 1] = data_checksum(usart_state.tx_buf,len);
	
	DMA_tx3(usart_state.tx_buf,len);
	return return_flag;
}
/******************************************************************************/
void rx_handle(void)
{
	if( rx_motor_data.limit.connect == 1)
	{
		tx_motor_data.limit.connect = 0;
	}
	
	if( rx_motor_data.limit.start_find_limit_point == 1)
	{
		//跟焦器收到校准开始信息
		tx_motor_data.limit.start_find_limit_point = 0;
	}
	if( rx_motor_data.limit.end_find_limit_point == 1)
	{
		//跟焦器收到校准结束信息
		tx_motor_data.limit.end_find_limit_point = 0;
	}
	
	if( rx_motor_data.limit.limit_A_set == 1)
	{
		tx_motor_data.limit.limit_A_set = 1;
		//反向驱动电机,找限位点B
		stepper_motor_control_data.sign.limit_B_set = 1;
	}else{
		tx_motor_data.limit.limit_A_set = 0;
	}
	
	if( rx_motor_data.limit.limit_B_set == 1)
	{
		tx_motor_data.limit.limit_B_set = 1;
		//限位点设置完成
		stepper_motor_control_data.sign.limit_point_set_over = 1;
		//告诉跟焦器限位点设置结束
		tx_motor_data.limit.end_find_limit_point = 1;
	}else{
		tx_motor_data.limit.limit_B_set = 0;
	}

}
/******************************************************************************/
void stepper_motor_control_hanedle(void)
{
	{	//连接是否断开
		if( usart_state.tick - usart_state.connect.tick > 3050 )
		{
			usart_state.connect.tick = usart_state.tick;
			usart_state.connect.sign = 0;
			tx_motor_data.limit.connect = 1; //重新连接
			stepper_motor_control_data.limit.limit_point_ready = 0; //重新连接,需要重新校准
			TIM_Cmd(TIM4, DISABLE);	//停止电机
			stepper_motor_control_data.limit.motor_ready = 1; //电机驱动准备完成
			
			//取消限位
			// limit_point_follow_focus_zoom.limit_point_A_set = 0;
			// limit_point_follow_focus_zoom.limit_point_B_set = 0;
		}
		
		if( stepper_motor_control_data.sign.find_point ){	//校准未完成期间,间隔 15 ms获取一次数据
			if( usart_state.tick - usart_state.send.tick > 15 )
			{
				usart_state.send.tick = usart_state.tick;
				send_data();
			}
		}else{	//定时发送数据保持连接
			if( usart_state.tick - usart_state.send.tick > 1000 )
			{
				usart_state.send.tick = usart_state.tick;
				send_data();
				// af0106010049 
			}
		}
	}
	
	{	//开始自动校准
		if( stepper_motor_control_data.limit.motor_ready == 1)	//电机驱动准备完成
		{
			if( usart_state.connect.sign == 1)	//连接上电机
			{
				//驱动电机
				stepper_motor_control_data.sign.limit_A_set = 1;
				//开始快速发送数据,读取限位位置
				stepper_motor_control_data.sign.find_point = 1;
				//标志位清除
				stepper_motor_control_data.limit.motor_ready = 0;
			}
		}
	}
	
	if( stepper_motor_control_data.sign.limit_A_set == 1)
	{
		stepper_motor_control_data.sign.limit_A_set = 0;
		stepper_motor_control_data.tick = 0;
		stepper_motor_control_data.limit.limit_tick = stepper_motor_control_data.tick;
		stepper_motor_control_data.limit.state = 1;
	}
	
	if( stepper_motor_control_data.sign.limit_B_set == 1)
	{
		stepper_motor_control_data.sign.limit_B_set = 0;
		stepper_motor_control_data.tick = 0;
		stepper_motor_control_data.limit.limit_tick = stepper_motor_control_data.tick;
		stepper_motor_control_data.limit.state = 2;
	}
	
	if( stepper_motor_control_data.sign.limit_point_set_over == 1)
	{
		stepper_motor_control_data.sign.limit_point_set_over = 0;
		stepper_motor_control_data.tick = 0;
		stepper_motor_control_data.limit.limit_tick = stepper_motor_control_data.tick;
		stepper_motor_control_data.limit.state = 3;
	}
	
	//////////////////////////////////////////////////////////////
	if( stepper_motor_control_data.limit.state == 1)
	{
		stepper_motor_control_data.limit.state = 0;
		//转动电机
		stepper_motor_control_data.limit.motor_dirction = 1;
		
		follow_focus_zoom.dir = 1;
		CW4_1; //方向
		SetPWM4(3000);
		TIM_Cmd(TIM4, ENABLE);
		
		//告诉跟焦器开始寻找限位点
		tx_motor_data.limit.start_find_limit_point = 1;
	}
	
	if( stepper_motor_control_data.limit.state == 2)
	{
		stepper_motor_control_data.limit.state = 0;
		//转动电机
		stepper_motor_control_data.limit.motor_dirction = 0;
		
		follow_focus_zoom.dir = 0;
		CW4_0; //方向
		SetPWM4(3000);
		TIM_Cmd(TIM4, ENABLE);
		
		{	//预置点A设置
			limit_point_follow_focus_zoom.limit_point_A_set = 1;
			limit_point_follow_focus_zoom.limit_point_A = follow_focus_zoom.position;
			lora_data_tx.decode.Already_set_PLEFT = 1; //反馈设置状态
		}
		//限位点A设置完成
		stepper_motor_control_data.limit.limit_A_set = 1;
	}
	
	if( stepper_motor_control_data.limit.state == 3)
	{
		stepper_motor_control_data.limit.state = 0;
		//停止电机
		TIM_Cmd(TIM4, DISABLE);
		
		{	//预置点B设置
			limit_point_follow_focus_zoom.limit_point_B_set = 1;
			limit_point_follow_focus_zoom.limit_point_B = follow_focus_zoom.position;
			lora_data_tx.decode.Already_set_PRIGHT = 1; //反馈设置状态
		}
		
		// 比较限位点1
		{
			// 设置了边界点,比较下大小,限位使用
			if (limit_point_follow_focus_zoom.limit_point_A_set == 1 && limit_point_follow_focus_zoom.limit_point_B_set == 1)
			{
				long int value = 0;
				limit_point_follow_focus_zoom.limit_point_left = FindMax(limit_point_follow_focus_zoom.limit_point_A, limit_point_follow_focus_zoom.limit_point_B);
				limit_point_follow_focus_zoom.limit_point_right = FindMin(limit_point_follow_focus_zoom.limit_point_A, limit_point_follow_focus_zoom.limit_point_B);
				value = limit_point_follow_focus_zoom.limit_point_left - limit_point_follow_focus_zoom.limit_point_right;
				if( m_abs(value) > 1200 )
				{
					long int tmp = 0;
					tmp = limit_point_follow_focus_zoom.limit_point_left;
					limit_point_follow_focus_zoom.limit_point_left =  tmp - 600;
					tmp = limit_point_follow_focus_zoom.limit_point_right;
					limit_point_follow_focus_zoom.limit_point_right = tmp + 600;
				}
			}
		}
		/////////////
		//限位点B设置完成
		stepper_motor_control_data.limit.limit_B_set = 1;
		//结束快速发送数据
		stepper_motor_control_data.sign.find_point = 0;
		//限位点寻找完成
		stepper_motor_control_data.limit.limit_point_ready = 1;
	}
	
}



