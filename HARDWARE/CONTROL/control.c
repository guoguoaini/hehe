#include <stdlib.h>
#include "servo_motor.h"
#include "control.h"
#include "timer.h"
#include "lora.h"
#include "usart.h"
#include "dji_sdk.h"
#include "followfocus.h"
#include "stepper_motor_follow_focus.h"
#include "stepper_motor.h"

//***cs200/2000定义变量***//

////////////////////////
//跟焦器限位点
LIMIT_POINT_STRUCT limit_point_follow_focus_zoom;
////////////////////////

u16 RX_v_dolly; //
struct Motor_Control1 dolly;
struct tower_run_stucture tower;
struct Motor_Control2 pan;
struct Motor_Control2 titl;
struct Motor_Control2 roll;
struct Motor_Control2 follow_focus_zoom;

u8 stop_auto_run_flag=0;

extern u8 Check_YG_AD_chuange(u8 data, u8 Record_data);

struct Motor_run_stucture run_stucture;
u32 dolly_vValue_Recond=0;

u8 cs_key[15];
extern u32 cs_time[5];

extern u8 Rx422_Buf[32], Tx422_Buf[32];

u32 i_txtx1, i_txtx2;

extern u8 v_pan_max; //球机单独运动时调速
extern u8   zoom_focus_speed;

DOLLY_LIMIT_POINT_STRUCT dolly_limit_point;	//虚拟限位

void SetPoint(void)
{
	// 脚踏接收数据处理
	if (lora_data_rx.is_JtLeft == 1 && lora_data_rx.is_JtRight == 0)
	{
		JtDirection = JtDirection | 0x02;
		JtDirection = JtDirection | 0x80; //停止标志
	}
	else if (lora_data_rx.is_JtLeft == 0 && lora_data_rx.is_JtRight == 1)
	{
		JtDirection = JtDirection | 0x01;
		JtDirection = JtDirection | 0x80; //停止标志
	}
	else
	{
		JtDirection = JtDirection & 0xFE;
		JtDirection = JtDirection & 0xFD;
	}

	//设置点
	if (lora_data_rx.key.is_set_PA)	//只进一次？
	{
		lora_data_tx.key.is_set_PA = 1; //反馈标注
		
		/*
		run_stucture.set_p1_flag = 1; // 1点设置标志
		dolly.p1 = dolly.position;	  //记录1点位置
		tower.p1 = tower.position;
		pan.p1 = pan.position;
		titl.p1 = titl.position;
		follow_focus_zoom.p1 = follow_focus_zoom.position;
		lora_data_tx.decode.Already_set_PA = 1; //反馈设置状态,灯显示
		*/
	}
	if (lora_data_rx.key.is_set_PB)
	{
		lora_data_tx.key.is_set_PB = 1; //反馈标注
		
		run_stucture.set_p2_flag = 1;	// 2点设置标志
		dolly.p2 = dolly.position;		//记录2点位置
		tower.p2 = tower.position;
		pan.p2 = pan.position;
		titl.p2 = titl.position;
		follow_focus_zoom.p2 = follow_focus_zoom.position;
		lora_data_tx.decode.Already_set_PB = 1;
	}
	if (lora_data_rx.key.is_set_PC)
	{
		lora_data_tx.key.is_set_PC = 1;
		
		run_stucture.set_p3_flag = 1; // 3点设置标志
		dolly.p3 = dolly.position;	  //记录3点位置
		tower.p3 = tower.position;
		pan.p3 = pan.position;
		titl.p3 = titl.position;
		follow_focus_zoom.p3 = follow_focus_zoom.position;
		lora_data_tx.decode.Already_set_PC = 1;
	}
	if (lora_data_rx.key.is_set_PD)
	{
		lora_data_tx.key.is_set_PD = 1;
		
		/*
		run_stucture.set_p4_flag = 1; // 4点设置标志
		dolly.p4 = dolly.position;	  //记录4点位置
		tower.p4 = tower.position;
		pan.p4 = pan.position;
		titl.p4 = titl.position;
		follow_focus_zoom.p4 = follow_focus_zoom.position;
		lora_data_tx.decode.Already_set_PD = 1;
		*/
	}

	if (lora_data_rx.key.is_set_PA)
	{
		long int PointPositionTemp = dolly.position;
		uint8_t flag = 0;
		long int BasePointPositionTemp = 0; //比较基础点
		uint8_t PointCount = 0;				//定点存在,1个和多个情况不同,用来区分
		uint8_t PointNumber = 0;
		uint8_t LeftOrRightPointFlag = 0;
		
		//判断限位点
		{
			if (run_stucture.set_right_flag)
			{ //存在右点
				LeftOrRightPointFlag = 1;
				PointCount++;
				if (PointCount == 1)
					BasePointPositionTemp = dolly.pright;
			}
			if (run_stucture.set_p1_flag)
			{ //存在定点1
				PointCount++;
				if (PointCount == 1)
					BasePointPositionTemp = dolly.p1;
				PointNumber = PointNumber | 0x01;
			}
			if (run_stucture.set_p2_flag)
			{ //存在定点2
				PointCount++;
				if (PointCount == 1)
					BasePointPositionTemp = dolly.p2;
				PointNumber = PointNumber | 0x02;
			}
			if (run_stucture.set_p3_flag)
			{ //存在定点3
				PointCount++;
				if (PointCount == 1)
					BasePointPositionTemp = dolly.p3;
				PointNumber = PointNumber | 0x04;
			}
			if (run_stucture.set_p4_flag)
			{ //存在定点4
				PointCount++;
				if (PointCount == 1)
					BasePointPositionTemp = dolly.p4;
				PointNumber = PointNumber | 0x08;
			}

			if (PointCount == 0)
			{ //随意设置
				flag = 1;
			}
			else if (PointCount == 1)
			{ //随意设置
				flag = 1;
			}
			else if (PointCount == 2)
			{
				if (LeftOrRightPointFlag)
				{ //	存在一个边界点
					long int tmp = 0;
					if( PointNumber == 1 )tmp = dolly.p1;
					if( PointNumber == 2 )tmp = dolly.p2;
					if( PointNumber == 4 )tmp = dolly.p3;
					if( PointNumber == 8 )tmp = dolly.p4;

					if ((BasePointPositionTemp > tmp))
					{
						if (PointPositionTemp <= tmp)
						{
							flag = 1;
						}
					}
					else if ((BasePointPositionTemp < tmp))
					{
						if (PointPositionTemp >= tmp)
						{
							flag = 1;
						}
					}else{
						flag = 1;
					}
					/////////////////
					
				}
				else
				{
					long int LeftTemp = 0;
					long int RightTemp = 0;
					if (PointNumber == 3)
					{ // p1 p2
						LeftTemp = ((dolly.p1) >= (dolly.p2) ? (dolly.p1) : (dolly.p2));
						RightTemp = ((dolly.p1) <= (dolly.p2) ? (dolly.p1) : (dolly.p2));
					}
					if (PointNumber == 5)
					{ // p1 p3
						LeftTemp = ((dolly.p1) >= (dolly.p3) ? (dolly.p1) : (dolly.p3));
						RightTemp = ((dolly.p1) <= (dolly.p3) ? (dolly.p1) : (dolly.p3));
					}
					if (PointNumber == 9)
					{ // p1 p4
						LeftTemp = ((dolly.p1) >= (dolly.p4) ? (dolly.p1) : (dolly.p4));
						RightTemp = ((dolly.p1) <= (dolly.p4) ? (dolly.p1) : (dolly.p4));
					}
					if (PointNumber == 6)
					{ // p2 p3
						LeftTemp = ((dolly.p2) >= (dolly.p3) ? (dolly.p2) : (dolly.p3));
						RightTemp = ((dolly.p2) <= (dolly.p3) ? (dolly.p2) : (dolly.p3));
					}
					if (PointNumber == 10)
					{ // p2 p4
						LeftTemp = ((dolly.p2) >= (dolly.p4) ? (dolly.p2) : (dolly.p4));
						RightTemp = ((dolly.p2) <= (dolly.p4) ? (dolly.p2) : (dolly.p4));
					}
					if (PointNumber == 12)
					{ // p3 p4
						LeftTemp = ((dolly.p3) >= (dolly.p4) ? (dolly.p3) : (dolly.p4));
						RightTemp = ((dolly.p3) <= (dolly.p4) ? (dolly.p3) : (dolly.p4));
					}
					if (PointPositionTemp >= LeftTemp)
					{
						flag = 1;
					}
					if (PointPositionTemp <= RightTemp)
					{
						flag = 1;
					}
				}
			}
			else if (PointCount == 3)
			{
				if (LeftOrRightPointFlag)
				{ //	存在一个边界点
					long int LeftTemp = 0;
					long int RightTemp = 0;
					if (PointNumber == 3)
					{ // p1 p2
						LeftTemp = ((dolly.p1) >= (dolly.p2) ? (dolly.p1) : (dolly.p2));
						RightTemp = ((dolly.p1) <= (dolly.p2) ? (dolly.p1) : (dolly.p2));
					}
					if (PointNumber == 5)
					{ // p1 p3
						LeftTemp = ((dolly.p1) >= (dolly.p3) ? (dolly.p1) : (dolly.p3));
						RightTemp = ((dolly.p1) <= (dolly.p3) ? (dolly.p1) : (dolly.p3));
					}
					if (PointNumber == 9)
					{ // p1 p4
						LeftTemp = ((dolly.p1) >= (dolly.p4) ? (dolly.p1) : (dolly.p4));
						RightTemp = ((dolly.p1) <= (dolly.p4) ? (dolly.p1) : (dolly.p4));
					}
					if (PointNumber == 6)
					{ // p2 p3
						LeftTemp = ((dolly.p2) >= (dolly.p3) ? (dolly.p2) : (dolly.p3));
						RightTemp = ((dolly.p2) <= (dolly.p3) ? (dolly.p2) : (dolly.p3));
					}
					if (PointNumber == 10)
					{ // p2 p4
						LeftTemp = ((dolly.p2) >= (dolly.p4) ? (dolly.p2) : (dolly.p4));
						RightTemp = ((dolly.p2) <= (dolly.p4) ? (dolly.p2) : (dolly.p4));
					}
					if (PointNumber == 12)
					{ // p3 p4
						LeftTemp = ((dolly.p3) >= (dolly.p4) ? (dolly.p3) : (dolly.p4));
						RightTemp = ((dolly.p3) <= (dolly.p4) ? (dolly.p3) : (dolly.p4));
					}
					if (BasePointPositionTemp >= LeftTemp)
					{
						if (PointPositionTemp <= RightTemp)
							flag = 1;
					}
					if (BasePointPositionTemp <= RightTemp)
					{
						if (PointPositionTemp >= LeftTemp)
							flag = 1;
					}
				}
				else
				{
					long int LeftTemp = 0;
					long int RightTemp = 0;
					if (PointNumber == 7)
					{ // p1 p2 p3
						LeftTemp = ((dolly.p1) >= (dolly.p2) ? (dolly.p1) : (dolly.p2));
						LeftTemp = ((LeftTemp) >= (dolly.p3) ? (LeftTemp) : (dolly.p3));
						RightTemp = ((dolly.p1) <= (dolly.p2) ? (dolly.p1) : (dolly.p2));
						RightTemp = ((RightTemp) <= (dolly.p3) ? (RightTemp) : (dolly.p3));
					}
					if (PointNumber == 11)
					{ // p1 p2 p4
						LeftTemp = ((dolly.p1) >= (dolly.p2) ? (dolly.p1) : (dolly.p2));
						LeftTemp = ((LeftTemp) >= (dolly.p4) ? (LeftTemp) : (dolly.p4));
						RightTemp = ((dolly.p1) <= (dolly.p2) ? (dolly.p1) : (dolly.p2));
						RightTemp = ((RightTemp) <= (dolly.p4) ? (RightTemp) : (dolly.p4));
					}
					if (PointNumber == 14)
					{ // p2 p3 p4
						LeftTemp = ((dolly.p2) >= (dolly.p3) ? (dolly.p2) : (dolly.p3));
						LeftTemp = ((LeftTemp) >= (dolly.p4) ? (LeftTemp) : (dolly.p4));
						RightTemp = ((dolly.p2) <= (dolly.p3) ? (dolly.p2) : (dolly.p3));
						RightTemp = ((RightTemp) <= (dolly.p4) ? (RightTemp) : (dolly.p4));
					}
					if (PointPositionTemp >= LeftTemp)
					{
						flag = 1;
					}
					if (PointPositionTemp <= RightTemp)
					{
						flag = 1;
					}
				}
			}
			else if (PointCount == 4)
			{
				long int LeftTemp = 0;
				long int RightTemp = 0;
				if (LeftOrRightPointFlag)
				{ //	存在一个边界点
					if (PointNumber == 7)
					{ // p1 p2 p3
						LeftTemp = ((dolly.p1) >= (dolly.p2) ? (dolly.p1) : (dolly.p2));
						LeftTemp = ((LeftTemp) >= (dolly.p3) ? (LeftTemp) : (dolly.p3));
						RightTemp = ((dolly.p1) <= (dolly.p2) ? (dolly.p1) : (dolly.p2));
						RightTemp = ((RightTemp) <= (dolly.p3) ? (RightTemp) : (dolly.p3));
					}
					if (PointNumber == 11)
					{ // p1 p2 p4
						LeftTemp = ((dolly.p1) >= (dolly.p2) ? (dolly.p1) : (dolly.p2));
						LeftTemp = ((LeftTemp) >= (dolly.p4) ? (LeftTemp) : (dolly.p4));
						RightTemp = ((dolly.p1) <= (dolly.p2) ? (dolly.p1) : (dolly.p2));
						RightTemp = ((RightTemp) <= (dolly.p4) ? (RightTemp) : (dolly.p4));
					}
					if (PointNumber == 14)
					{ // p2 p3 p4
						LeftTemp = ((dolly.p2) >= (dolly.p3) ? (dolly.p2) : (dolly.p3));
						LeftTemp = ((LeftTemp) >= (dolly.p4) ? (LeftTemp) : (dolly.p4));
						RightTemp = ((dolly.p2) <= (dolly.p3) ? (dolly.p2) : (dolly.p3));
						RightTemp = ((RightTemp) <= (dolly.p4) ? (RightTemp) : (dolly.p4));
					}
					if (BasePointPositionTemp >= LeftTemp)
					{
						if (PointPositionTemp <= RightTemp)
							flag = 1;
					}
					if (BasePointPositionTemp <= RightTemp)
					{
						if (PointPositionTemp >= LeftTemp)
							flag = 1;
					}
				}
				else
				{
					if (PointNumber == 15)
					{ // p1 p2 p3 p4
						LeftTemp = ((dolly.p1) >= (dolly.p2) ? (dolly.p1) : (dolly.p2));
						LeftTemp = ((LeftTemp) >= (dolly.p3) ? (LeftTemp) : (dolly.p3));
						LeftTemp = ((LeftTemp) >= (dolly.p4) ? (LeftTemp) : (dolly.p4));
						RightTemp = ((dolly.p1) <= (dolly.p2) ? (dolly.p1) : (dolly.p2));
						RightTemp = ((RightTemp) <= (dolly.p3) ? (RightTemp) : (dolly.p3));
						RightTemp = ((RightTemp) <= (dolly.p4) ? (RightTemp) : (dolly.p4));
					}
					if (PointPositionTemp >= LeftTemp)
					{
						flag = 1;
					}
					if (PointPositionTemp <= RightTemp)
					{
						flag = 1;
					}
				}
			}
			else if (PointCount == 5)
			{
				long int LeftTemp = 0;
				long int RightTemp = 0;
				LeftTemp = ((dolly.p1) >= (dolly.p2) ? (dolly.p1) : (dolly.p2));
				LeftTemp = ((LeftTemp) >= (dolly.p3) ? (LeftTemp) : (dolly.p3));
				LeftTemp = ((LeftTemp) >= (dolly.p4) ? (LeftTemp) : (dolly.p4));
				RightTemp = ((dolly.p1) <= (dolly.p2) ? (dolly.p1) : (dolly.p2));
				RightTemp = ((RightTemp) <= (dolly.p3) ? (RightTemp) : (dolly.p3));
				RightTemp = ((RightTemp) <= (dolly.p4) ? (RightTemp) : (dolly.p4));
				if (BasePointPositionTemp >= LeftTemp)
				{
					if (PointPositionTemp <= RightTemp)
						flag = 1;
				}
				if (BasePointPositionTemp <= RightTemp)
				{
					if (PointPositionTemp >= LeftTemp)
						flag = 1;
				}
			}
		}
		////////////
		if (flag)
		{
			run_stucture.set_left_flag = 1;			   //最左设置标志
			dolly.pleft = dolly.position;
			// lora_data_tx.decode.Already_set_PLEFT = 1; //反馈设置状态,灯显示
			
			// 1点和限位点重合
			run_stucture.set_p1_flag = 1; // 1点设置标志
			dolly.p1 = dolly.position;	  //记录1点位置
			tower.p1 = tower.position;
			pan.p1 = pan.position;
			titl.p1 = titl.position;
			follow_focus_zoom.p1 = follow_focus_zoom.position;
			lora_data_tx.decode.Already_set_PA = 1; //反馈设置状态,灯显示
			
			// 虚拟边界,限位区
			if (run_stucture.set_left_flag == 1 && run_stucture.set_right_flag == 1)
			{
				dolly_limit_point.A_set = 1;
				dolly_limit_point.B_set = 1;
				dolly_limit_point.A_position = CompareMin(dolly.pleft,dolly.pright);
				dolly_limit_point.B_position = CompareMax(dolly.pleft,dolly.pright);
				limit_speed_distance_handle();	//限位点记录,限位区计算
			}
		}
		else
		{
			dolly.pleft = 0;
			lora_data_tx.key.is_reset_PLEFT = 1;	   //取消记录
			run_stucture.set_left_flag = 0;			   //清除设置标志
			run_stucture.At_PLEFT = 0;				   //位置改变
			// lora_data_tx.decode.Already_set_PLEFT = 0; //反馈设置状态,灯显示
			// lora_data_tx.decode.At_PLEFT=0;//按键显示灯,遥控器现在只有一个显示灯,短按记录位置并亮起,长按取消,二次点击回到点,运行过程摇杆无用,回到才能遥控

			// 1点和限位点重合
			run_stucture.set_p1_flag = 0;			//清除4点设置标志
			lora_data_tx.decode.Already_set_PA = 0; //反馈设置状态
			run_stucture.At_PA = 0;					//位置改变
			lora_data_tx.decode.At_PA = 0;			//按键显示灯
		}
	}
	
	if (lora_data_rx.key.is_set_PD)
	{
		long int PointPositionTemp = dolly.position;
		uint8_t flag = 0;
		long int BasePointPositionTemp = 0; //比较基础点
		uint8_t PointCount = 0;				//定点存在,1个和多个情况不同,用来区分
		uint8_t PointNumber = 0;
		uint8_t LeftOrRightPointFlag = 0;
		
		//限位点判断
		{
			if (run_stucture.set_left_flag)
			{ //存在左点
				LeftOrRightPointFlag = 1;
				PointCount++;
				if (PointCount == 1)
					BasePointPositionTemp = dolly.pleft;
			}
			if (run_stucture.set_p1_flag)
			{ //存在定点1
				PointCount++;
				if (PointCount == 1)
					BasePointPositionTemp = dolly.p1;
				PointNumber = PointNumber | 0x01;
			}
			if (run_stucture.set_p2_flag)
			{ //存在定点2
				PointCount++;
				if (PointCount == 1)
					BasePointPositionTemp = dolly.p2;
				PointNumber = PointNumber | 0x02;
			}
			if (run_stucture.set_p3_flag)
			{ //存在定点3
				PointCount++;
				if (PointCount == 1)
					BasePointPositionTemp = dolly.p3;
				PointNumber = PointNumber | 0x04;
			}
			if (run_stucture.set_p4_flag)
			{ //存在定点4
				PointCount++;
				if (PointCount == 1)
					BasePointPositionTemp = dolly.p4;
				PointNumber = PointNumber | 0x08;
			}

			if (PointCount == 0)
			{ //随意设置
				flag = 1;
			}
			else if (PointCount == 1)
			{ //随意设置
				flag = 1;
			}
			else if (PointCount == 2)
			{
				if (LeftOrRightPointFlag)
				{ //	存在一个边界点
					long int tmp = 0;
					if ( PointNumber == 1 )tmp = dolly.p1;
					if ( PointNumber == 2 )tmp = dolly.p2;
					if ( PointNumber == 4 )tmp = dolly.p3;
					if ( PointNumber == 8 )tmp = dolly.p4;

					if ((BasePointPositionTemp > tmp))
					{
						if (PointPositionTemp <= tmp)
						{
							flag = 1;
						}
					}
					else if ((BasePointPositionTemp < tmp))
					{
						if (PointPositionTemp >= tmp)
						{
							flag = 1;
						}
					}else{
						flag = 1;
					}
					////////////////////
					
				}
				else
				{
					long int LeftTemp = 0;
					long int RightTemp = 0;
					if (PointNumber == 3)
					{ // p1 p2
						LeftTemp = ((dolly.p1) >= (dolly.p2) ? (dolly.p1) : (dolly.p2));
						RightTemp = ((dolly.p1) <= (dolly.p2) ? (dolly.p1) : (dolly.p2));
					}
					if (PointNumber == 5)
					{ // p1 p3
						LeftTemp = ((dolly.p1) >= (dolly.p3) ? (dolly.p1) : (dolly.p3));
						RightTemp = ((dolly.p1) <= (dolly.p3) ? (dolly.p1) : (dolly.p3));
					}
					if (PointNumber == 9)
					{ // p1 p4
						LeftTemp = ((dolly.p1) >= (dolly.p4) ? (dolly.p1) : (dolly.p4));
						RightTemp = ((dolly.p1) <= (dolly.p4) ? (dolly.p1) : (dolly.p4));
					}
					if (PointNumber == 6)
					{ // p2 p3
						LeftTemp = ((dolly.p2) >= (dolly.p3) ? (dolly.p2) : (dolly.p3));
						RightTemp = ((dolly.p2) <= (dolly.p3) ? (dolly.p2) : (dolly.p3));
					}
					if (PointNumber == 10)
					{ // p2 p4
						LeftTemp = ((dolly.p2) >= (dolly.p4) ? (dolly.p2) : (dolly.p4));
						RightTemp = ((dolly.p2) <= (dolly.p4) ? (dolly.p2) : (dolly.p4));
					}
					if (PointNumber == 12)
					{ // p3 p4
						LeftTemp = ((dolly.p3) >= (dolly.p4) ? (dolly.p3) : (dolly.p4));
						RightTemp = ((dolly.p3) <= (dolly.p4) ? (dolly.p3) : (dolly.p4));
					}
					if (PointPositionTemp >= LeftTemp)
					{
						flag = 1;
					}
					if (PointPositionTemp <= RightTemp)
					{
						flag = 1;
					}
				}
			}
			else if (PointCount == 3)
			{
				if (LeftOrRightPointFlag)
				{ //	存在一个边界点
					long int LeftTemp = 0;
					long int RightTemp = 0;
					if (PointNumber == 3)
					{ // p1 p2
						LeftTemp = ((dolly.p1) >= (dolly.p2) ? (dolly.p1) : (dolly.p2));
						RightTemp = ((dolly.p1) <= (dolly.p2) ? (dolly.p1) : (dolly.p2));
					}
					if (PointNumber == 5)
					{ // p1 p3
						LeftTemp = ((dolly.p1) >= (dolly.p3) ? (dolly.p1) : (dolly.p3));
						RightTemp = ((dolly.p1) <= (dolly.p3) ? (dolly.p1) : (dolly.p3));
					}
					if (PointNumber == 9)
					{ // p1 p4
						LeftTemp = ((dolly.p1) >= (dolly.p4) ? (dolly.p1) : (dolly.p4));
						RightTemp = ((dolly.p1) <= (dolly.p4) ? (dolly.p1) : (dolly.p4));
					}
					if (PointNumber == 6)
					{ // p2 p3
						LeftTemp = ((dolly.p2) >= (dolly.p3) ? (dolly.p2) : (dolly.p3));
						RightTemp = ((dolly.p2) <= (dolly.p3) ? (dolly.p2) : (dolly.p3));
					}
					if (PointNumber == 10)
					{ // p2 p4
						LeftTemp = ((dolly.p2) >= (dolly.p4) ? (dolly.p2) : (dolly.p4));
						RightTemp = ((dolly.p2) <= (dolly.p4) ? (dolly.p2) : (dolly.p4));
					}
					if (PointNumber == 12)
					{ // p3 p4
						LeftTemp = ((dolly.p3) >= (dolly.p4) ? (dolly.p3) : (dolly.p4));
						RightTemp = ((dolly.p3) <= (dolly.p4) ? (dolly.p3) : (dolly.p4));
					}
					if (BasePointPositionTemp >= LeftTemp)
					{
						if (PointPositionTemp <= RightTemp)
							flag = 1;
					}
					if (BasePointPositionTemp <= RightTemp)
					{
						if (PointPositionTemp >= LeftTemp)
							flag = 1;
					}
				}
				else
				{
					long int LeftTemp = 0;
					long int RightTemp = 0;
					if (PointNumber == 7)
					{ // p1 p2 p3
						LeftTemp = ((dolly.p1) >= (dolly.p2) ? (dolly.p1) : (dolly.p2));
						LeftTemp = ((LeftTemp) >= (dolly.p3) ? (LeftTemp) : (dolly.p3));
						RightTemp = ((dolly.p1) <= (dolly.p2) ? (dolly.p1) : (dolly.p2));
						RightTemp = ((RightTemp) <= (dolly.p3) ? (RightTemp) : (dolly.p3));
					}
					if (PointNumber == 11)
					{ // p1 p2 p4
						LeftTemp = ((dolly.p1) >= (dolly.p2) ? (dolly.p1) : (dolly.p2));
						LeftTemp = ((LeftTemp) >= (dolly.p4) ? (LeftTemp) : (dolly.p4));
						RightTemp = ((dolly.p1) <= (dolly.p2) ? (dolly.p1) : (dolly.p2));
						RightTemp = ((RightTemp) <= (dolly.p4) ? (RightTemp) : (dolly.p4));
					}
					if (PointNumber == 14)
					{ // p2 p3 p4
						LeftTemp = ((dolly.p2) >= (dolly.p3) ? (dolly.p2) : (dolly.p3));
						LeftTemp = ((LeftTemp) >= (dolly.p4) ? (LeftTemp) : (dolly.p4));
						RightTemp = ((dolly.p2) <= (dolly.p3) ? (dolly.p2) : (dolly.p3));
						RightTemp = ((RightTemp) <= (dolly.p4) ? (RightTemp) : (dolly.p4));
					}
					if (PointPositionTemp >= LeftTemp)
					{
						flag = 1;
					}
					if (PointPositionTemp <= RightTemp)
					{
						flag = 1;
					}
				}
			}
			else if (PointCount == 4)
			{
				if (LeftOrRightPointFlag)
				{ //	存在一个边界点
					long int LeftTemp = 0;
					long int RightTemp = 0;
					if (PointNumber == 7)
					{ // p1 p2 p3
						LeftTemp = ((dolly.p1) >= (dolly.p2) ? (dolly.p1) : (dolly.p2));
						LeftTemp = ((LeftTemp) >= (dolly.p3) ? (LeftTemp) : (dolly.p3));
						RightTemp = ((dolly.p1) <= (dolly.p2) ? (dolly.p1) : (dolly.p2));
						RightTemp = ((RightTemp) <= (dolly.p3) ? (RightTemp) : (dolly.p3));
					}
					if (PointNumber == 11)
					{ // p1 p2 p4
						LeftTemp = ((dolly.p1) >= (dolly.p2) ? (dolly.p1) : (dolly.p2));
						LeftTemp = ((LeftTemp) >= (dolly.p4) ? (LeftTemp) : (dolly.p4));
						RightTemp = ((dolly.p1) <= (dolly.p2) ? (dolly.p1) : (dolly.p2));
						RightTemp = ((RightTemp) <= (dolly.p4) ? (RightTemp) : (dolly.p4));
					}
					if (PointNumber == 14)
					{ // p2 p3 p4
						LeftTemp = ((dolly.p2) >= (dolly.p3) ? (dolly.p2) : (dolly.p3));
						LeftTemp = ((LeftTemp) >= (dolly.p4) ? (LeftTemp) : (dolly.p4));
						RightTemp = ((dolly.p2) <= (dolly.p3) ? (dolly.p2) : (dolly.p3));
						RightTemp = ((RightTemp) <= (dolly.p4) ? (RightTemp) : (dolly.p4));
					}
					if (BasePointPositionTemp >= LeftTemp)
					{
						if (PointPositionTemp <= RightTemp)
							flag = 1;
					}
					if (BasePointPositionTemp <= RightTemp)
					{
						if (PointPositionTemp >= LeftTemp)
							flag = 1;
					}
				}
				else
				{
					long int LeftTemp = 0;
					long int RightTemp = 0;
					if (PointNumber == 15)
					{ // p1 p2 p3 p4
						LeftTemp = ((dolly.p1) >= (dolly.p2) ? (dolly.p1) : (dolly.p2));
						LeftTemp = ((LeftTemp) >= (dolly.p3) ? (LeftTemp) : (dolly.p3));
						LeftTemp = ((LeftTemp) >= (dolly.p4) ? (LeftTemp) : (dolly.p4));
						RightTemp = ((dolly.p1) <= (dolly.p2) ? (dolly.p1) : (dolly.p2));
						RightTemp = ((RightTemp) <= (dolly.p3) ? (RightTemp) : (dolly.p3));
						RightTemp = ((RightTemp) <= (dolly.p4) ? (RightTemp) : (dolly.p4));
					}
					if (PointPositionTemp >= LeftTemp)
					{
						flag = 1;
					}
					if (PointPositionTemp <= RightTemp)
					{
						flag = 1;
					}
				}
			}
			else if (PointCount == 5)
			{
				long int LeftTemp = 0;
				long int RightTemp = 0;
				LeftTemp = ((dolly.p1) >= (dolly.p2) ? (dolly.p1) : (dolly.p2));
				LeftTemp = ((LeftTemp) >= (dolly.p3) ? (LeftTemp) : (dolly.p3));
				LeftTemp = ((LeftTemp) >= (dolly.p4) ? (LeftTemp) : (dolly.p4));
				RightTemp = ((dolly.p1) <= (dolly.p2) ? (dolly.p1) : (dolly.p2));
				RightTemp = ((RightTemp) <= (dolly.p3) ? (RightTemp) : (dolly.p3));
				RightTemp = ((RightTemp) <= (dolly.p4) ? (RightTemp) : (dolly.p4));
				if (BasePointPositionTemp >= LeftTemp)
				{
					if (PointPositionTemp <= RightTemp)
						flag = 1;
				}
				if (BasePointPositionTemp <= RightTemp)
				{
					if (PointPositionTemp >= LeftTemp)
						flag = 1;
				}
			}
		}
		////////////
		if (flag)
		{
			run_stucture.set_right_flag = 1;			//设置标志
			dolly.pright = dolly.position;
			// lora_data_tx.decode.Already_set_PRIGHT = 1; //反馈设置状态,灯显示
			
			//4点和限位点重合
			run_stucture.set_p4_flag = 1; // 4点设置标志
			dolly.p4 = dolly.position;	  //记录4点位置
			tower.p4 = tower.position;
			pan.p4 = pan.position;
			titl.p4 = titl.position;
			follow_focus_zoom.p4 = follow_focus_zoom.position;
			lora_data_tx.decode.Already_set_PD = 1;

			// 虚拟边界,限位区
			if (run_stucture.set_left_flag == 1 && run_stucture.set_right_flag == 1)
			{
				dolly_limit_point.A_set = 1;
				dolly_limit_point.B_set = 1;
				dolly_limit_point.A_position = CompareMin(dolly.pleft,dolly.pright);
				dolly_limit_point.B_position = CompareMax(dolly.pleft,dolly.pright);
				limit_speed_distance_handle();	//限位点记录,限位区计算
			}
		}
		else
		{
			dolly.pright = 0;
			lora_data_tx.key.is_reset_PRIGHT = 1;		//取消记录
			run_stucture.set_right_flag = 0;			//最大设置标志
			run_stucture.At_PRIGHT = 0;					//位置改变
			// lora_data_tx.decode.Already_set_PRIGHT = 0; //反馈设置状态
			// lora_data_tx.decode.At_PRIGHT=0;//按键显示灯,遥控器现在只有一个显示灯,短按记录位置并亮起,长按取消,二次点击回到点,运行过程摇杆无用,回到才能遥控

			// 4点和限位点重合
			run_stucture.set_p4_flag = 0;			//清除4点设置标志
			lora_data_tx.decode.Already_set_PD = 0; //反馈设置状态
			run_stucture.At_PD = 0;					//位置改变
			lora_data_tx.decode.At_PD = 0;			//按键显示灯
		}
	}
	
	////////////////////////////////////////////////////////
	if (lora_data_rx.is_set_PLEFT) 	//A点
	{
		lora_data_tx.key.is_set_PLEFT = 1; //反馈
	}
	if (lora_data_rx.is_set_PRIGHT) //B点	
	{
		lora_data_tx.key.is_set_PRIGHT = 1; //反馈标志
	}
	
	find_run_no_stop_boundary_point(); //找出不停止连续运行边界点
}

void DeletePoint(void)
{
	//取消点
	if (lora_data_rx.key.is_reset_PA)
	{
		lora_data_tx.key.is_reset_PA = 1;		//反馈标注
		run_stucture.set_p1_flag = 0;			//清除1点设置标志
		lora_data_tx.decode.Already_set_PA = 0; //反馈设置状态
		run_stucture.At_PA = 0;					//位置改变
		lora_data_tx.decode.At_PA = 0;			//按键显示灯
	
		// lora_data_tx.decode.Already_set_PLEFT = 0;	//反馈设置状态
		// lora_data_tx.decode.At_PLEFT = 0;			//按键显示灯,遥控器现在只有一个显示灯,短按记录位置并亮起,长按取消,二次点击回到点,运行过程摇杆无用,回到才能遥控
		run_stucture.set_left_flag = 0;				//清除设置标志
		run_stucture.At_PLEFT = 0;					//位置改变
		
		dolly_limit_point.A_set = 0;
		dolly_limit_point.A_dec = 0;
		dolly_limit_point.A_stop = 0;
		dolly_limit_point.B_set = 0;
		dolly_limit_point.B_dec = 0;
		dolly_limit_point.B_stop = 0;
	}
	if (lora_data_rx.key.is_reset_PB)
	{
		lora_data_tx.key.is_reset_PB = 1;		//反馈标注
		run_stucture.set_p2_flag = 0;			//清除2点设置标志
		lora_data_tx.decode.Already_set_PB = 0; //反馈设置状态
		run_stucture.At_PB = 0;					//位置改变
		lora_data_tx.decode.At_PB = 0;			//按键显示灯
	}
	if (lora_data_rx.key.is_reset_PC)
	{
		lora_data_tx.key.is_reset_PC = 1;
		run_stucture.set_p3_flag = 0;			//清除3点设置标志
		lora_data_tx.decode.Already_set_PC = 0; //反馈设置状态
		run_stucture.At_PC = 0;					//位置改变
		lora_data_tx.decode.At_PC = 0;			//按键显示灯
	}
	if (lora_data_rx.key.is_reset_PD)
	{
		lora_data_tx.key.is_reset_PD = 1;
		run_stucture.set_p4_flag = 0;			//清除4点设置标志
		lora_data_tx.decode.Already_set_PD = 0; //反馈设置状态
		run_stucture.At_PD = 0;					//位置改变
		lora_data_tx.decode.At_PD = 0;			//按键显示灯
		
		// lora_data_tx.decode.Already_set_PRIGHT = 0; //反馈设置状态
		// lora_data_tx.decode.At_PRIGHT = 0;			//按键显示灯
		run_stucture.set_right_flag = 0;			//清除设置标志
		run_stucture.At_PRIGHT = 0;					//位置改变
		
		dolly_limit_point.B_set = 0;
	}
	if (lora_data_rx.is_reset_PLEFT)
	{
		lora_data_tx.key.is_reset_PLEFT = 1;		//反馈标志
		lora_data_tx.decode.Already_set_PLEFT = 0;	//反馈灯状态
//		run_stucture.set_left_flag = 0;				//清除设置标志
//		run_stucture.At_PLEFT = 0;					//位置改变
//		lora_data_tx.decode.At_PLEFT = 0;			//按键显示灯,遥控器现在只有一个显示灯,短按记录位置并亮起,长按取消,二次点击回到点,运行过程摇杆无用,回到才能遥控
//		VirtualLimitFlag = VirtualLimitFlag | 0x03; //虚拟边界标志取消	0x01
		
		limit_point_follow_focus_zoom.limit_point_A_set = 0;
		limit_point_follow_focus_zoom.limit_direction = 3;
		
		dolly_limit_point.A_set = 0;
	}
	if (lora_data_rx.is_reset_PRIGHT)
	{
		lora_data_tx.key.is_reset_PRIGHT = 1;		//反馈标志
		lora_data_tx.decode.Already_set_PRIGHT = 0; //反馈灯状态
//		run_stucture.set_right_flag = 0;			//清除设置标志
//		run_stucture.At_PRIGHT = 0;					//位置改变
//		lora_data_tx.decode.At_PRIGHT = 0;			//按键显示灯
//		VirtualLimitFlag = VirtualLimitFlag | 0x03; //虚拟边界标志取消	0x02
		
		limit_point_follow_focus_zoom.limit_point_B_set = 0;
		limit_point_follow_focus_zoom.limit_direction = 3;
		
		dolly_limit_point.A_set = 0;
		dolly_limit_point.A_dec = 0;
		dolly_limit_point.A_stop = 0;
		dolly_limit_point.B_set = 0;
		dolly_limit_point.B_dec = 0;
		dolly_limit_point.B_stop = 0;
	}

	// 直流无刷外置跟焦器,预置点设置与取消
	follow_focus_point_set_or_reset();

	//大疆稳定器预置点设置
	DJI_Camera_Stabilizer_Set();

	{ // 取消点后停止运行
		if (lora_data_rx.key.is_reset_PA || lora_data_rx.key.is_reset_PB || lora_data_rx.key.is_reset_PC || lora_data_rx.key.is_reset_PD ||
			lora_data_rx.is_reset_PLEFT || lora_data_rx.is_reset_PRIGHT)
		{
			run_stucture.run_auto = 0;			   //往返运行标志清零
			lora_data_tx.decode.is_on_running = 0; //自动运行指示灯
			run_stucture.go_p1_flag = 0;
			run_stucture.go_p2_flag = 0;
			run_stucture.go_p3_flag = 0;
			run_stucture.go_p4_flag = 0;
			run_stucture.go_left_flag = 0;
			run_stucture.go_right_flag = 0;
			Tx422_Buf[1] = 'P';
			Tx422_Buf[2] = '5';
			Tx422_Buf[3] = '0';
			Tx422_Buf[4] = 0x0D;
//			DMA_tx5(Tx422_Buf, 5); //云台停止
			UE155.stop_flage = 1;

			// 自复位电位器控制变焦停止
			Follow_Focus_Synchronous_Movement_Over();

			// 大疆稳定器同步停止1
			Camera_Stabilizer_Speed_Control(0, 0, 0, 0x80);
			DJI_Camera_Stabilizer_Synchronous_Movement_Over(0);
			DJI_SDK_DATA.follow_focus_syschronous_movement_state = 0; // 跟焦器同步运行标志位

			if (run_stucture.ON) //车停止
			{
				if (dolly.lead)
				{
					dolly.dec = 1;
					dolly.I_C = 0;
				}
				else if (pan.lead)
				{
					pan.dec = 1;
					pan.I_C = 0;
				}
				else if (titl.lead)
				{
					titl.dec = 1;
					titl.I_C = 0;
				}
				else if (tower.lead)
				{
					tower.dec = 1;
					tower.I_C = 0;
				}
			}
		}
	}
}

void Process_Go_Point(void)
{
	if (lora_data_rx.key.is_run_PA || lora_data_rx.key.is_run_PB || lora_data_rx.key.is_run_PC || lora_data_rx.key.is_run_PD) //运行到某个点
	{
		run_stucture.synchronous_run.go_some_one_point = 1;
	}

	//运行到点
	if (lora_data_rx.key.is_run_PA)
	{
		lora_data_tx.key.is_run_PA = 1;													//反馈
		if (dolly.yg_on == 0 /*&&tower.yg_on==0*/ && pan.yg_on == 0 && titl.yg_on == 0) //摇杆控制状态下不运行
		{
			if (run_stucture.go_p1_flag == 0 || run_stucture.ON == 0) //响应一次，防止误触
			{
				run_stucture.go_p1_flag = 1; //运行到1点的标志
				run_stucture.go_p2_flag = 0; //运行到1点的标志
				run_stucture.go_p3_flag = 0; //运行到1点的标志
				run_stucture.go_p4_flag = 0; //运行到1点的标志

				lora_data_tx.decode.At_PA = 1; //按键显示灯
				lora_data_tx.decode.At_PB = 0;
				lora_data_tx.decode.At_PC = 0;
				lora_data_tx.decode.At_PD = 0;

				// STARTGTIME_ 0318
				run_stucture.go_left_flag = 0;
				run_stucture.go_right_flag = 0;
				lora_data_tx.decode.At_PLEFT = 0;
				lora_data_tx.decode.At_PLEFT = 0;
				// ENDGTIME_ 0318

				run_stucture.run_auto = 0;
				lora_data_tx.decode.is_on_running = 0;
				Go_Point(dolly.p1, pan.p1, titl.p1, tower.p1); // no
			}
		}
		cs_key[4]++;
	}
	else if (lora_data_rx.key.is_run_PB)
	{
		lora_data_tx.key.is_run_PB = 1;													//反馈
		if (dolly.yg_on == 0 /*&&tower.yg_on==0*/ && pan.yg_on == 0 && titl.yg_on == 0) //摇杆控制状态下不运行
		{
			if (run_stucture.go_p2_flag == 0 || run_stucture.ON == 0)
			{

				run_stucture.go_p1_flag = 0; //运行到1点的标志
				run_stucture.go_p2_flag = 1; //运行到1点的标志
				run_stucture.go_p3_flag = 0; //运行到1点的标志
				run_stucture.go_p4_flag = 0; //运行到1点的标志

				lora_data_tx.decode.At_PA = 0; //按键显示灯
				lora_data_tx.decode.At_PB = 1;
				lora_data_tx.decode.At_PC = 0;
				lora_data_tx.decode.At_PD = 0;

				// STARTGTIME_ 0318
				run_stucture.go_left_flag = 0;
				run_stucture.go_right_flag = 0;
				lora_data_tx.decode.At_PLEFT = 0;
				lora_data_tx.decode.At_PLEFT = 0;
				// ENDGTIME_ 0318

				run_stucture.run_auto = 0;
				lora_data_tx.decode.is_on_running = 0;
				Go_Point(dolly.p2, pan.p2, titl.p2, tower.p2); // no
			}
		}
		cs_key[5]++;
	}
	else if (lora_data_rx.key.is_run_PC)
	{
		lora_data_tx.key.is_run_PC = 1;													//反馈
		if (dolly.yg_on == 0 /*&&tower.yg_on==0*/ && pan.yg_on == 0 && titl.yg_on == 0) //摇杆控制状态下不运行
		{
			if (run_stucture.go_p3_flag == 0 || run_stucture.ON == 0)
			{
				run_stucture.go_p1_flag = 0; //运行到1点的标志
				run_stucture.go_p2_flag = 0; //运行到1点的标志
				run_stucture.go_p3_flag = 1; //运行到1点的标志
				run_stucture.go_p4_flag = 0; //运行到1点的标志

				lora_data_tx.decode.At_PA = 0; //按键显示灯
				lora_data_tx.decode.At_PB = 0;
				lora_data_tx.decode.At_PC = 1;
				lora_data_tx.decode.At_PD = 0;

				// STARTGTIME_ 0318
				run_stucture.go_left_flag = 0;
				run_stucture.go_right_flag = 0;
				lora_data_tx.decode.At_PLEFT = 0;
				lora_data_tx.decode.At_PLEFT = 0;
				// ENDGTIME_ 0318

				run_stucture.run_auto = 0;
				lora_data_tx.decode.is_on_running = 0;
				Go_Point(dolly.p3, pan.p3, titl.p3, tower.p3); // no
			}
		}
		cs_key[6]++;
	}
	else if (lora_data_rx.key.is_run_PD)
	{
		lora_data_tx.key.is_run_PD = 1;													//反馈
		if (dolly.yg_on == 0 /*&&tower.yg_on==0*/ && pan.yg_on == 0 && titl.yg_on == 0) //摇杆控制状态下不运行
		{
			if (run_stucture.go_p4_flag == 0 || run_stucture.ON == 0)
			{
				run_stucture.go_p1_flag = 0; //运行到1点的标志
				run_stucture.go_p2_flag = 0; //运行到1点的标志
				run_stucture.go_p3_flag = 0; //运行到1点的标志
				run_stucture.go_p4_flag = 1; //运行到1点的标志

				lora_data_tx.decode.At_PA = 0; //按键显示灯
				lora_data_tx.decode.At_PB = 0;
				lora_data_tx.decode.At_PC = 0;
				lora_data_tx.decode.At_PD = 1;

				// STARTGTIME_ 0318
				run_stucture.go_left_flag = 0;
				run_stucture.go_right_flag = 0;
				lora_data_tx.decode.At_PLEFT = 0;
				lora_data_tx.decode.At_PLEFT = 0;
				// ENDGTIME_ 0318

				run_stucture.run_auto = 0;
				lora_data_tx.decode.is_on_running = 0;
				Go_Point(dolly.p4, pan.p4, titl.p4, tower.p4); // no
			}
		}
		cs_key[7]++;
	}
	//	else if(lora_data_rx.is_run_PLEFT){
	//		lora_data_tx.key.is_run_PLEFT=1;//反馈
	//		if(dolly.yg_on==0/*&&tower.yg_on==0*/&&pan.yg_on==0&&titl.yg_on==0)//摇杆控制状态下不运行
	//		{
	//			if(run_stucture.go_left_flag==0||run_stucture.ON==0)
	//			{
	//
	//				run_stucture.go_p1_flag=0;//运行到1点的标志
	//				run_stucture.go_p2_flag=0;//运行到1点的标志
	//				run_stucture.go_p3_flag=0;//运行到1点的标志
	//				run_stucture.go_p4_flag=0;//运行到1点的标志
	//				lora_data_tx.decode.At_PA=0;//按键显示灯
	//				lora_data_tx.decode.At_PB=0;
	//				lora_data_tx.decode.At_PC=0;
	//				lora_data_tx.decode.At_PD=0;
	//
	//				run_stucture.go_left_flag = 1;//运行到1点的标志
	//				run_stucture.go_right_flag = 0;
	//				lora_data_tx.decode.At_PLEFT=1;;//按键显示灯
	//				lora_data_tx.decode.At_PLEFT=0;
	//
	//				run_stucture.run_auto=0;
	//				lora_data_tx.decode.is_on_running=0;
	//				Go_Point(dolly.pleft,pan.position,titl.position,tower.position);		//no
	//			}
	//		}
	//		cs_key[8]++;
	//	}
	//	else if(lora_data_rx.is_run_PRIGHT){
	//		lora_data_tx.key.is_run_PRIGHT=1;//反馈
	//		if(dolly.yg_on==0/*&&tower.yg_on==0*/&&pan.yg_on==0&&titl.yg_on==0)//摇杆控制状态下不运行
	//		{
	//			if(run_stucture.go_right_flag==0||run_stucture.ON==0)
	//			{
	//				run_stucture.go_p1_flag=0;//运行到1点的标志
	//				run_stucture.go_p2_flag=0;//运行到1点的标志
	//				run_stucture.go_p3_flag=0;//运行到1点的标志
	//				run_stucture.go_p4_flag=0;//运行到1点的标志
	//				lora_data_tx.decode.At_PA=0;//按键显示灯
	//				lora_data_tx.decode.At_PB=0;
	//				lora_data_tx.decode.At_PC=0;
	//				lora_data_tx.decode.At_PD=0;
	//
	//				run_stucture.go_left_flag = 0;
	//				run_stucture.go_right_flag = 1;
	//				lora_data_tx.decode.At_PLEFT=0;
	//				lora_data_tx.decode.At_PLEFT=1;
	//
	//				run_stucture.run_auto=0;
	//				lora_data_tx.decode.is_on_running=0;
	//				Go_Point(dolly.pright,pan.position,titl.position,tower.position);		//no
	//			}
	//		}
	//		cs_key[9]++;
	//	}
	else
	{
		lora_data_tx.key.is_run_PA = 0;
		lora_data_tx.key.is_run_PB = 0;
		lora_data_tx.key.is_run_PC = 0;
		lora_data_tx.key.is_run_PD = 0;

		lora_data_tx.key.is_run_PLEFT = 0;
		lora_data_tx.key.is_run_PRIGHT = 0;
	}
}

//运行至预置点
void Go_Point(long int Point_d, long int Point_x, long int Point_y, long int Point_t)
{
	long int data[8];
	unsigned char len = 0;
	unsigned char pos = 0;
	
	if (run_stucture.go_p1_flag == 1)pos = 0;
	if (run_stucture.go_p2_flag == 1)pos = 1;
	if (run_stucture.go_p3_flag == 1)pos = 2;
	if (run_stucture.go_p4_flag == 1)pos = 3;
	
//	data[len++] = *( (&(dolly.p1)+ pos) );
//	data[len++] = *( (&(pan.p1)+pos) );
//	data[len++] = *( (&(titl.p1)+pos) );
//	data[len++] = *( (&(tower.p1)+pos) );
	data[len++] = Point_d;
	data[len++] = Point_x;
	data[len++] = Point_y;
	data[len++] = Point_t;
	data[len++] = *( (&(follow_focus_zoom.p1)+pos) );
	
	Go_Point_No_Stop(data,len);
	return;
 {
	dolly.go_p = Point_d;
	pan.go_p = Point_x;
	titl.go_p = Point_y;
	tower.go_p = Point_t;

LOOP_Go_Point:

	Point_d = dolly.go_p;
	Point_x = pan.go_p;
	Point_y = titl.go_p;
	Point_t = tower.go_p;

	//位置信息复位
	run_stucture.At_PA = 0;
	run_stucture.At_PB = 0;
	run_stucture.At_PC = 0;
	run_stucture.At_PD = 0;
	run_stucture.At_PLEFT = 0;
	run_stucture.At_PRIGHT = 0;

	// 1号跟焦器
	if (run_stucture.go_p1_flag == 1)
	{
		FollowFocus1.GoPointStop = 0;
		FollowFocus1.GoP1Flag = 1;
		FollowFocus1.GoP2Flag = 0;
		FollowFocus1.GoP3Flag = 0;
		FollowFocus1.GoP4Flag = 0;
	}
	if (run_stucture.go_p2_flag == 1)
	{
		FollowFocus1.GoPointStop = 0;
		FollowFocus1.GoP1Flag = 0;
		FollowFocus1.GoP2Flag = 1;
		FollowFocus1.GoP3Flag = 0;
		FollowFocus1.GoP4Flag = 0;
	}
	if (run_stucture.go_p3_flag == 1)
	{
		FollowFocus1.GoPointStop = 0;
		FollowFocus1.GoP1Flag = 0;
		FollowFocus1.GoP2Flag = 0;
		FollowFocus1.GoP3Flag = 1;
		FollowFocus1.GoP4Flag = 0;
	}
	if (run_stucture.go_p4_flag == 1)
	{
		FollowFocus1.GoPointStop = 0;
		FollowFocus1.GoP1Flag = 0;
		FollowFocus1.GoP2Flag = 0;
		FollowFocus1.GoP3Flag = 0;
		FollowFocus1.GoP4Flag = 1;
	}

	//大疆稳定器跟焦器
	if (run_stucture.go_p1_flag == 1)
	{
		DJI_SDK_DATA.go_p1_flag = 1;
		DJI_SDK_DATA.go_p2_flag = 0;
		DJI_SDK_DATA.go_p3_flag = 0;
		DJI_SDK_DATA.go_p4_flag = 0;
	}
	if (run_stucture.go_p2_flag == 1)
	{
		DJI_SDK_DATA.go_p1_flag = 0;
		DJI_SDK_DATA.go_p2_flag = 1;
		DJI_SDK_DATA.go_p3_flag = 0;
		DJI_SDK_DATA.go_p4_flag = 0;
	}
	if (run_stucture.go_p3_flag == 1)
	{
		DJI_SDK_DATA.go_p1_flag = 0;
		DJI_SDK_DATA.go_p2_flag = 0;
		DJI_SDK_DATA.go_p3_flag = 1;
		DJI_SDK_DATA.go_p4_flag = 0;
	}
	if (run_stucture.go_p4_flag == 1)
	{
		DJI_SDK_DATA.go_p1_flag = 0;
		DJI_SDK_DATA.go_p2_flag = 0;
		DJI_SDK_DATA.go_p3_flag = 0;
		DJI_SDK_DATA.go_p4_flag = 1;
	}

	if (dolly.yg_on == 0 && (run_stucture.syn_flag == 0 || (run_stucture.syn_flag && pan.yg_on == 0 && titl.yg_on == 0))) //摇杆控制状态下不运行
	{
		//计算运行路程，确定需要运行的轴
		if (dolly.position > Point_d) //车
		{
			dolly.S = dolly.position - Point_d;
			dolly.set = 1;
		}
		else if (dolly.position < Point_d)
		{
			dolly.S = Point_d - dolly.position;
			dolly.set = 1;
		}
		else
		{
			dolly.S = 0;
			dolly.set = 0;
		}
		if (dolly.KnobZeroFlag == 1)
		{
			dolly.S = 0;
			dolly.set = 0;
		}

		if (run_stucture.syn_flag) //云台参与同步
		{
			if (pan.position > Point_x) //云台 ，X轴
			{
				pan.S = pan.position - Point_x;
				pan.set = 1;
			}
			else if (pan.position < Point_x)
			{
				pan.S = Point_x - pan.position;
				pan.set = 1;
			}
			else
			{
				pan.S = 0;
				pan.set = 0;
			}

			if (titl.position > Point_y) //云台 ，Y轴
			{
				titl.S = titl.position - Point_y;
				titl.set = 1;
			}
			else if (titl.position < Point_y)
			{
				titl.S = Point_y - titl.position;
				titl.set = 1;
			}
			else
			{
				titl.S = 0;
				titl.set = 0;
			}

			if (pan.KnobZeroFlag == 1)
			{
				pan.S = 0;
				pan.set = 0;
			}
			if (titl.KnobZeroFlag == 1)
			{
				titl.S = 0;
				titl.set = 0;
			}
		}
		else
		{
			pan.S = 0;
			pan.set = 0;
			titl.S = 0;
			titl.set = 0;
		}

		//比较得出主轴
		if (dolly.set != 0 || pan.set != 0 || titl.set != 0)
		{
			if (dolly.S >= pan.S && dolly.S >= titl.S && dolly.S >= tower.S)
			{
				dolly.lead = 1;
				pan.lead = 0;
				titl.lead = 0;
			}
			else if (pan.S >= dolly.S && pan.S >= titl.S && pan.S >= tower.S)
			{
				dolly.lead = 0;
				pan.lead = 1;
				titl.lead = 0;
			}
			else if (titl.S >= dolly.S && titl.S >= pan.S && titl.S >= tower.S)
			{
				dolly.lead = 0;
				pan.lead = 0;
				titl.lead = 1;
			}
			else if (tower.S >= dolly.S && tower.S >= pan.S && tower.S >= titl.S)
			{
				dolly.lead = 0;
				pan.lead = 0;
				titl.lead = 0;
			}
		}
		else
		{ //其他轴都在原位置,可能跟焦器不在同一点

			if (lora_data_rx.key.syn_flag == 1)
			{ //同步开关
				unsigned char point_count = 0;
				DJI_SDK_DATA.go_point_time = 8; // 0.1s
				DJI_SDK_DATA.syschronous_movement_state = 0x01;

				FollowFocus1.FollowTime = 1000;
				gFollowFocusGoPointCommandFlag = 1;

				if (run_stucture.run_auto == 1)
				{
					if (DJI_SDK_DATA.follow_focus_point.p1_set_flag == 1)
						point_count++;
					if (DJI_SDK_DATA.follow_focus_point.p2_set_flag == 1)
						point_count++;
					if (DJI_SDK_DATA.follow_focus_point.p3_set_flag == 1)
						point_count++;
					if (DJI_SDK_DATA.follow_focus_point.p4_set_flag == 1)
						point_count++;
					if (point_count >= 2)
					{
						DJI_SDK_DATA.syschronous_movement_state = 0x00;
						if (DJI_SDK_DATA.follow_focus_one_move_state == 0)
						{
							DJI_SDK_DATA.follow_focus_one_move_state = 1;
						}
					}
					else
					{
						DJI_SDK_DATA.follow_focus_one_move_state = 0;
					}
				}
				else
				{
					DJI_SDK_DATA.follow_focus_one_move_state = 0xF0;
				}
			}
			point_switch_struct.point_position_same = 1; //两点所有轴位置全都相同,去前台切换点
		}
		tower.lead = 0;
		if ((dolly.lead && (dolly.Run_I_C == 0 || dolly.Run_I_C == 1)) || (pan.lead && (pan.Run_I_C == 0 || pan.Run_I_C == 1)) || (titl.lead && (titl.Run_I_C == 0 || titl.Run_I_C == 1)))
		{
			run_stucture.ON = 0;
			run_stucture.stop_and_run = 0;
		}

		if (run_stucture.ON == 0) //不在运行状态
		{
			if (dolly.lead)
			{
				dolly.S_MAX_I_C = Check_J_MAX(dolly.S, dolly.Run_I_C); //路程对应的最大速度（加速的最高次数）

				if (dolly.V_MAX_I_C > dolly.S_MAX_I_C) //选择小的最高速度
				{
					dolly.I_C = dolly.S_MAX_I_C;
				}
				else
				{
					dolly.I_C = dolly.V_MAX_I_C;
				}

				dolly.S_DRC = 1 + (dolly.I_C + 1) * dolly.I_C / 10 + dolly.I_C / 5 * 3; //计算减速距离

				//虚拟边界带减速距离停止
				if (dolly.position > Point_d) //确定方向和减速位置
				{
					dolly.dir = 0;
					CW_0;
					dolly.p_DRC = Point_d + dolly.S_DRC;
				}
				else if (dolly.position < Point_d) // 电机所在位置的方向
				{
					dolly.dir = 1;
					CW_1;
					dolly.p_DRC = Point_d - dolly.S_DRC;
				}

				run_stucture.run_time = dolly.I_C * 10 + (dolly.S - 2 * dolly.S_DRC) * 1000 / (20 * dolly.I_C) / 2; //单位ms(注：时间除以2，频率计算差一倍)
				UE155.run_time = (run_stucture.run_time + 500) / 1000;												//四舍五入转化为秒
				// Check_position();//比较位置，设置运行时间，启动运行；
				TX422_run_time(UE155.run_time); //设置球机运行时间

				//大疆稳定器同步运行
				{
					if (lora_data_rx.key.syn_flag == 1)
					{ //同步开关
						unsigned int timeTmp = 0;
						timeTmp = (run_stucture.run_time) / 100;
						DJI_SDK_DATA.go_point_time = timeTmp; // 0.1s
						DJI_SDK_DATA.syschronous_movement_state = 0x01;
					}
				}

				// 外置跟焦器运行时间
				if (lora_data_rx.key.syn_flag == 1)
				{ //同步开关
					FollowFocus1.FollowTime = run_stucture.run_time;
					gFollowFocusGoPointCommandFlag = 1;
				}

				dolly.acc = 1;
				dolly.Run_I_C = 0; //从零开始加速
				dolly.T_inter_T = 1;
				//启动
				SetPWM(200000);
				TIM_Cmd(TIM10, ENABLE);		//change by hwz 20230308
				dolly.ON = 1;
				cs_time[0] = 0;

				if (pan.set) //确定方向和启动
				{
					if (pan.position > Point_x) //确定方向和减速位置
					{
						pan.dir = 0;
						CW2_0;
					}
					else
					{
						pan.dir = 1;
						CW2_1;
					}
					SetPWM2(200000);
					TIM_Cmd(TIM2, ENABLE);
					pan.ON = 1;
				}
				if (titl.set)
				{
					if (titl.position > Point_y) //确定方向和减速位置
					{
						titl.dir = 0;
						CW3_0;
					}
					else
					{
						titl.dir = 1;
						CW3_1;
					}
					SetPWM3(200000);
					TIM_Cmd(TIM3, ENABLE);
					titl.ON = 1;
				}
				run_stucture.ON = 1;
			}
			else if (pan.lead)
			{
				pan.S_MAX_I_C = Check_J_MAX(pan.S, pan.Run_I_C); //路程对应的最大速度（加速的最高次数）

				if (dolly.V_MAX_I_C > pan.S_MAX_I_C) //选择小的最高速度
				{
					pan.I_C = pan.S_MAX_I_C;
				}
				else
				{
					pan.I_C = dolly.V_MAX_I_C;
				}
				pan.S_DRC = 1 + (pan.I_C + 1) * pan.I_C / 10 + pan.I_C / 5 * 3; //计算减速距离

				if (pan.position > Point_x) //确定方向和减速位置
				{
					pan.dir = 0;
					CW2_0;
					pan.p_DRC = Point_x + pan.S_DRC;
				}
				else if (pan.position < Point_x)
				{
					pan.dir = 1;
					CW2_1;
					pan.p_DRC = Point_x - pan.S_DRC;
				}

				run_stucture.run_time = pan.I_C * 10 + (pan.S - 2 * pan.S_DRC) * 1000 / (20 * pan.I_C) / 2; //单位ms(注：时间除以2，频率计算差一倍)

				//大疆稳定器同步运行
				{
					if (lora_data_rx.key.syn_flag == 1)
					{ //同步开关
						unsigned char timeTmp = 0;
						timeTmp = (run_stucture.run_time) / 100;
						DJI_SDK_DATA.go_point_time = timeTmp; // 0.1s
						DJI_SDK_DATA.syschronous_movement_state = 0x01;
					}
				}

				// 外置跟焦器运行时间
				if (lora_data_rx.key.syn_flag == 1)
				{ //同步开关
					FollowFocus1.FollowTime = run_stucture.run_time;
					gFollowFocusGoPointCommandFlag = 1;
				}

				pan.dec = 0;
				pan.acc = 1;
				pan.Run_I_C = 0; //从零开始加速
				pan.T_inter_T = 1;
				//启动
				SetPWM2(200000);
				TIM_Cmd(TIM2, ENABLE);
				pan.ON = 1;

				if (dolly.set) //确定方向和启动
				{
					if (dolly.position > Point_d) //确定方向和减速位置
					{
						dolly.dir = 0;
						CW_0;
					}
					else
					{
						dolly.dir = 1;
						CW_1;
					}
					SetPWM(200000);
					TIM_Cmd(TIM10, ENABLE);			//change by hwz 20230308
					dolly.ON = 1;
				}
				if (titl.set)
				{
					if (titl.position > Point_y) //确定方向和减速位置
					{
						titl.dir = 0;
						CW3_0;
					}
					else
					{
						titl.dir = 1;
						CW3_1;
					}
					SetPWM3(200000);
					TIM_Cmd(TIM3, ENABLE);
					titl.ON = 1;
				}
				run_stucture.ON = 1;
			}
			else if (titl.lead)
			{
				titl.S_MAX_I_C = Check_J_MAX(titl.S, titl.Run_I_C); //路程对应的最大速度（加速的最高次数）

				if (dolly.V_MAX_I_C > titl.S_MAX_I_C) //选择小的最高速度(自动运行限速由dolly控制)
				{
					titl.I_C = titl.S_MAX_I_C;
				}
				else
				{
					titl.I_C = dolly.V_MAX_I_C;
				}
				titl.S_DRC = 1 + (titl.I_C + 1) * titl.I_C / 10 + titl.I_C / 5 * 3; //计算减速距离

				if (titl.position > Point_y) //确定方向和减速位置
				{
					titl.dir = 0;
					CW3_0;
					titl.p_DRC = Point_y + titl.S_DRC;
				}
				else if (titl.position < Point_y)
				{
					titl.dir = 1;
					CW3_1;
					titl.p_DRC = Point_y - titl.S_DRC;
				}

				run_stucture.run_time = titl.I_C * 10 + (titl.S - 2 * titl.S_DRC) * 1000 / (20 * titl.I_C) / 2; //单位ms(注：时间除以2，频率计算差一倍)

				//大疆稳定器同步运行
				{
					if (lora_data_rx.key.syn_flag == 1)
					{ //同步开关
						unsigned char timeTmp = 0;
						timeTmp = (run_stucture.run_time) / 100;
						DJI_SDK_DATA.go_point_time = timeTmp; // 0.1s
						DJI_SDK_DATA.syschronous_movement_state = 0x01;
					}
				}

				// 外置跟焦器运行时间
				if (lora_data_rx.key.syn_flag == 1)
				{ //同步开关
					FollowFocus1.FollowTime = run_stucture.run_time;
					gFollowFocusGoPointCommandFlag = 1;
				}

				titl.acc = 1;
				titl.dec = 0;
				titl.Run_I_C = 0; //从零开始加速
				titl.T_inter_T = 1;

				SetPWM3(200000);
				TIM_Cmd(TIM3, ENABLE);
				titl.ON = 1;
				if (dolly.set) //确定方向和启动
				{
					if (dolly.position > Point_d) //确定方向和减速位置
					{
						dolly.dir = 0;
						CW_0;
					}
					else
					{
						dolly.dir = 1;
						CW_1;
					}
					SetPWM(200000);
					TIM_Cmd(TIM10, ENABLE);
					dolly.ON = 1;
				}
				if (pan.set)
				{
					if (pan.position > Point_x) //确定方向和减速位置
					{
						pan.dir = 0;
						CW2_0;
					}
					else
					{
						pan.dir = 1;
						CW2_1;
					}
					SetPWM2(200000);
					TIM_Cmd(TIM2, ENABLE);
					pan.ON = 1;
				}
				run_stucture.ON = 1;
			}
			else if (tower.lead)
			{
				tower.S_MAX_I_C = Check_J_MAX(tower.S, tower.Run_I_C); //路程对应的最大速度（加速的最高次数）

				if (dolly.V_MAX_I_C > tower.S_MAX_I_C) //选择小的最高速度
				{
					tower.I_C = tower.S_MAX_I_C;
				}
				else
				{
					tower.I_C = dolly.V_MAX_I_C;
				}
				tower.S_DRC = 1 + (tower.I_C + 1) * tower.I_C / 10 + tower.I_C / 5 * 3; //计算减速距离

				if (tower.position > Point_t) //确定方向和减速位置
				{
					tower.dir = 0;
					CW5_0;
					tower.p_DRC = Point_t + tower.S_DRC;
				}
				else if (tower.position < Point_t)
				{
					tower.dir = 1;
					CW5_1;
					tower.p_DRC = Point_t - tower.S_DRC;
				}

				tower.acc = 1;
				tower.Run_I_C = 0; //从零开始加速
				tower.T_inter_T = 1;

				SetPWM5(200000);
				TIM_Cmd(TIM5, ENABLE);
				tower.ON = 1;
				if (dolly.set) //确定方向和启动
				{
					if (dolly.position > Point_d) //确定方向和减速位置
					{
						dolly.dir = 0;
						CW_0;
					}
					else
					{
						dolly.dir = 1;
						CW_1;
					}
					SetPWM(200000);
					TIM_Cmd(TIM10, ENABLE);
					dolly.ON = 1;
				}
				if (pan.set)
				{
					if (pan.position > Point_x) //确定方向和减速位置
					{
						pan.dir = 0;
						CW2_0;
					}
					else
					{
						pan.dir = 1;
						CW2_1;
					}
					SetPWM2(200000);
					TIM_Cmd(TIM2, ENABLE);
					pan.ON = 1;
				}
				if (titl.set)
				{
					if (titl.position > Point_y) //确定方向和减速位置
					{
						titl.dir = 0;
						CW3_0;
					}
					else
					{
						titl.dir = 1;
						CW3_1;
					}
					SetPWM3(200000);
					TIM_Cmd(TIM3, ENABLE);
					titl.ON = 1;
				}
				run_stucture.ON = 1;
			}
			else
			{
				UE155.run_time = (48 - v_pan_max) / 2 + 1; //运行时间
				TX422_run_time(UE155.run_time);			   //设置球机运行时间
														   /* Check_position();    //比较位置，设置运行时间，启动运行； */
			}
		}
		else //在运动过程中则停止，重新启动
		{
			Tx422_Buf[1] = 'P';
			Tx422_Buf[2] = '5';
			Tx422_Buf[3] = '0';
			Tx422_Buf[4] = 0x0D;
			UE155.stop_flage = 1;
			DMA_tx5(Tx422_Buf, 5); //云台停止

			// 自复位电位器控制变焦
			Follow_Focus_Synchronous_Movement_Over();

			// 大疆稳定器同步停止3
			Camera_Stabilizer_Speed_Control(0, 0, 0, 0x80);
			DJI_Camera_Stabilizer_Synchronous_Movement_Over(0);
			DJI_SDK_DATA.follow_focus_syschronous_movement_state = 0; // 跟焦器同步运行标志位

			if (dolly.lead)
			{
				dolly.acc = 0;
				dolly.dec = 1;
				dolly.I_C = 0;
				run_stucture.stop_and_run = 1; //停止后，启动
			}
			else if (pan.lead)
			{
				pan.acc = 0;
				pan.dec = 1;
				pan.I_C = 0;
				run_stucture.stop_and_run = 1; //停止后，启动
			}
			else if (titl.lead)
			{
				titl.acc = 0;
				titl.dec = 1;
				titl.I_C = 0;
				run_stucture.stop_and_run = 1; //停止后，启动
			}
			else if (tower.lead)
			{
				tower.acc = 0;
				tower.dec = 1;
				tower.I_C = 0;
				run_stucture.stop_and_run = 1; //停止后，启动
			}
		}
	}
 }
}

////////////////////////////////////////////////
void Go_Point_No_Stop(long int *data,unsigned char len)
{
	unsigned char pos = 0;
	long int Point_d,Point_x,Point_y,Point_t,Point_z;
	
	dolly.go_p = *(data + pos++);
	pan.go_p = *(data + pos++);
	titl.go_p = *(data + pos++);
	tower.go_p = *(data + pos++);
	follow_focus_zoom.go_p = *(data + pos++);
	// pos == len
	
LOOP_Go_Point:

	Point_d = dolly.go_p;
	Point_x = pan.go_p;
	Point_y = titl.go_p;
	Point_t = tower.go_p;
	Point_z = follow_focus_zoom.go_p;
	
	//位置信息复位
	run_stucture.At_PA = 0;
	run_stucture.At_PB = 0;
	run_stucture.At_PC = 0;
	run_stucture.At_PD = 0;
	run_stucture.At_PLEFT = 0;
	run_stucture.At_PRIGHT = 0;

	/////////////////////////////
	{ // 1号跟焦器
		if (run_stucture.go_p1_flag == 1)
		{
			FollowFocus1.GoPointStop = 0;
			FollowFocus1.GoP1Flag = 1;
			FollowFocus1.GoP2Flag = 0;
			FollowFocus1.GoP3Flag = 0;
			FollowFocus1.GoP4Flag = 0;
		}
		if (run_stucture.go_p2_flag == 1)
		{
			FollowFocus1.GoPointStop = 0;
			FollowFocus1.GoP1Flag = 0;
			FollowFocus1.GoP2Flag = 1;
			FollowFocus1.GoP3Flag = 0;
			FollowFocus1.GoP4Flag = 0;
		}
		if (run_stucture.go_p3_flag == 1)
		{
			FollowFocus1.GoPointStop = 0;
			FollowFocus1.GoP1Flag = 0;
			FollowFocus1.GoP2Flag = 0;
			FollowFocus1.GoP3Flag = 1;
			FollowFocus1.GoP4Flag = 0;
		}
		if (run_stucture.go_p4_flag == 1)
		{
			FollowFocus1.GoPointStop = 0;
			FollowFocus1.GoP1Flag = 0;
			FollowFocus1.GoP2Flag = 0;
			FollowFocus1.GoP3Flag = 0;
			FollowFocus1.GoP4Flag = 1;
		}
	}

	/////////////////////////////
	{ //大疆稳定器跟焦器
		if (run_stucture.go_p1_flag == 1)
		{
			DJI_SDK_DATA.go_p1_flag = 1;
			DJI_SDK_DATA.go_p2_flag = 0;
			DJI_SDK_DATA.go_p3_flag = 0;
			DJI_SDK_DATA.go_p4_flag = 0;
		}
		if (run_stucture.go_p2_flag == 1)
		{
			DJI_SDK_DATA.go_p1_flag = 0;
			DJI_SDK_DATA.go_p2_flag = 1;
			DJI_SDK_DATA.go_p3_flag = 0;
			DJI_SDK_DATA.go_p4_flag = 0;
		}
		if (run_stucture.go_p3_flag == 1)
		{
			DJI_SDK_DATA.go_p1_flag = 0;
			DJI_SDK_DATA.go_p2_flag = 0;
			DJI_SDK_DATA.go_p3_flag = 1;
			DJI_SDK_DATA.go_p4_flag = 0;
		}
		if (run_stucture.go_p4_flag == 1)
		{
			DJI_SDK_DATA.go_p1_flag = 0;
			DJI_SDK_DATA.go_p2_flag = 0;
			DJI_SDK_DATA.go_p3_flag = 0;
			DJI_SDK_DATA.go_p4_flag = 1;
		}
	}
	/////////////////////////////
	if ( dolly.yg_on == 0 && (run_stucture.syn_flag == 0 || (run_stucture.syn_flag && pan.yg_on == 0 && titl.yg_on == 0 /*&& follow_focus_zoom.yg_on == 0*/ )) 
	) //摇杆控制状态下不运行
	{
		//计算运行路程，确定需要运行的轴
		if (dolly.position > Point_d) //车
		{
			dolly.S = dolly.position - Point_d;
			dolly.set = 1;
		}
		else if (dolly.position < Point_d)
		{
			dolly.S = Point_d - dolly.position;
			dolly.set = 1;
		}
		else
		{
			dolly.S = 0;
			dolly.set = 0;
		}
		//速度为零
		if (dolly.KnobZeroFlag == 1)
		{
			dolly.S = 0;
			dolly.set = 0;
		}

		if (run_stucture.syn_flag) //云台参与同步
		{
			if (pan.position > Point_x) //云台,pan 轴
			{
				pan.S = pan.position - Point_x;
				pan.set = 1;
			}
			else if (pan.position < Point_x)
			{
				pan.S = Point_x - pan.position;
				pan.set = 1;
			}
			else
			{
				pan.S = 0;
				pan.set = 0;
			}

			if (titl.position > Point_y) //云台,titl 轴
			{
				titl.S = titl.position - Point_y;
				titl.set = 1;
			}
			else if (titl.position < Point_y)
			{
				titl.S = Point_y - titl.position;
				titl.set = 1;
			}
			else
			{
				titl.S = 0;
				titl.set = 0;
			}
			
//			if (follow_focus_zoom.position > Point_z) //跟焦器,follow_focus_zoom 轴
//			{
//				follow_focus_zoom.S = follow_focus_zoom.position - Point_z;
//				follow_focus_zoom.set = 1;
//			}
//			else if (follow_focus_zoom.position < Point_z)
//			{
//				follow_focus_zoom.S = Point_z - follow_focus_zoom.position;
//				follow_focus_zoom.set = 1;
//			}
//			else
//			{
//				follow_focus_zoom.S = 0;
//				follow_focus_zoom.set = 0;
//			}
			follow_focus_zoom.S = 0;
			follow_focus_zoom.set = 0;
			
			//速度为零
			if (pan.KnobZeroFlag == 1)
			{
				pan.S = 0;
				pan.set = 0;
			}
			if (titl.KnobZeroFlag == 1)
			{
				titl.S = 0;
				titl.set = 0;
			}
			if (follow_focus_zoom.KnobZeroFlag == 1)
			{
				follow_focus_zoom.S = 0;
				follow_focus_zoom.set = 0;
			}
		}
		else
		{
			pan.S = 0;
			pan.set = 0;
			titl.S = 0;
			titl.set = 0;
			follow_focus_zoom.S = 0;
			follow_focus_zoom.set = 0;
		}
		
	
		//比较得出主轴
		if (dolly.set != 0 /*|| pan.set != 0 || titl.set != 0 || follow_focus_zoom.set != 0*/ )
		{
			//if ( dolly.S >= pan.S && dolly.S >= titl.S && dolly.S >= follow_focus_zoom.S)
			//{
			//	dolly.lead = 1;
			//	pan.lead = 0;
			//	titl.lead = 0;
			//	follow_focus_zoom.lead = 0;
			//}
			//else if ( pan.S >= dolly.S && pan.S >= titl.S && pan.S >= follow_focus_zoom.S)
			//{
			//	dolly.lead = 0;
			//	pan.lead = 1;
			//	titl.lead = 0;
			//	follow_focus_zoom.lead = 0;
			//}
			//else if ( titl.S >= dolly.S && titl.S >= pan.S && titl.S >= follow_focus_zoom.S)
			//{
			//	dolly.lead = 0;
			//	pan.lead = 0;
			//	titl.lead = 1;
			//	follow_focus_zoom.lead = 0;
			//}
			//else if( follow_focus_zoom.S >= dolly.S && follow_focus_zoom.S >= pan.S && follow_focus_zoom.S >= titl.S )
			//{
			//	dolly.lead = 0;
			//	pan.lead = 0;
			//	titl.lead = 0;
			//	follow_focus_zoom.lead = 1;
			//}
			
			/////////////////////////////////
			float dolly_tmp = 0,pan_tmp = 0,titl_tmp = 0,follow_focus_tmp = 0;
			{
				//dolly 速度计算
				if( dolly.set ){
					dolly.S_MAX_I_C = Check_J_MAX(dolly.S, dolly.Run_I_C); //路程对应的最大速度（加速的最高次数）
					if(dolly.V_MAX_I_C > dolly.S_MAX_I_C)dolly.I_C = dolly.S_MAX_I_C;	//选择小的最高速度
					else dolly.I_C = dolly.V_MAX_I_C;
					dolly_tmp = dolly.S/dolly.I_C;
				}
				
				//pan 速度计算
				if( pan.set ){
					pan.S_MAX_I_C = Check_J_MAX(pan.S, pan.Run_I_C); //路程对应的最大速度（加速的最高次数）
					if(pan.V_MAX_I_C > pan.S_MAX_I_C)pan.I_C = pan.S_MAX_I_C;	//选择小的最高速度
					else pan.I_C = pan.V_MAX_I_C;
					pan_tmp = pan.S/pan.I_C;
				}
				
				//titl 速度计算
				if( titl.set ){
					titl.S_MAX_I_C = Check_J_MAX(titl.S, titl.Run_I_C); //路程对应的最大速度（加速的最高次数）
					if(titl.V_MAX_I_C > titl.S_MAX_I_C)titl.I_C = titl.S_MAX_I_C;	//选择小的最高速度
					else titl.I_C = titl.V_MAX_I_C;
					titl_tmp = titl.S/titl.I_C;
				}
			}
			
			dolly.lead = 1;	//固定主轴
			pan.lead = 0;
			titl.lead = 0;
			follow_focus_zoom.lead = 0;
			
			//if( dolly_tmp >= pan_tmp && dolly_tmp >= titl_tmp && dolly_tmp >= follow_focus_tmp )
			//{
			//	dolly.lead = 1;
			//	pan.lead = 0;
			//	titl.lead = 0;
			//	follow_focus_zoom.lead = 0;
			//}
			//else if( pan_tmp >= dolly_tmp && pan_tmp >= titl_tmp && pan_tmp >= follow_focus_tmp )
			//{
			//	dolly.lead = 0;
			//	pan.lead = 1;
			//	titl.lead = 0;
			//	follow_focus_zoom.lead = 0;
			//}
			//else if( titl_tmp >= dolly_tmp && titl_tmp >= pan_tmp && titl_tmp >= follow_focus_tmp )
			//{
			//	dolly.lead = 0;
			//	pan.lead = 0;
			//	titl.lead = 1;
			//	follow_focus_zoom.lead = 0;
			//}
			//else if( follow_focus_tmp >= dolly_tmp && follow_focus_tmp >= pan_tmp && follow_focus_tmp >= titl_tmp )
			//{
			//	dolly.lead = 0;
			//	pan.lead = 0;
			//	titl.lead = 0;
			//	follow_focus_zoom.lead = 1;
			//}
			
			///////////////////////////////////////////
			{ //是否需要连续自动运行
				unsigned char now_go_point = 0;
				if (run_stucture.go_p1_flag == 1)now_go_point = 1;
				else if (run_stucture.go_p2_flag == 1)now_go_point = 2;
				else if (run_stucture.go_p3_flag == 1)now_go_point = 3;
				else if (run_stucture.go_p4_flag == 1)now_go_point = 4;
				
				if ((now_go_point == run_stucture.synchronous_run.boundary_point_1) || (now_go_point == run_stucture.synchronous_run.boundary_point_2))
				{
					run_stucture.synchronous_run.run_no_stop = 0;
				}
				else
				{
					run_stucture.synchronous_run.run_no_stop = 1;	//不停止连续运行
				}
				if (run_stucture.synchronous_run.go_some_one_point == 1)
				{
					run_stucture.synchronous_run.go_some_one_point = 0;
					run_stucture.synchronous_run.run_no_stop = 0;
				}
				// run_stucture.synchronous_run.run_no_stop = 0; //不需要不停止连续运行
			}
		}
		else
		{ //其他轴都在原位置,可能跟焦器不在同一点
			if (run_stucture.run_auto)
			{
				if (run_stucture.syn_flag) //同步
				{
					////////////////////////////////////
					{ // 自制跟焦器
						FollowFocus1.FollowTime = 1000;
						gFollowFocusGoPointCommandFlag = 1;
					}

					//////////////////////
					{ // 大疆跟焦器
						unsigned char point_count = 0;
						if (DJI_SDK_DATA.follow_focus_point.p1_set_flag == 1)
							point_count++;
						if (DJI_SDK_DATA.follow_focus_point.p2_set_flag == 1)
							point_count++;
						if (DJI_SDK_DATA.follow_focus_point.p3_set_flag == 1)
							point_count++;
						if (DJI_SDK_DATA.follow_focus_point.p4_set_flag == 1)
							point_count++;
						if (point_count >= 2)
						{
							DJI_SDK_DATA.syschronous_movement_state = 0x00;
							DJI_SDK_DATA.follow_focus_one_move_state = 1;
						}
					}
				}
				point_switch_struct.point_position_same = 1; //两点所有轴位置全都相同,去前台切换点
			}
		}

		if (dolly.lead)
		{
			dolly.S_DRC = 1 + (dolly.I_C + 1) * dolly.I_C / 10 + dolly.I_C / 5 * 3; //计算减速距离

			if (dolly.position > Point_d) //确定方向和减速位置
			{
				dolly.dir = 0;
				CW_0;
				dolly.p_DRC = Point_d + dolly.S_DRC;
			}
			else if (dolly.position < Point_d) // 电机所在位置的方向
			{
				dolly.dir = 1;
				CW_1;
				dolly.p_DRC = Point_d - dolly.S_DRC;
			}

			//球机同步
			run_stucture.run_time = dolly.I_C * 10 + (dolly.S - 2 * dolly.S_DRC) * 1000 / (20 * dolly.I_C) / 2; //单位ms(注：时间除以2，频率计算差一倍)
			UE155.run_time = (run_stucture.run_time + 500) / 1000;												//四舍五入转化为秒
			// Check_position();//比较位置，设置运行时间，启动运行；
			TX422_run_time(UE155.run_time); //设置球机运行时间
			
			//////////////////////////////////////////////////////
			if( run_stucture.run_time <= 100 )
			{
				run_stucture.run_time = 100;
			}
			{	//大疆稳定器同步运行
				if (lora_data_rx.key.syn_flag == 1)
				{ //同步开关
					unsigned int timeTmp = 0;
					timeTmp = (run_stucture.run_time) / 100;
					DJI_SDK_DATA.go_point_time = timeTmp; // 0.1s
					DJI_SDK_DATA.syschronous_movement_state = 0x01;
				}
			}

			// 外置跟焦器运行时间
			if (lora_data_rx.key.syn_flag == 1)
			{ //同步开关
				FollowFocus1.FollowTime = run_stucture.run_time;
				gFollowFocusGoPointCommandFlag = 1;
			}
		}
		else if (pan.lead)
		{
			pan.S_DRC = 1 + (pan.I_C + 1) * pan.I_C / 10 + pan.I_C / 5 * 3; //计算减速距离

			if (pan.position > Point_x) //确定方向和减速位置
			{
				pan.dir = 0;
				CW2_0;
				pan.p_DRC = Point_x + pan.S_DRC;
			}
			else if (pan.position < Point_x)
			{
				pan.dir = 1;
				CW2_1;
				pan.p_DRC = Point_x - pan.S_DRC;
			}
			
			//球机同步
			run_stucture.run_time = pan.I_C * 10 + (pan.S - 2 * pan.S_DRC) * 1000 / (20 * pan.I_C) / 2; //单位ms(注：时间除以2，频率计算差一倍)
			UE155.run_time = (run_stucture.run_time + 500) / 1000;												//四舍五入转化为秒
			// Check_position();//比较位置，设置运行时间，启动运行；
			TX422_run_time(UE155.run_time); //设置球机运行时间
			//////////////////////////////////////////////
			if( run_stucture.run_time <= 100 )
			{
				run_stucture.run_time = 100;
			}
			{	//大疆稳定器同步运行
				if (lora_data_rx.key.syn_flag == 1)
				{ //同步开关
					unsigned char timeTmp = 0;
					timeTmp = (run_stucture.run_time) / 100;
					DJI_SDK_DATA.go_point_time = timeTmp; // 0.1s
					DJI_SDK_DATA.syschronous_movement_state = 0x01;
				}
			}

			// 外置跟焦器运行时间
			if (lora_data_rx.key.syn_flag == 1)
			{ //同步开关
				FollowFocus1.FollowTime = run_stucture.run_time;
				gFollowFocusGoPointCommandFlag = 1;
			}
		}
		else if (titl.lead)
		{
			titl.S_DRC = 1 + (titl.I_C + 1) * titl.I_C / 10 + titl.I_C / 5 * 3; //计算减速距离

			if (titl.position > Point_y) //确定方向和减速位置
			{
				titl.dir = 0;
				CW3_0;
				titl.p_DRC = Point_y + titl.S_DRC;
			}
			else if (titl.position < Point_y)
			{
				titl.dir = 1;
				CW3_1;
				titl.p_DRC = Point_y - titl.S_DRC;
			}
	
			////////////////////////////////////////////////////////
			//球机同步
			run_stucture.run_time = titl.I_C * 10 + (titl.S - 2 * titl.S_DRC) * 1000 / (20 * titl.I_C) / 2; //单位ms(注：时间除以2，频率计算差一倍)
			UE155.run_time = (run_stucture.run_time + 500) / 1000;												//四舍五入转化为秒
			// Check_position();//比较位置，设置运行时间，启动运行；
			TX422_run_time(UE155.run_time); //设置球机运行时间
			////////////////////////////////////////////////////////
			if( run_stucture.run_time <= 100 )
			{
				run_stucture.run_time = 100;
			}
			{	//大疆稳定器同步运行
				if (lora_data_rx.key.syn_flag == 1)
				{ //同步开关
					unsigned char timeTmp = 0;
					timeTmp = (run_stucture.run_time) / 100;
					DJI_SDK_DATA.go_point_time = timeTmp; // 0.1s
					DJI_SDK_DATA.syschronous_movement_state = 0x01;
				}
			}

			// 外置跟焦器运行时间
			if (lora_data_rx.key.syn_flag == 1)
			{ //同步开关
				FollowFocus1.FollowTime = run_stucture.run_time;
				gFollowFocusGoPointCommandFlag = 1;
			}
		}
		else if (follow_focus_zoom.lead)
		{
			follow_focus_zoom.S_MAX_I_C = Check_J_MAX(follow_focus_zoom.S, follow_focus_zoom.Run_I_C); //路程对应的最大速度（加速的最高次数）

			if (follow_focus_zoom.V_MAX_I_C > follow_focus_zoom.S_MAX_I_C) //选择小的最高速度(自动运行限速由dolly控制)
			{
				follow_focus_zoom.I_C = follow_focus_zoom.S_MAX_I_C;
			}
			else
			{
				follow_focus_zoom.I_C = follow_focus_zoom.V_MAX_I_C;
			}
			follow_focus_zoom.S_DRC = 1 + (follow_focus_zoom.I_C + 1) * follow_focus_zoom.I_C / 10 + follow_focus_zoom.I_C / 5 * 3; //计算减速距离

			if ( follow_focus_zoom.position > Point_z ) //确定方向和减速位置
			{
				follow_focus_zoom.dir = 0;
				CW4_0;
				follow_focus_zoom.p_DRC = Point_z + follow_focus_zoom.S_DRC;
			}
			else if ( follow_focus_zoom.position < Point_z )
			{
				follow_focus_zoom.dir = 1;
				CW4_1;
				follow_focus_zoom.p_DRC = Point_z - follow_focus_zoom.S_DRC;
			}

			////////////////////////////////////////////////////////
			//球机同步
			run_stucture.run_time = follow_focus_zoom.I_C * 10 + (follow_focus_zoom.S - 2 * follow_focus_zoom.S_DRC) * 1000 / (20 * follow_focus_zoom.I_C) / 2; //单位ms(注：时间除以2，频率计算差一倍)
			UE155.run_time = (run_stucture.run_time + 500) / 1000;												//四舍五入转化为秒
			// Check_position();//比较位置，设置运行时间，启动运行;
			TX422_run_time(UE155.run_time); //设置球机运行时间
			///////////////////////////////////////////////////////
			if( run_stucture.run_time <= 100 )
			{
				run_stucture.run_time = 100;
			}
			{	//大疆稳定器同步运行
				if (lora_data_rx.key.syn_flag == 1)
				{ //同步开关
					unsigned char timeTmp = 0;
					timeTmp = (run_stucture.run_time) / 100;
					DJI_SDK_DATA.go_point_time = timeTmp; // 0.1s
					DJI_SDK_DATA.syschronous_movement_state = 0x01;
				}
			}

			// 外置跟焦器运行时间
			if (lora_data_rx.key.syn_flag == 1)
			{ //同步开关
				FollowFocus1.FollowTime = run_stucture.run_time;
				gFollowFocusGoPointCommandFlag = 1;
			}
		}

		///////////////////////////////////////////////////
		if (run_stucture.ON == 0) //不在运行状态
		{
			if (dolly.lead)
			{
				dolly.acc = 1;
				dolly.Run_I_C = 0; //从零开始加速
				dolly.T_inter_T = 1;
				//启动
				SetPWM(200000);
				TIM_Cmd(TIM10, ENABLE);		//change by hwz 20230308
				dolly.ON = 1;
				cs_time[0] = 0;
				if (pan.set) //确定方向和启动
				{
					if (pan.position > Point_x) //确定方向和减速位置
					{
						pan.dir = 0;
						CW2_0;
					}
					else
					{
						pan.dir = 1;
						CW2_1;
					}
					SetPWM2(200000);
					TIM_Cmd(TIM2, ENABLE);
					pan.ON = 1;
					pan.set = 0;
				}
				if (titl.set)
				{
					if (titl.position > Point_y) //确定方向和减速位置
					{
						titl.dir = 0;
						CW3_0;
					}
					else
					{
						titl.dir = 1;
						CW3_1;
					}
					SetPWM3(200000);
					TIM_Cmd(TIM3, ENABLE);
					titl.ON = 1;
					titl.set = 0;
				}
				if (follow_focus_zoom.set)
				{
					if (follow_focus_zoom.position > Point_z) //确定方向和减速位置
					{
						follow_focus_zoom.dir = 0;
						CW4_0;
					}
					else
					{
						follow_focus_zoom.dir = 1;
						CW4_1;
					}
					SetPWM4(200000);
					TIM_Cmd(TIM4, ENABLE);
					follow_focus_zoom.ON = 1;
					follow_focus_zoom.set = 0;
				}
				run_stucture.ON = 1;
			}
			else if (pan.lead)
			{
				pan.dec = 0;
				pan.acc = 1;
				pan.Run_I_C = 0; //从零开始加速
				pan.T_inter_T = 1;
				//启动
				SetPWM2(200000);
				TIM_Cmd(TIM2, ENABLE);
				pan.ON = 1;

				if (dolly.set) //确定方向和启动
				{
					if (dolly.position > Point_d) //确定方向和减速位置
					{
						dolly.dir = 0;
						CW_0;
					}
					else
					{
						dolly.dir = 1;
						CW_1;
					}
					SetPWM(200000);
					TIM_Cmd(TIM10, ENABLE);				//change by hwz 20230308
					dolly.ON = 1;
				}
				if (titl.set)
				{
					if (titl.position > Point_y) //确定方向和减速位置
					{
						titl.dir = 0;
						CW3_0;
					}
					else
					{
						titl.dir = 1;
						CW3_1;
					}
					SetPWM3(200000);
					TIM_Cmd(TIM3, ENABLE);
					titl.ON = 1;
				}
				if (follow_focus_zoom.set)
				{
					if (follow_focus_zoom.position > Point_z) //确定方向和减速位置
					{
						follow_focus_zoom.dir = 0;
						CW4_0;
					}
					else
					{
						follow_focus_zoom.dir = 1;
						CW4_1;
					}
					SetPWM4(200000);
					TIM_Cmd(TIM4, ENABLE);
					follow_focus_zoom.ON = 1;
				}
				run_stucture.ON = 1;
			}
			else if (titl.lead)
			{
				titl.acc = 1;
				titl.dec = 0;
				titl.Run_I_C = 0; //从零开始加速
				titl.T_inter_T = 1;

				SetPWM3(200000);
				TIM_Cmd(TIM3, ENABLE);
				titl.ON = 1;
				if (dolly.set) //确定方向和启动
				{
					if (dolly.position > Point_d) //确定方向和减速位置
					{
						dolly.dir = 0;
						CW_0;
					}
					else
					{
						dolly.dir = 1;
						CW_1;
					}
					SetPWM(200000);
					TIM_Cmd(TIM10, ENABLE);		////change by hwz 20230308
					dolly.ON = 1;
				}
				if (pan.set)
				{
					if (pan.position > Point_x) //确定方向和减速位置
					{
						pan.dir = 0;
						CW2_0;
					}
					else
					{
						pan.dir = 1;
						CW2_1;
					}
					SetPWM2(200000);
					TIM_Cmd(TIM2, ENABLE);
					pan.ON = 1;
				}
				if (follow_focus_zoom.set)
				{
					if (follow_focus_zoom.position > Point_z) //确定方向和减速位置
					{
						follow_focus_zoom.dir = 0;
						CW4_0;
					}
					else
					{
						follow_focus_zoom.dir = 1;
						CW4_1;
					}
					SetPWM4(200000);
					TIM_Cmd(TIM4, ENABLE);
					follow_focus_zoom.ON = 1;
				}
				run_stucture.ON = 1;
			}
			else if (follow_focus_zoom.lead)
			{
				follow_focus_zoom.acc = 1;
				follow_focus_zoom.dec = 0;
				follow_focus_zoom.Run_I_C = 0; //从零开始加速
				follow_focus_zoom.T_inter_T = 1;

				SetPWM4(200000);
				TIM_Cmd(TIM4, ENABLE);
				follow_focus_zoom.ON = 1;
				if (dolly.set) //确定方向和启动
				{
					if (dolly.position > Point_d) //确定方向和减速位置
					{
						dolly.dir = 0;
						CW_0;
					}
					else
					{
						dolly.dir = 1;
						CW_1;
					}
					SetPWM(200000);
					TIM_Cmd(TIM10, ENABLE);			//change by hwz 20230308
					dolly.ON = 1;
				}
				if (pan.set)
				{
					if (pan.position > Point_x) //确定方向和减速位置
					{
						pan.dir = 0;
						CW2_0;
					}
					else
					{
						pan.dir = 1;
						CW2_1;
					}
					SetPWM2(200000);
					TIM_Cmd(TIM2, ENABLE);
					pan.ON = 1;
				}
				if (titl.set)
				{
					if (titl.position > Point_y) //确定方向和减速位置
					{
						titl.dir = 0;
						CW3_0;
					}
					else
					{
						titl.dir = 1;
						CW3_1;
					}
					SetPWM3(200000);
					TIM_Cmd(TIM3, ENABLE);
					titl.ON = 1;
				}
				run_stucture.ON = 1;
			}
			else
			{
				UE155.run_time = (48 - v_pan_max) / 2 + 1; //运行时间
				TX422_run_time(UE155.run_time);			   //设置球机运行时间
				/* Check_position();    //比较位置，设置运行时间，启动运行； */
			}
		}
		else //在运动过程中则停止，重新启动
		{
			/*
			// 自复位电位器控制变焦
			Follow_Focus_Synchronous_Movement_Over();

			// 大疆稳定器同步停止3
			Camera_Stabilizer_Speed_Control(0, 0, 0, 0x80);
			DJI_Camera_Stabilizer_Synchronous_Movement_Over(0);
			DJI_SDK_DATA.follow_focus_syschronous_movement_state = 0; // 跟焦器同步运行标志位


			if( run_stucture.synchronous_run.run_no_stop == 0 )
			{
				Tx422_Buf[1] = 'P';
				Tx422_Buf[2] = '5';
				Tx422_Buf[3] = '0';
				Tx422_Buf[4] = 0x0D;
				UE155.stop_flage = 1;
				DMA_tx5(Tx422_Buf, 5); //云台停止
				if (dolly.lead)
				{
					dolly.acc = 0;
					dolly.dec = 1;
					dolly.I_C = 0;
					run_stucture.stop_and_run = 1; //停止后，启动
				}
				else if (pan.lead)
				{
					pan.acc = 0;
					pan.dec = 1;
					pan.I_C = 0;
					run_stucture.stop_and_run = 1; //停止后，启动
				}
				else if (titl.lead)
				{
					titl.acc = 0;
					titl.dec = 1;
					titl.I_C = 0;
					run_stucture.stop_and_run = 1; //停止后，启动
				}
				else if (tower.lead)
				{
					tower.acc = 0;
					tower.dec = 1;
					tower.I_C = 0;
					run_stucture.stop_and_run = 1; //停止后，启动
				}
			}
			*/
			
			if( run_stucture.synchronous_run.point_switch == 2 )	//不停止运行切换除了主轴外的其他轴运行方向
			{
				run_stucture.synchronous_run.point_switch = 0;
				if (dolly.set) //确定方向和启动
				{
					if (dolly.position > Point_d) //确定方向和减速位置
					{
						dolly.dir = 0;
						CW_0;
					}
					else
					{
						dolly.dir = 1;
						CW_1;
					}
				}
				if (pan.set)
				{
					if (pan.position > Point_x) //确定方向和减速位置
					{
						pan.dir = 0;
						CW2_0;
					}
					else
					{
						pan.dir = 1;
						CW2_1;
					}
					pan.set = 0;
				}
				if (titl.set)
				{
					if (titl.position > Point_y) //确定方向和减速位置
					{
						titl.dir = 0;
						CW3_0;
					}
					else
					{
						titl.dir = 1;
						CW3_1;
					}
					titl.set = 0;
				}
				if (follow_focus_zoom.set)
				{
					if (follow_focus_zoom.position > Point_z) //确定方向和减速位置
					{
						follow_focus_zoom.dir = 0;
						CW4_0;
					}
					else
					{
						follow_focus_zoom.dir = 1;
						CW4_1;
					}
					follow_focus_zoom.set = 0;
				}
			}
		}
	}
}

  void YG_control(void)
{
	//遥控器设置自动运行后run_stucture.run_auto=1，
	if (run_stucture.ON == 0 && run_stucture.run_auto == 0) //自动运行过程（运行到点和自动巡航）屏蔽摇杆run_stucture.ON = 0（没有在运行），run_stucture.run_auto = 0（没有自动运行）
	{
		// 摇杆控制
		if(AutoLimit.auto_set_limit_point_flag==0)	
			YG_dolly_control();
		// 脚踏控制
		JT_dolly_control();
	}

	if (UE155.On_off == 0) //球机不连接时
	{
		if (lora_data_rx.key.syn_flag == 0 || (run_stucture.ON == 0 && run_stucture.run_auto == 0)) //不同步时可以自由控制，自动运行过程（运行到点和自动巡航）屏蔽摇杆，
		{
			YG_pan_control();  //云台左右方向
			#if XT5
			YG_titl_control(); //云台垂直方向
			#endif
			// pan_limit_control();

			YG_tower_control();	   //升降控制
			Tower_limit_control(); //升降限制
			
			#if STEPPER_MOTOR_FOLLOW_FOCUS_ENABLE // 步进电机版跟焦器
			{	//步进电机版外置跟焦器
				if( stepper_motor_control_data.sign.find_point == 0 ){	//未自动校准期间才能摇杆控制
					YG_follow_focus_zoom();	
				}
			}
			#endif
			
			#if DJI_ENABLE
			{	// 大疆稳定器控制
				YG_DJI_Camera_Stabilizer_control();
			}
			#endif
		}
	}

	#if DJI_ENABLE
	{	// 大疆稳定器同步移动
		DJI_Camera_Stabilizer_Synchronous_Movement_Control();	
	}
	#endif
	
}

void Tower_limit_control(void)
{
	// tower.extensionsh=1触碰到最高点的极限开关
	if (KEY_extension == 0 && tower.extension == 0) //伸到最长时
	{
		delay_ms(1);
		if (KEY_extension == 0 && tower.extension == 0)
		{
			TIM_Cmd(TIM5, DISABLE); //停止
			tower.extension = 1;
			tower.yg_on = 0;
			tower.Run_I_C = 0;
			tower.acc = 0;
			tower.dec = 0;
			tower.I_C = 0;
		}
	}
	if ((KEY_extension != 0) && tower.extension) //复位,有抖动
	{
		delay_ms(1);
		if (KEY_extension != 0 && tower.extension)
		{
			delay_ms(1);
			if (KEY_extension != 0 && tower.extension)
			{
				delay_ms(1);
				if (KEY_extension != 0 && tower.extension)
				{
					delay_ms(1);
					if (KEY_extension != 0 && tower.extension)
					{
						tower.extension = 0;
					}
				}
			}
		}
	}
	// tower.compression=1触碰到最低点的极限开关
	if (KEY_compression == 0 && tower.compression == 0) //缩到最短时
	{
		delay_ms(10);
		if (KEY_compression == 0 && tower.compression == 0)
		{
			TIM_Cmd(TIM5, DISABLE); //停止
			tower.compression = 1;
			tower.yg_on = 0;
			tower.Run_I_C = 0;
			tower.acc = 0;
			tower.dec = 0;
			tower.I_C = 0;
		}
	}

	if (KEY_compression != 0 && tower.compression) //复位
	{
		delay_ms(1);
		if (KEY_compression != 0 && tower.compression) //复位
		{
			delay_ms(1);
			if (KEY_compression != 0 && tower.compression) //复位
			{
				delay_ms(1);
				if (KEY_compression != 0 && tower.compression) //复位
				{
					delay_ms(1);
					if (KEY_compression != 0 && tower.compression) //复位
					{
						tower.compression = 0;
					}
				}
			}
		}
	}
}

//修复云台左右旋转启动慢
uint8_t PanLimitFlag = 0;
uint32_t PanLimitPWMVlue = 20000;

void pan_limit_control(void)
{

	if (Right_limit == 0 && pan.R_limit_flag == 0) //伸到最长时
	{
		delay_ms(1);
		if (Right_limit == 0 && pan.R_limit_flag == 0)
		{
			TIM_Cmd(TIM2, DISABLE); //停止
			pan.ON = 0;
			pan.R_limit_flag = 1;
			pan.yg_on = 0;
			pan.Run_I_C = 0;
			pan.acc = 0;
			pan.dec = 0;
			pan.I_C = 0;

			//云台左右旋转启动慢
			PanLimitFlag = 1;
			PanLimitPWMVlue = pan.M_N_MAX;
			pan.dir = 0;
			// lora_data_rx.ad_val.pan=127;
			//
		}
	}
	if ((Right_limit != 0) && pan.R_limit_flag) //复位,有抖动
	{
		delay_ms(1);
		if (Right_limit != 0 && pan.R_limit_flag)
		{
			delay_ms(1);
			//			if(Right_limit!=0&&pan.R_limit_flag)
			//			{
			//				delay_ms(1);
			//				if(Right_limit!=0&&pan.R_limit_flag)
			//				{
			//					delay_ms(1);
			//					if(Right_limit!=0&&pan.R_limit_flag)
			//					{
			pan.R_limit_flag = 0;
			//					}
			//				}
			//			}
		}
	}
	//同样pan.L_limit_flag=1是碰到极限开关，pan.L_limit_flag=0是没有碰到极限开关
	if (Left_Limit == 0 && pan.L_limit_flag == 0) //缩到最短时
	{
		delay_ms(1);
		if (Left_Limit == 0 && pan.L_limit_flag == 0)
		{
			TIM_Cmd(TIM2, DISABLE); //停止
			pan.ON = 0;
			pan.L_limit_flag = 1;
			pan.yg_on = 0;
			pan.Run_I_C = 0;
			pan.acc = 0;
			pan.dec = 0;
			pan.I_C = 0;

			PanLimitFlag = 2;
			PanLimitPWMVlue = pan.M_N_MAX;
			pan.dir = 1;
			// lora_data_rx.ad_val.pan=127;
		}
	}

	if (Left_Limit != 0 && pan.L_limit_flag) //复位
	{
		delay_ms(1);
		if (Left_Limit != 0 && pan.L_limit_flag) //复位
		{
			delay_ms(1);
			//			if(Left_Limit!=0&&pan.L_limit_flag)//复位
			//			{
			//				delay_ms(1);
			//				if(Left_Limit!=0&&pan.L_limit_flag)//复位
			//				{
			//					delay_ms(1);
			//					if(Left_Limit!=0&&pan.L_limit_flag)//复位
			//					{
			pan.L_limit_flag = 0;
			//					}
			//				}
			//			}
		}
	}
}
//虚拟限位点
uint8_t VirtualLimitFlag = 0xFF;
void A_B_point_limit(void)
{
	// A、B点设置
	uint8_t LockLeftOrRight = 0;
	long int Left = 0;
	long int Right = 0;
	if (run_stucture.set_left_flag == 1 && run_stucture.set_right_flag == 1)
	{
		Left = FindMax(dolly.pleft, dolly.pright);
		Right = FindMin(dolly.pleft, dolly.pright);
		LockLeftOrRight = 0x03;
	}
	else if (run_stucture.set_left_flag == 1 && run_stucture.set_right_flag == 0)
	{ //只设定一个点时，车左右都可以运行
	}
	else if (run_stucture.set_left_flag == 0 && run_stucture.set_right_flag == 1)
	{ //只设定一个点时，车左右都可以运行
	}

	if (LockLeftOrRight == 0x03)
	{ //左右点
		if (dolly.position > Left)
		{
			if ((VirtualLimitFlag & 0x01))
			{
				if (dolly.yg_on) //在运行时
				{
					dolly.dec = 1;
					dolly.I_C = 0;
				}
			}
			VirtualLimitFlag = VirtualLimitFlag & 0xFE;
		}
		else
		{
			VirtualLimitFlag = VirtualLimitFlag | 0x01;
		}
		if (dolly.position < Right)
		{
			if (VirtualLimitFlag & 0x02)
			{
				if (dolly.yg_on) //在运行时
				{
					dolly.dec = 1;
					dolly.I_C = 0;
				}
			}
			VirtualLimitFlag = VirtualLimitFlag & 0xFD;
		}
		else
		{
			VirtualLimitFlag = VirtualLimitFlag | 0x02;
		}
	}
	else if (LockLeftOrRight == 0x01)
	{
	}
	else if (LockLeftOrRight == 0x02)
	{
	}
}

//脚踏控制函数
uint8_t JtDirection = 0; //最高位做停止标志,低位0010控制左,0001控制右
void JT_dolly_control(void)
{
	uint8_t dolly_yg = 0;

	//*****脚踏向左**********// //
	if ((JtDirection & 0x02) && (dolly_limit_point.B_stop == 0) )
	{
		dolly_limit_point.A_stop = 0;
		dolly_yg = Left_min;																   //往左最大速度
		dolly.F = 4000000 / (((Left_max - Left_min) * dolly.M_V_MAX) / (Left_max - dolly_yg)); //计算频率
		if (dolly.F > 20)																	   //避免频率小于20时出现负数
		{
			dolly.I_C = (dolly.F - 20) / 20 + 1; //加减速的次数
		}
		else
		{
			dolly.I_C = 1;

			//速度旋钮为零，屏蔽运动
			if (dolly.KnobZeroFlag == 1)
			{
				dolly.dec = 1;
				dolly.I_C = 0;
				return;
			}
		}

		if (dolly.yg_on == 0) //没在运行时
		{
			CW_1; //方向
			dolly.dir = 1;
			dolly.acc = 1;
			dolly.Run_I_C = 0; //从零开始加速
			SetPWM(200000);	   //最低速启动
			TIM_Cmd(TIM10, ENABLE);				//change by hwz 20230308
			dolly.ON = 1;

			//位置改变
			run_stucture.At_PA = 0;
			run_stucture.At_PB = 0;
			run_stucture.At_PC = 0;
			run_stucture.At_PD = 0;
			lora_data_tx.decode.At_PA = 0; //按键显示灯
			lora_data_tx.decode.At_PB = 0;
			lora_data_tx.decode.At_PC = 0;
			lora_data_tx.decode.At_PD = 0;

			// STARTGTIME_ 0323		修复会A、B点与定点冲突
			run_stucture.At_PLEFT = 0;
			run_stucture.At_PRIGHT = 0;
			lora_data_tx.decode.At_PLEFT = 0;
			lora_data_tx.decode.At_PRIGHT = 0;
			// ENDGTIME_ 0323

			dolly.yg_on = 1;
		}
		else
		{
			if (dolly.dir) //同向
			{
				if (dolly.I_C > dolly.Run_I_C) //比较当前速度，从当前速度加速
				{
					dolly.acc = 1;
					dolly.dec = 0;
				}
				else if (dolly.I_C < dolly.Run_I_C) //比较当前速度，从当前速度减速
				{
					dolly.acc = 0;
					dolly.dec = 1;
				}
			}
			else //反向,减速停止
			{
				dolly.dec = 1;
				dolly.I_C = 0;
			}
		}
	}
	//*****脚踏向右**********//
	else if ((JtDirection & 0x01) && (dolly_limit_point.A_stop == 0) )
	{
		dolly_limit_point.B_stop = 0;
		dolly_yg = Right_max;																	  //往右最大速度
		dolly.F = 4000000 / (((Right_max - Right_min) * dolly.M_V_MAX) / (dolly_yg - Right_min)); //计算频率
		if (dolly.F > 20)																		  //避免频率小于20时出现负数
		{
			dolly.I_C = (dolly.F - 20) / 20 + 1; //加减速的次数
		}
		else
		{
			dolly.I_C = 1;
			//速度旋钮为零，屏蔽运动
			if (dolly.KnobZeroFlag == 1)
			{
				dolly.dec = 1;
				dolly.I_C = 0;
				return;
			}
		}
		if (dolly.yg_on == 0) //没在运行时
		{
			CW_0; //方向
			dolly.dir = 0;
			dolly.acc = 1;
			SetPWM(200000); //最低速启动
			TIM_Cmd(TIM10, ENABLE);					//change by hwz 20230308
			dolly.ON = 1;
			//位置改变
			run_stucture.At_PA = 0;
			run_stucture.At_PB = 0;
			run_stucture.At_PC = 0;
			run_stucture.At_PD = 0;
			// STARTGTIME_ 0323		修复会A、B点与定点冲突
			run_stucture.At_PLEFT = 0;
			run_stucture.At_PRIGHT = 0;
			// ENDGTIME_ 0323

			dolly.yg_on = 1; //摇杆运动标志
		}
		else
		{
			if (dolly.dir == 0) //同向
			{
				if (dolly.I_C > dolly.Run_I_C) //比较当前速度，从当前速度加速
				{
					dolly.acc = 1;
					dolly.dec = 0;
				}
				else if (dolly.I_C < dolly.Run_I_C) //比较当前速度，从当前速度减速
				{
					dolly.acc = 0;
					dolly.dec = 1;
				}
			}
			else //反向,减速停止
			{
				dolly.dec = 1;
				dolly.I_C = 0;
			}
		}
	}
	if (((JtDirection & 0x80)) && ((JtDirection & 0x02) == 0) && (JtDirection & 0x01) == 0)
	{
		JtDirection = JtDirection & 0x7F;
		if (dolly.yg_on) //在运行时
		{
			dolly.dec = 1;
			dolly.I_C = 0;
		}
	}
}

// 虚拟边界带减速距离停止
long int VirtualLimitRight = -1;
long int VirtualLimitLeft = -1;
uint8_t VirtualLimitBuffFlag = 0; //带缓冲距离使用
void virtual_boundary_stop(void)
{
	// A、B点设置
	uint8_t LockLeftOrRight = 0;
	if (run_stucture.set_left_flag == 1 && run_stucture.set_right_flag == 1)
	{
		LockLeftOrRight = 0x03;
	}
	else if (run_stucture.set_left_flag == 1 && run_stucture.set_right_flag == 0)
	{ //只设定一个点时，车左右都可以运行
	}
	else if (run_stucture.set_left_flag == 0 && run_stucture.set_right_flag == 1)
	{ //只设定一个点时，车左右都可以运行
	}

	if (LockLeftOrRight == 0x03)
	{
		uint8_t flag = 0;
		uint8_t dirTmp = 0;

		if (lora_data_rx.ad_val.dolly < Left_max)
		{
			dirTmp = 1;
		}
		if (lora_data_rx.ad_val.dolly > Right_min)
		{
			dirTmp = 0;
		}

		if (dolly.position <= VirtualLimitRight)
		{ //超出限制范围，必须停止
			flag = flag | 0x01;
			VirtualLimitFlag = VirtualLimitFlag | 0x01; //锁定右边方向
		}
		if (dolly.position >= VirtualLimitLeft)
		{ //超出限制范围，必须停止
			flag = flag | 0x02;
			VirtualLimitFlag = VirtualLimitFlag | 0x02; //锁定左边方向
		}

		if (!(flag & 0x03))
		{
			//通过方向,计算运行路程
			if (dirTmp == 0) //往右
			{
				dolly.Limit_S = dolly.position - VirtualLimitRight;
				if ((VirtualLimitFlag & 0x02) == 0)
				{ //释放左边方向的控制
					VirtualLimitFlag = VirtualLimitFlag | 0x02;
				}
			}
			if (dirTmp == 1) //往左
			{
				dolly.Limit_S = VirtualLimitLeft - dolly.position;
				if ((VirtualLimitFlag & 0x01) == 0)
				{ //释放右边方向的控制
					VirtualLimitFlag = VirtualLimitFlag | 0x01;
				}
			}
		}

		if (VirtualLimitBuffFlag & 0x01 || VirtualLimitBuffFlag & 0x10)
		{ //等待锁定解除
			flag = 0x04;
		}

		if (flag & 0x01)
		{ //右边超出限制范围，必须停止
			if (dirTmp == 0)
			{ //往右
				VirtualLimitBuffFlag = VirtualLimitBuffFlag & 0xFE;
				dolly.acc = 0;
				dolly.dec = 1;
				dolly.I_C = 0;

				if (dolly.LimitPWMFlag == 0)
				{
					dolly.LimitPWMFlag = 1;
					dolly.LimitPWMVlue = dolly.M_N_MAX;
				}
			}
			if (dirTmp == 1)
			{							 //往左
				Record_data.dolly = 127; //复位摇杆，当摇杆反向时可以更新摇杆操作
			}
		}
		else if (flag & 0x02)
		{ //左边超出限制范围，必须停止
			if (dirTmp == 1)
			{ //往左
				VirtualLimitBuffFlag = VirtualLimitBuffFlag & 0xEF;
				dolly.acc = 0;
				dolly.dec = 1;
				dolly.I_C = 0;

				if (dolly.LimitPWMFlag == 0)
				{
					dolly.LimitPWMFlag = 1;
					dolly.LimitPWMVlue = dolly.M_N_MAX;
				}
			}
			if (dirTmp == 0)
			{							 //往右
				Record_data.dolly = 127; //复位摇杆，当摇杆反向时可以更新摇杆操作
			}
		}
		else if (flag & 0x04)
		{ //标志位清除
		}
		else
		{
			//计算左右的减速点
			dolly.S_MAX_I_C = Check_J_MAX(dolly.Limit_S, dolly.Run_I_C); //路程对应的最大速度（加速的最高次数）
			if (dolly.V_MAX_I_C > dolly.S_MAX_I_C)						 //选择小的最高速度
			{
				dolly.Limit_I_C = dolly.S_MAX_I_C;
			}
			else
			{
				dolly.Limit_I_C = dolly.V_MAX_I_C;
			}

			if (dirTmp == 0) //往右
			{
				//	dir = 0
				dolly.Limit_S_DRC = 1 + (dolly.Limit_I_C + 1) * dolly.Limit_I_C / 9.85 + dolly.Limit_I_C / 5 * 3; //计算减速距离
				dolly.Limit_p_DRC = VirtualLimitRight + dolly.Limit_S_DRC;
				dolly.Limit_go_p = VirtualLimitRight;

				if (dolly.position <= dolly.Limit_p_DRC)
				{ //到达减速距离

					VirtualLimitBuffFlag = VirtualLimitBuffFlag | 0x01;
					VirtualLimitFlag = VirtualLimitFlag & 0xFD;
					dolly.ON = 1;
				}
				else
				{
					VirtualLimitFlag = VirtualLimitFlag | 0x01;
				}
			}
			if (dirTmp == 1) //往左
			{
				//	dir = 1
				dolly.Limit_S_DRC = 1 + (dolly.Limit_I_C + 1) * dolly.Limit_I_C / 9.85 + dolly.Limit_I_C / 5 * 3; //计算减速距离
				dolly.Limit_p_DRC = VirtualLimitLeft - dolly.Limit_S_DRC;
				dolly.Limit_go_p = VirtualLimitLeft;

				if (dolly.position >= dolly.Limit_p_DRC)
				{ //到达减速距离

					VirtualLimitBuffFlag = VirtualLimitBuffFlag | 0x10;
					VirtualLimitFlag = VirtualLimitFlag & 0xFE;
					dolly.ON = 1;
				}
				else
				{
					VirtualLimitFlag = VirtualLimitFlag | 0x02;
				}
			}
		}
	}
	else
	{
		VirtualLimitBuffFlag = VirtualLimitBuffFlag & 0xEE;
	}
}
/////////////////////////////////
//摇杆控制
void YG_dolly_control(void)
{
	u8 dolly_yg;
	u32 delay_time=0;

	if (Check_YG_AD_chuange(Record_data.dolly, lora_data_rx.ad_val.dolly)||dolly_vValue_Recond != dolly.M_V_MAX) //检测是否变化（从静到动，从动到静）都有变化
	{
		Record_data.dolly = lora_data_rx.ad_val.dolly; //记录
		 dolly_vValue_Recond=dolly.M_V_MAX;

		//*****摇杆向左**********//
		if (( lora_data_rx.ad_val.dolly < Left_max) && (dolly_limit_point.B_stop == 0) ) //摇杆向左，且虚拟左边停止边界点未到
		{
			Motor_Set_Direction(1); //电机方向正转
			Stepper_Motor_Start();  //电机开始运行
			
			
			dolly_limit_point.A_stop = 0;				//往左边走，那右边虚拟边界肯定未到
			
			if (lora_data_rx.ad_val.dolly < Left_min) //最小值区域取最小值
			{
				dolly_yg = Left_min;
			}
			else
			{
				dolly_yg = lora_data_rx.ad_val.dolly;
			}
			// Left_min=5,Left_max=120,Right_min=135,Right_max=250;//摇杆节点
			dolly.F = 4000000 / (((Left_max - Left_min) * dolly.M_V_MAX) / (Left_max - dolly_yg)); //计算频率
			if (dolly.F > 20)																	   //避免频率小于20时出现负数
			{
				dolly.I_C = (dolly.F - 20) / 20 + 1; //加减速的次数
			}
			else
			{
				dolly.I_C = 1;
				//速度旋钮为零，屏蔽运动
				if (dolly.KnobZeroFlag == 1)
				{
					dolly.dec = 1;
					dolly.I_C = 0;
					return;
				}
			}

			if (dolly.yg_on == 0) //没在运行时
			{
				CW_1; //方向
				dolly.dir = 1;
				dolly.acc = 1;
				dolly.Run_I_C = 0; //从零开始加速
				SetPWM(200000);	   //最低速启动
				TIM_Cmd(TIM10, ENABLE);				//change by hwz 20230308
				dolly.ON = 1;

				//位置改变
				run_stucture.At_PA = 0;
				run_stucture.At_PB = 0;
				run_stucture.At_PC = 0;
				run_stucture.At_PD = 0;
				lora_data_tx.decode.At_PA = 0; //按键显示灯
				lora_data_tx.decode.At_PB = 0;
				lora_data_tx.decode.At_PC = 0;
				lora_data_tx.decode.At_PD = 0;

				// STARTGTIME_ 0323		修复会A、B点与定点冲突
				run_stucture.At_PLEFT = 0;
				run_stucture.At_PRIGHT = 0;
				lora_data_tx.decode.At_PLEFT = 0;
				lora_data_tx.decode.At_PRIGHT = 0;
				// ENDGTIME_ 0323

				dolly.yg_on = 1;
			}
			else
			{
				if (dolly.dir) //同向
				{
					if (dolly.I_C > dolly.Run_I_C) //比较当前速度，从当前速度加速
					{
						dolly.acc = 1;
						dolly.dec = 0;
					}
					else if (dolly.I_C < dolly.Run_I_C) //比较当前速度，从当前速度减速
					{
						dolly.acc = 0;
						dolly.dec = 1;
					}
				}
				else //反向,减速停止
				{
					dolly.dec = 1;
					dolly.I_C = 0;
				}
			}
		}
		else if(lora_data_rx.ad_val.dolly>Right_min  && (dolly_limit_point.A_stop == 0) )//摇杆向右
		{
			
			Motor_Set_Direction(0); //电机方向反转
			Stepper_Motor_Start();  //电机开始运行
			
			
			dolly_limit_point.B_stop = 0;
			
			if (lora_data_rx.ad_val.dolly > Right_max) //最大值区域
			{
				dolly_yg = Right_max;
			}
			else
			{
				dolly_yg = lora_data_rx.ad_val.dolly;
			}
			dolly.F = 4000000 / (((Right_max - Right_min) * dolly.M_V_MAX) / (dolly_yg - Right_min)); //计算频率
			if (dolly.F > 20)																		  //避免频率小于20时出现负数
			{
				dolly.I_C = (dolly.F - 20) / 20 + 1; //加减速的次数
			}
			else
			{
				dolly.I_C = 1;
				//速度旋钮为零，屏蔽运动
				if (dolly.KnobZeroFlag == 1)
				{
					dolly.dec = 1;
					dolly.I_C = 0;
					return;
				}
			}
			if (dolly.yg_on == 0) //没在运行时
			{
				CW_0; //方向
				dolly.dir = 0;
				dolly.acc = 1;
				SetPWM(200000); //最低速启动
				TIM_Cmd(TIM10, ENABLE);					//change by hwz 20230308
				dolly.ON = 1;
				//位置改变
				run_stucture.At_PA = 0;
				run_stucture.At_PB = 0;
				run_stucture.At_PC = 0;
				run_stucture.At_PD = 0;
				// STARTGTIME_ 0323		修复会A、B点与定点冲突
				run_stucture.At_PLEFT = 0;
				run_stucture.At_PRIGHT = 0;
				// ENDGTIME_ 0323

				dolly.yg_on = 1; //摇杆运动标志
			}
			else
			{
				if (dolly.dir == 0) //同向
				{
					if (dolly.I_C > dolly.Run_I_C) //比较当前速度，从当前速度加速
					{
						dolly.acc = 1;
						dolly.dec = 0;
					}
					else if (dolly.I_C < dolly.Run_I_C) //比较当前速度，从当前速度减速
					{
						dolly.acc = 0;
						dolly.dec = 1;
					}
				}
				else //反向,减速停止
				{
					dolly.dec = 1;
					dolly.I_C = 0;
				}
			}
		}
		else //中间范围
		{
			Stepper_Motor_Stop(); //电机停止运行
			
			if (dolly.yg_on) //在运行时
			{
				dolly.dec = 1;
				dolly.I_C = 0;
			}
		}
	}
}

void YG_tower_control(void)
{
	u8 tower_yg;
	if (Check_YG_AD_chuange(Record_data.tower, lora_data_rx.ad_val.tower)) //检测是否变化
	{
		Record_data.tower = lora_data_rx.ad_val.tower; //记录

		//*****摇杆向左**********//
		if (lora_data_rx.ad_val.tower < Left_max && tower.extension == 0)
		{
			if (lora_data_rx.ad_val.tower < Left_min) //最小值区域取最小值
			{
				tower_yg = Left_min;
			}
			else
			{
				tower_yg = lora_data_rx.ad_val.tower;
			}

			tower.F = 4000000 / (((Left_max - Left_min) * tower.M_V_MAX) / (Left_max - tower_yg)); //计算频率
			if (tower.F > 20)																	   //避免频率小于20时出现负数
			{
				tower.I_C = (tower.F - 20) / 20 + 1; //加减速的次数
			}
			else
			{
				tower.I_C = 1;
			}

			if (tower.yg_on == 0) //触碰到极限开关最低点后tower.yg_on=0停止运行
			{
				CW5_1; //方向
				tower.dir = 1;
				tower.acc = 1;
				tower.Run_I_C = 0; //从零开始加速
				SetPWM5(200000);   //最低速启动
				TIM_Cmd(TIM5, ENABLE);
				tower.ON = 1;
				tower.yg_on = 1;
			}
			else
			{
				if (tower.dir) //同向
				{
					if (tower.I_C > tower.Run_I_C) //比较当前速度，从当前速度加速
					{
						tower.acc = 1;
						tower.dec = 0;
					}
					else if (tower.I_C < tower.Run_I_C) //比较当前速度，从当前速度减速
					{
						tower.acc = 0;
						tower.dec = 1;
					}
				}
				else //反向,减速停止
				{
					tower.dec = 1;
					tower.I_C = 0;
				}
			}
		}
		else if (lora_data_rx.ad_val.tower > Right_min && tower.compression == 0) //摇杆向右
		{
			if (lora_data_rx.ad_val.tower > Right_max) //最大值区域
			{
				tower_yg = Right_max;
			}
			else
			{
				tower_yg = lora_data_rx.ad_val.tower;
			}
			tower.F = 4000000 / (((Right_max - Right_min) * tower.M_V_MAX) / (tower_yg - Right_min)); //计算频率
			if (tower.F > 20)																		  //避免频率小于20时出现负数
			{
				tower.I_C = (tower.F - 20) / 20 + 1; //加减速的次数
			}
			else
			{
				tower.I_C = 1;
			}
			if (tower.yg_on == 0) //触碰到极限开关最高点后tower.yg_on=0停止运行
			{
				CW5_0; //方向
				tower.dir = 0;
				tower.acc = 1;
				SetPWM5(200000); //最低速启动
				TIM_Cmd(TIM5, ENABLE);
				tower.ON = 1;
				tower.yg_on = 1;
			}
			else
			{
				if (tower.dir == 0) //同向
				{
					if (tower.I_C > tower.Run_I_C) //比较当前速度，从当前速度加速
					{
						tower.acc = 1;
						tower.dec = 0;
					}
					else if (tower.I_C < tower.Run_I_C) //比较当前速度，从当前速度减速
					{
						tower.acc = 0;
						tower.dec = 1;
					}
				}
				else //反向,减速停止
				{
					tower.dec = 1;
					tower.I_C = 0;
				}
			}
		}
		else //中间范围
		{
			if (tower.yg_on) //在运行时
			{
				tower.dec = 1;
				tower.I_C = 0;
			}
		}
	}
}

void YG_pan_control(void)
{

	u8 pan_yg;
	if (Check_YG_AD_chuange(Record_data.pan2, lora_data_rx.ad_val.pan)) //检测是否变化
	{
		stop_auto_run_flag =1;
		
		Record_data.pan2 = lora_data_rx.ad_val.pan; //记录
		if (pan.lead || titl.lead)
		{
			run_stucture.ON = 0;
		}
		pan.set = 0;
		pan.lead = 0;
		titl.set = 0;
		titl.lead = 0;

		//*****摇杆向左**********//
		if (lora_data_rx.ad_val.pan < Left_max /*&& pan.L_limit_flag == 0*/ )
		{
			if (lora_data_rx.ad_val.pan < Left_min) //最小值区域取最小值
			{
				pan_yg = Left_min;
			}
			else
			{
				pan_yg = lora_data_rx.ad_val.pan;
			}

			pan.F = 4000000 / (((Left_max - Left_min) * pan.M_V_MAX) / (Left_max - pan_yg)); //计算频率
			if (pan.F > 20)																	 //避免频率小于20时出现负数
			{
				pan.I_C = (pan.F - 20) / 20 + 1; //加减速的次数
			}
			else
			{
				pan.I_C = 1;
				//速度旋钮为零，屏蔽运动
				if (pan.KnobZeroFlag == 1)
				{
					pan.dec = 1;
					pan.I_C = 0;
					return;
				}
			}

			if (pan.yg_on == 0) //就是在碰到右极限开关后pan.yg_on=0停止了，从零开始向左运动
			{
				CW2_1; //方向
				pan.dir = 1;
				pan.dec = 0;
				pan.acc = 1;
				pan.Run_I_C = 0; //从零开始加速
				// STARTGTIME_ 0322	修复云台左右旋转启动慢
				if (PanLimitFlag != 0)
				{
					if (PanLimitPWMVlue < 20000)
					{
						PanLimitPWMVlue = 20000;
						SetPWM2(PanLimitPWMVlue);
					}
					else
						SetPWM2(PanLimitPWMVlue);
					PanLimitFlag = 0;
				}
				else
					SetPWM2(200000); //最低速启动
				// ENDGTIME_ 0322

				TIM_Cmd(TIM2, ENABLE);
				pan.ON = 1;
				pan.yg_on = 1;
			}
			else
			{
				if (pan.dir) //同向
				{
					if (pan.I_C > pan.Run_I_C) //比较当前速度，从当前速度加速
					{
						pan.acc = 1;
						pan.dec = 0;
					}
					else if (pan.I_C < pan.Run_I_C) //比较当前速度，从当前速度减速
					{
						pan.acc = 0;
						pan.dec = 1;
					}
				}
				else //反向,减速停止
				{
					pan.dec = 1;
					pan.acc = 0;
					pan.I_C = 0;
				}
			}
		}
		else if (lora_data_rx.ad_val.pan > Right_min /*&& pan.R_limit_flag == 0*/ ) //摇杆向右
		{
			if (lora_data_rx.ad_val.pan > Right_max) //最大值区域
			{
				pan_yg = Right_max;
			}
			else
			{
				pan_yg = lora_data_rx.ad_val.pan;
			}
			pan.F = 4000000 / (((Right_max - Right_min) * pan.M_V_MAX) / (pan_yg - Right_min)); //计算频率
			if (pan.F > 20)																		//避免频率小于20时出现负数
			{
				pan.I_C = (pan.F - 20) / 20 + 1; //加减速的次数
			}
			else
			{
				pan.I_C = 1;
				//速度旋钮为零，屏蔽运动
				if (pan.KnobZeroFlag == 1)
				{
					pan.dec = 1;
					pan.I_C = 0;
					return;
				}
			}
			if (pan.yg_on == 0) //没在运行时
			{
				CW2_0; //方向
				pan.dir = 0;
				pan.acc = 1;
				pan.dec = 0;
				// STARTGTIME_ 0322	修复云台左右旋转启动慢
				if (PanLimitFlag != 0)
				{
					if (PanLimitPWMVlue < 20000)
					{
						PanLimitPWMVlue = 20000;
						SetPWM2(PanLimitPWMVlue);
					}
					else
						SetPWM2(PanLimitPWMVlue);
					PanLimitFlag = 0;
				}
				else
					SetPWM2(200000); //最低速启动
				// ENDGTIME_ 0322

				TIM_Cmd(TIM2, ENABLE);
				pan.ON = 1;
				pan.yg_on = 1;
			}
			else
			{
				if (pan.dir == 0) //同向
				{
					if (pan.I_C > pan.Run_I_C) //比较当前速度，从当前速度加速
					{
						pan.acc = 1;
						pan.dec = 0;
					}
					else if (pan.I_C < pan.Run_I_C) //比较当前速度，从当前速度减速
					{
						pan.acc = 0;
						pan.dec = 1;
					}
				}
				else //反向,减速停止
				{
					pan.dec = 1;
					pan.acc = 0;
					pan.I_C = 0;
				}
			}
		}
		else //中间范围
		{
			if (pan.yg_on) //在运行时
			{
				pan.acc = 0;
				pan.dec = 1;
				pan.I_C = 0;
			}
		}
	}
}

void YG_titl_control(void)
{
	u8 titl_yg;
	if (Check_YG_AD_chuange(Record_data.titl2, lora_data_rx.ad_val.titl)) //检测是否变化
	{
		Record_data.titl2 = lora_data_rx.ad_val.titl; //记录
		if (pan.lead || titl.lead)
		{
			run_stucture.ON = 0;
		}
		pan.set = 0;
		pan.lead = 0;
		titl.set = 0;
		titl.lead = 0;

		//*************摇杆向左**********//
		if (lora_data_rx.ad_val.titl < Left_max)
		{
			if (lora_data_rx.ad_val.titl < Left_min) //最小值区域取最小值
			{
				titl_yg = Left_min;
			}
			else
			{
				titl_yg = lora_data_rx.ad_val.titl;
			}

			titl.F = 4000000 / (((Left_max - Left_min) * titl.M_V_MAX) / (Left_max - titl_yg)); //计算频率
			if (titl.F > 20)																	//避免频率小于20时出现负数
			{
				titl.I_C = (titl.F - 20) / 20 + 1; //加减速的次数
			}
			else
			{
				titl.I_C = 1;
				//速度旋钮为零，屏蔽运动
				if (titl.KnobZeroFlag == 1)
				{
					titl.dec = 1;
					titl.I_C = 0;
					return;
				}
			}

			if (titl.yg_on == 0) //没在运行时
			{
				CW3_1; //方向
				titl.dir = 1;

				titl.acc = 1;
				titl.dec = 0;
				titl.Run_I_C = 0; //从零开始加速
				SetPWM3(200000);  //最低速启动
				TIM_Cmd(TIM3, ENABLE);
				titl.ON = 1;
				titl.yg_on = 1;
			}
			else
			{
				if (titl.dir) //同向
				{
					if (titl.I_C > titl.Run_I_C) //比较当前速度，从当前速度加速
					{
						titl.acc = 1;
						titl.dec = 0;
					}
					else if (titl.I_C < titl.Run_I_C) //比较当前速度，从当前速度减速
					{
						titl.acc = 0;
						titl.dec = 1;
					}
				}
				else //反向,减速停止
				{
					titl.dec = 1;
					titl.I_C = 0;
				}
			}
		}
		else if (lora_data_rx.ad_val.titl > Right_min) //摇杆向右
		{
			if (lora_data_rx.ad_val.titl > Right_max) //最大值区域
			{
				titl_yg = Right_max;
			}
			else
			{
				titl_yg = lora_data_rx.ad_val.titl;
			}
			titl.F = 4000000 / (((Right_max - Right_min) * titl.M_V_MAX) / (titl_yg - Right_min)); //计算频率
			if (titl.F > 20)																	   //避免频率小于20时出现负数
			{
				titl.I_C = (titl.F - 20) / 20 + 1; //加减速的次数
			}
			else
			{
				titl.I_C = 1;
				//速度旋钮为零，屏蔽运动
				if (titl.KnobZeroFlag == 1)
				{
					titl.dec = 1;
					titl.I_C = 0;
					return;
				}
			}
			if (titl.yg_on == 0) //没在运行时
			{
				CW3_0; //方向
				titl.dir = 0;
				titl.acc = 1;
				titl.dec = 0;
				SetPWM3(200000); //最低速启动
				TIM_Cmd(TIM3, ENABLE);
				titl.ON = 1;
				titl.yg_on = 1;
			}
			else
			{
				if (titl.dir == 0) //同向
				{
					if (titl.I_C > titl.Run_I_C) //比较当前速度，从当前速度加速
					{
						titl.acc = 1;
						titl.dec = 0;
					}
					else if (titl.I_C < titl.Run_I_C) //比较当前速度，从当前速度减速
					{
						titl.acc = 0;
						titl.dec = 1;
					}
				}
				else //反向,减速停止
				{
					titl.acc = 0;
					titl.dec = 1;
					titl.I_C = 0;
				}
			}
		}
		else //中间范围
		{
			if (titl.yg_on) //在运行时
			{
				titl.acc = 0;
				titl.dec = 1;
				titl.I_C = 0;
			}
		}
	}
}

void YG_follow_focus_zoom(void)
{
	unsigned char follow_focus_zoom_yg = 0;
	if (Check_YG_AD_chuange(Record_data.follow_focus.zoom, lora_data_rx.ad_val.zoom)) //检测是否变化
	{
		Record_data.follow_focus.zoom = lora_data_rx.ad_val.zoom; //记录
		if (follow_focus_zoom.lead)
		{
			run_stucture.ON = 0;
		}
		follow_focus_zoom.set = 0;
		follow_focus_zoom.lead = 0;

		//*************摇杆向左**********//
		if (lora_data_rx.ad_val.zoom < Left_max && limit_point_follow_focus_zoom.limit_direction != 1 )
		{
			if (lora_data_rx.ad_val.zoom < Left_min) //最小值区域取最小值
			{
				follow_focus_zoom_yg = Left_min;
			}
			else
			{
				follow_focus_zoom_yg = lora_data_rx.ad_val.zoom;
			}

			follow_focus_zoom.F = 4000000 / (((Left_max - Left_min) * follow_focus_zoom.M_V_MAX) / (Left_max - follow_focus_zoom_yg)); //计算频率
			if (follow_focus_zoom.F > 20)																							   //避免频率小于20时出现负数
			{
				follow_focus_zoom.I_C = (follow_focus_zoom.F - 20) / 20 + 1; //加减速的次数
			}
			else
			{
				follow_focus_zoom.I_C = 1;
				//速度旋钮为零，屏蔽运动
				if (follow_focus_zoom.KnobZeroFlag == 1)
				{
					follow_focus_zoom.dec = 1;
					follow_focus_zoom.I_C = 0;
					return;
				}
			}
			
			if (follow_focus_zoom.yg_on == 0) //没在运行时
			{
				CW4_1; //方向
				follow_focus_zoom.dir = 1;

				follow_focus_zoom.acc = 1;
				follow_focus_zoom.dec = 0;
				follow_focus_zoom.Run_I_C = 0; //从零开始加速
				if( limit_point_follow_focus_zoom.limit_direction != 0){
					SetPWM4(limit_point_follow_focus_zoom.M_N_MAX);	//从限位停止速度启动
				}
				else{
					SetPWM4(200000);	//最低速启动
				}
				TIM_Cmd(TIM4, ENABLE);
				follow_focus_zoom.ON = 1;
				follow_focus_zoom.yg_on = 1;
				
				limit_point_follow_focus_zoom.limit_direction = 0;
			}
			else
			{
				if (follow_focus_zoom.dir) //同向
				{
					if (follow_focus_zoom.I_C > follow_focus_zoom.Run_I_C) //比较当前速度，从当前速度加速
					{
						follow_focus_zoom.acc = 1;
						follow_focus_zoom.dec = 0;
					}
					else if (follow_focus_zoom.I_C < follow_focus_zoom.Run_I_C) //比较当前速度，从当前速度减速
					{
						follow_focus_zoom.acc = 0;
						follow_focus_zoom.dec = 1;
					}
				}
				else //反向,减速停止
				{
					follow_focus_zoom.dec = 1;
					follow_focus_zoom.I_C = 0;
				}
			}
		}
		else if (lora_data_rx.ad_val.zoom > Right_min && limit_point_follow_focus_zoom.limit_direction != 2 ) //摇杆向右
		{
			if (lora_data_rx.ad_val.zoom > Right_max) //最大值区域
			{
				follow_focus_zoom_yg = Right_max;
			}
			else
			{
				follow_focus_zoom_yg = lora_data_rx.ad_val.zoom;
			}
			follow_focus_zoom.F = 4000000 / (((Right_max - Right_min) * follow_focus_zoom.M_V_MAX) / (follow_focus_zoom_yg - Right_min)); //计算频率
			if (follow_focus_zoom.F > 20)																								  //避免频率小于20时出现负数
			{
				follow_focus_zoom.I_C = (follow_focus_zoom.F - 20) / 20 + 1; //加减速的次数
			}
			else
			{
				follow_focus_zoom.I_C = 1;
				//速度旋钮为零，屏蔽运动
				if (follow_focus_zoom.KnobZeroFlag == 1)
				{
					follow_focus_zoom.dec = 1;
					follow_focus_zoom.I_C = 0;
					return;
				}
			}
			if (follow_focus_zoom.yg_on == 0) //没在运行时
			{
				CW4_0; //方向
				follow_focus_zoom.dir = 0;
				follow_focus_zoom.acc = 1;
				follow_focus_zoom.dec = 0;
				if( limit_point_follow_focus_zoom.limit_direction != 0){
					SetPWM4(limit_point_follow_focus_zoom.M_N_MAX);	//从限位停止速度启动
				}
				else{
					SetPWM4(200000);	//最低速启动
				}
				TIM_Cmd(TIM4, ENABLE);
				follow_focus_zoom.ON = 1;
				follow_focus_zoom.yg_on = 1;
				
				limit_point_follow_focus_zoom.limit_direction = 0;
			}
			else
			{
				if (follow_focus_zoom.dir == 0) //同向
				{
					if (follow_focus_zoom.I_C > follow_focus_zoom.Run_I_C) //比较当前速度，从当前速度加速
					{
						follow_focus_zoom.acc = 1;
						follow_focus_zoom.dec = 0;
					}
					else if (follow_focus_zoom.I_C < follow_focus_zoom.Run_I_C) //比较当前速度，从当前速度减速
					{
						follow_focus_zoom.acc = 0;
						follow_focus_zoom.dec = 1;
					}
				}
				else //反向,减速停止
				{
					follow_focus_zoom.acc = 0;
					follow_focus_zoom.dec = 1;
					follow_focus_zoom.I_C = 0;
				}
			}
		}
		else //中间范围
		{
			if (follow_focus_zoom.yg_on) //在运行时
			{
				follow_focus_zoom.acc = 0;
				follow_focus_zoom.dec = 1;
				follow_focus_zoom.I_C = 0;
			}
		}
	}
}

//限速处理
void MAX_V_calculation(void)
{
	dolly.RX_V = (lora_data_rx.ad_val.v_dolly_h << 8) | lora_data_rx.ad_val.v_dolly_L;
	//速度旋钮为零，屏蔽运动
	if (dolly.RX_V < 10)
	{
		dolly.KnobZeroFlag = 1;				//停止运动
	}
	else
	{
		dolly.KnobZeroFlag = 0;
	}
	if (Check_v_AD_chuange_1(dolly.RX_V, Record_data.v_dolly))		//摇杆变化幅度，电位变化精度为10
	{
		Record_data.v_dolly = dolly.RX_V; //把最新的速度记录下来
		if (dolly.RX_V == 0)	//如果AD值为0
		{
			dolly.M_V_MAX = 4095 * dolly.M_max; //计算小车的最大速度,AD值最小，速度最大
		}
		else // AD值不为0
		{
			dolly.M_V_MAX = 4095 * dolly.M_max / dolly.RX_V; // AD值越大，速度也小
		}
		if (4000000 / dolly.M_V_MAX > 20)
		{
			dolly.V_MAX_I_C = (4000000 / dolly.M_V_MAX - 20) / 20 + 1; //限速对应的最大速度
		}
		else
		{
			dolly.V_MAX_I_C = 1;
		}
		
		// 虚拟边界,限位区
		if (run_stucture.set_left_flag == 1 && run_stucture.set_right_flag == 1)
		{
			limit_speed_distance_handle();
		}
	}

	tower.RX_V = lora_data_rx.ad_val.v_tower;
	if (Check_v_AD_chuange_2(tower.RX_V, Record_data.v_tower))
	{
		Record_data.v_tower = tower.RX_V;
		if (tower.RX_V == 0)
		{
			tower.M_V_MAX = 255 * tower.M_max; //最大重装载值;
		}
		else
		{
			tower.M_V_MAX = 255 * tower.M_max / tower.RX_V;
		}

		if (4000000 / tower.M_V_MAX > 20)
		{
			tower.V_MAX_I_C = (4000000 / tower.M_V_MAX - 20) / 20 + 1; //限速对应的最大速度
		}
		else
		{
			tower.V_MAX_I_C = 1;
		}
	}

	//********T2云台使用***********//
	pan.RX_V = lora_data_rx.ad_val.v_pan;
	//速度旋钮为零，屏蔽运动
	if (pan.RX_V < 1)
	{
		pan.KnobZeroFlag = 1;
	}
	else
	{
		pan.KnobZeroFlag = 0;
	}
	if (Check_v_AD_chuange_2(pan.RX_V, Record_data.v_pan2))
	{
		Record_data.v_pan2 = pan.RX_V;
		if (pan.RX_V == 0)
		{
			pan.M_V_MAX = 255 * pan.M_max;
		}
		else
		{
			pan.M_V_MAX = 255 * pan.M_max / pan.RX_V;
		}

		if (4000000 / pan.M_V_MAX > 20)
		{
			pan.V_MAX_I_C = (4000000 / pan.M_V_MAX - 20) / 20 + 1; //限速对应的最大速度
		}
		else
		{
			pan.V_MAX_I_C = 1;
		}
	}

	titl.RX_V = lora_data_rx.ad_val.v_titl;
	//速度旋钮为零，屏蔽运动
	if (titl.RX_V < 1)
	{
		titl.KnobZeroFlag = 1;
	}
	else
	{
		titl.KnobZeroFlag = 0;
	}
	if (Check_v_AD_chuange_2(titl.RX_V, Record_data.v_titl2))
	{
		Record_data.v_titl2 = titl.RX_V;
		if (titl.RX_V == 0)
		{
			titl.M_V_MAX = 255 * titl.M_max;
		}
		else
		{
			titl.M_V_MAX = 255 * titl.M_max / titl.RX_V;
		}

		if (4000000 / titl.M_V_MAX > 20)
		{
			titl.V_MAX_I_C = (4000000 / titl.M_V_MAX - 20) / 20 + 1; //限速对应的最大速度
		}
		else
		{
			titl.V_MAX_I_C = 1;
		}
	}

	roll.RX_V = lora_data_rx.ad_val.v_roll;
	//速度旋钮为零，屏蔽运动
	if (roll.RX_V < 1)
	{
		roll.KnobZeroFlag = 1;
	}
	else
	{
		roll.KnobZeroFlag = 0;
	}
	if (Check_v_AD_chuange_2(roll.RX_V, Record_data.v_roll))
	{
		Record_data.v_roll = roll.RX_V;
		if (roll.RX_V == 0)
		{
			roll.M_V_MAX = 255 * roll.M_max;
		}
		else
		{
			roll.M_V_MAX = 255 * roll.M_max / roll.RX_V;
		}

		if (4000000 / roll.M_V_MAX > 20)
		{
			roll.V_MAX_I_C = (4000000 / roll.M_V_MAX - 20) / 20 + 1; //限速对应的最大速度
		}
		else
		{
			roll.V_MAX_I_C = 1;
		}
	}

	//外置跟焦器
	follow_focus_zoom.RX_V = lora_data_rx.ad_val.v_zoom;
	//速度旋钮为零，屏蔽运动
	if (follow_focus_zoom.RX_V < 1)
	{
		follow_focus_zoom.KnobZeroFlag = 1;
	}
	else
	{
		follow_focus_zoom.KnobZeroFlag = 0;
	}
	if (Check_v_AD_chuange_2(follow_focus_zoom.RX_V, Record_data.follow_focus.v_zoom))
	{
		Record_data.follow_focus.v_zoom = follow_focus_zoom.RX_V;
		if (follow_focus_zoom.RX_V == 0)
		{
			follow_focus_zoom.M_V_MAX = 255 * follow_focus_zoom.M_max;
		}
		else
		{
			follow_focus_zoom.M_V_MAX = 255 * follow_focus_zoom.M_max / follow_focus_zoom.RX_V;
		}

		if (4000000 / follow_focus_zoom.M_V_MAX > 20)
		{
			follow_focus_zoom.V_MAX_I_C = (4000000 / follow_focus_zoom.M_V_MAX - 20) / 20 + 1; //限速对应的最大速度
		}
		else
		{
			follow_focus_zoom.V_MAX_I_C = 1;
		}
	}
}

u8 Check_v_AD_chuange_1(u16 data, u16 Record_data)
{
	if (data > Record_data)
	{
		if (data - Record_data > 10)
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
		if (Record_data - data > 10)
		{
			return 1;
		}
		else
		{
			return 0;
		}
	}
}

u8 Check_v_AD_chuange_2(u8 data, u8 Record_data)
{
	if (data > Record_data)
	{
		if (data - Record_data > 1)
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
		if (Record_data - data > 1)
		{
			return 1;
		}
		else
		{
			return 0;
		}
	}
}

void Detection_position(void)
{
	if (Rx422_Buf[0] == 'q' && Rx422_Buf[1] == '0' && Rx422_Buf[3] == 0x0D)
	{
		if (Rx422_Buf[2] == '1')
		{
			UE155.ON_position_flge = 1;
			if (((dolly.set && dolly.position == dolly.p1) || dolly.set == 0) && ((pan.set && pan.position == pan.p1) || pan.set == 0) && ((titl.set && titl.position == titl.p1) || titl.set == 0) && ((tower.set && tower.position == tower.p1) || (tower.set == 0)))
			{
				run_stucture.At_PA = 1;
				run_stucture.At_PB = 0;
				run_stucture.At_PC = 0;
				run_stucture.At_PD = 0;
				run_stucture.ON = 0;
				run_stucture.go_p1_flag = run_stucture.go_p2_flag = run_stucture.go_p3_flag = run_stucture.go_p4_flag = 0;
				run_stucture.auto_start_flag = 1; //定时器计数，延时后继续自动运行
				run_stucture.i_auto_start = 0;
			}
		}
		else if (Rx422_Buf[2] == '2')
		{
			UE155.ON_position_flge = 2;
			if (((dolly.set && dolly.position == dolly.p1) || dolly.set == 0) && ((pan.set && pan.position == pan.p1) || pan.set == 0) && ((titl.set && titl.position == titl.p1) || titl.set == 0) && ((tower.set && tower.position == tower.p1) || (tower.set == 0)))
			{
				run_stucture.At_PA = 0;
				run_stucture.At_PB = 1;
				run_stucture.At_PC = 0;
				run_stucture.At_PD = 0;
				run_stucture.ON = 0;
				run_stucture.go_p1_flag = run_stucture.go_p2_flag = run_stucture.go_p3_flag = run_stucture.go_p4_flag = 0;
				run_stucture.auto_start_flag = 1; //定时器计数，延时后继续自动运行
				run_stucture.i_auto_start = 0;
			}
		}
		else if (Rx422_Buf[2] == '3')
		{
			UE155.ON_position_flge = 3;
			if (((dolly.set && dolly.position == dolly.p1) || dolly.set == 0) && ((pan.set && pan.position == pan.p1) || pan.set == 0) && ((titl.set && titl.position == titl.p1) || titl.set == 0) && ((tower.set && tower.position == tower.p1) || (tower.set == 0)))
			{
				run_stucture.At_PA = 0;
				run_stucture.At_PB = 0;
				run_stucture.At_PC = 1;
				run_stucture.At_PD = 0;
				run_stucture.ON = 0;
				run_stucture.go_p1_flag = run_stucture.go_p2_flag = run_stucture.go_p3_flag = run_stucture.go_p4_flag = 0;
				run_stucture.auto_start_flag = 1; //定时器计数，延时后继续自动运行
				run_stucture.i_auto_start = 0;
			}
		}
		else if (Rx422_Buf[2] == '4')
		{
			UE155.ON_position_flge = 4;
			if (((dolly.set && dolly.position == dolly.p1) || dolly.set == 0) && ((pan.set && pan.position == pan.p1) || pan.set == 0) && ((titl.set && titl.position == titl.p1) || titl.set == 0) && ((tower.set && tower.position == tower.p1) || (tower.set == 0)))
			{
				run_stucture.At_PA = 0;
				run_stucture.At_PB = 0;
				run_stucture.At_PC = 0;
				run_stucture.At_PD = 1;
				run_stucture.ON = 0;
				run_stucture.go_p1_flag = run_stucture.go_p2_flag = run_stucture.go_p3_flag = run_stucture.go_p4_flag = 0;
				run_stucture.auto_start_flag = 1; //定时器计数，延时后继续自动运行
				run_stucture.i_auto_start = 0;
			}
		}
	}
}

void to_and_fro_movement(void)
{
	if (run_stucture.run_auto)
	{
		if (run_stucture.At_PA) //运行到A点后，运行到下一个点
		{
			run_stucture.run_reverse = 0;
			if (run_stucture.set_p2_flag)
			{
				run_stucture.go_p1_flag = 0; //运行到1点的标志
				run_stucture.go_p2_flag = 1; //运行到1点的标志
				run_stucture.go_p3_flag = 0; //运行到1点的标志
				run_stucture.go_p4_flag = 0; //运行到1点的标志

				lora_data_tx.decode.At_PA = 0; //按键显示灯
				lora_data_tx.decode.At_PB = 1; //按键显示灯
				lora_data_tx.decode.At_PC = 0; //按键显示灯
				lora_data_tx.decode.At_PD = 0; //按键显示灯

				Go_Point(dolly.p2, pan.p2, titl.p2, tower.p2); // no
			}
			else if (run_stucture.set_p3_flag)
			{
				run_stucture.go_p1_flag = 0; //运行到1点的标志
				run_stucture.go_p2_flag = 0; //运行到1点的标志
				run_stucture.go_p3_flag = 1; //运行到1点的标志
				run_stucture.go_p4_flag = 0; //运行到1点的标志

				lora_data_tx.decode.At_PA = 0; //按键显示灯
				lora_data_tx.decode.At_PB = 0; //按键显示灯
				lora_data_tx.decode.At_PC = 1; //按键显示灯
				lora_data_tx.decode.At_PD = 0; //按键显示灯

				Go_Point(dolly.p3, pan.p3, titl.p3, tower.p3); // no
			}
			else if (run_stucture.set_p4_flag)
			{
				run_stucture.go_p1_flag = 0; //运行到1点的标志
				run_stucture.go_p2_flag = 0; //运行到1点的标志
				run_stucture.go_p3_flag = 0; //运行到1点的标志
				run_stucture.go_p4_flag = 1; //运行到1点的标志

				lora_data_tx.decode.At_PA = 0; //按键显示灯
				lora_data_tx.decode.At_PB = 0; //按键显示灯
				lora_data_tx.decode.At_PC = 0; //按键显示灯
				lora_data_tx.decode.At_PD = 1; //按键显示灯

				Go_Point(dolly.p4, pan.p4, titl.p4, tower.p4); // no
			}
			else //只设一个关键帧则退出自动运行
			{
				run_stucture.run_reverse = 0;
				run_stucture.run_auto = 0;
				lora_data_tx.decode.is_on_running = 0;
			}
		}
		else if (run_stucture.At_PB) //运行到A点后，运行到下一个点
		{
			if (run_stucture.run_reverse == 0) //正向走
			{
				if (run_stucture.set_p3_flag)
				{
					// STARTGTIME_ 0324
					run_stucture.run_reverse = 0;
					// ENDGTIME_ 0324
					run_stucture.go_p1_flag = 0;				   //运行到1点的标志
					run_stucture.go_p2_flag = 0;				   //运行到1点的标志
					run_stucture.go_p3_flag = 1;				   //运行到1点的标志
					run_stucture.go_p4_flag = 0;				   //运行到1点的标志
					lora_data_tx.decode.At_PA = 0;				   //按键显示灯
					lora_data_tx.decode.At_PB = 0;				   //按键显示灯
					lora_data_tx.decode.At_PC = 1;				   //按键显示灯
					lora_data_tx.decode.At_PD = 0;				   //按键显示灯
					Go_Point(dolly.p3, pan.p3, titl.p3, tower.p3); // no
				}
				else if (run_stucture.set_p4_flag)
				{
					// STARTGTIME_ 0324
					run_stucture.run_reverse = 0;
					// ENDGTIME_ 0324
					run_stucture.go_p1_flag = 0;				   //运行到1点的标志
					run_stucture.go_p2_flag = 0;				   //运行到1点的标志
					run_stucture.go_p3_flag = 0;				   //运行到1点的标志
					run_stucture.go_p4_flag = 1;				   //运行到1点的标志
					lora_data_tx.decode.At_PA = 0;				   //按键显示灯
					lora_data_tx.decode.At_PB = 0;				   //按键显示灯
					lora_data_tx.decode.At_PC = 0;				   //按键显示灯
					lora_data_tx.decode.At_PD = 1;				   //按键显示灯
					Go_Point(dolly.p4, pan.p4, titl.p4, tower.p4); // no
				}
				else if (run_stucture.set_p1_flag)
				{
					// STARTGTIME_ 0324
					run_stucture.run_reverse = 1;
					// ENDGTIME_ 0324
					run_stucture.go_p1_flag = 1;				   //运行到1点的标志
					run_stucture.go_p2_flag = 0;				   //运行到1点的标志
					run_stucture.go_p3_flag = 0;				   //运行到1点的标志
					run_stucture.go_p4_flag = 0;				   //运行到1点的标志
					lora_data_tx.decode.At_PA = 1;				   //按键显示灯
					lora_data_tx.decode.At_PB = 0;				   //按键显示灯
					lora_data_tx.decode.At_PC = 0;				   //按键显示灯
					lora_data_tx.decode.At_PD = 0;				   //按键显示灯
					Go_Point(dolly.p1, pan.p1, titl.p1, tower.p1); // no
				}
				else //只设一个关键帧则退出自动运行
				{
					run_stucture.run_reverse = 0;
					run_stucture.run_auto = 0;
					lora_data_tx.decode.is_on_running = 0;
				}
			}
			else //逆向走
			{
				if (run_stucture.set_p1_flag)
				{
					// STARTGTIME_ 0324
					run_stucture.run_reverse = 1;
					// ENDGTIME_ 0324
					run_stucture.go_p1_flag = 1;				   //运行到1点的标志
					run_stucture.go_p2_flag = 0;				   //运行到1点的标志
					run_stucture.go_p3_flag = 0;				   //运行到1点的标志
					run_stucture.go_p4_flag = 0;				   //运行到1点的标志
					lora_data_tx.decode.At_PA = 1;				   //按键显示灯
					lora_data_tx.decode.At_PB = 0;				   //按键显示灯
					lora_data_tx.decode.At_PC = 0;				   //按键显示灯
					lora_data_tx.decode.At_PD = 0;				   //按键显示灯
					Go_Point(dolly.p1, pan.p1, titl.p1, tower.p1); // no
				}
				else if (run_stucture.set_p3_flag)
				{
					run_stucture.run_reverse = 0; // 2点为最低，正向走

					run_stucture.go_p1_flag = 0;				   //运行到1点的标志
					run_stucture.go_p2_flag = 0;				   //运行到1点的标志
					run_stucture.go_p3_flag = 1;				   //运行到1点的标志
					run_stucture.go_p4_flag = 0;				   //运行到1点的标志
					lora_data_tx.decode.At_PA = 0;				   //按键显示灯
					lora_data_tx.decode.At_PB = 0;				   //按键显示灯
					lora_data_tx.decode.At_PC = 1;				   //按键显示灯
					lora_data_tx.decode.At_PD = 0;				   //按键显示灯
					Go_Point(dolly.p3, pan.p3, titl.p3, tower.p3); // no
				}
				else if (run_stucture.set_p4_flag)
				{
					// STARTGTIME_ 0324
					run_stucture.run_reverse = 0;
					// ENDGTIME_ 0324
					run_stucture.go_p1_flag = 0;				   //运行到1点的标志
					run_stucture.go_p2_flag = 0;				   //运行到1点的标志
					run_stucture.go_p3_flag = 0;				   //运行到1点的标志
					run_stucture.go_p4_flag = 1;				   //运行到1点的标志
					lora_data_tx.decode.At_PA = 0;				   //按键显示灯
					lora_data_tx.decode.At_PB = 0;				   //按键显示灯
					lora_data_tx.decode.At_PC = 0;				   //按键显示灯
					lora_data_tx.decode.At_PD = 1;				   //按键显示灯
					Go_Point(dolly.p4, pan.p4, titl.p4, tower.p4); // no
				}
				else //只设一个关键帧则退出自动运行
				{
					run_stucture.run_reverse = 0;
					run_stucture.run_auto = 0;
					lora_data_tx.decode.is_on_running = 0;
				}
			}
		}
		else if (run_stucture.At_PC) //运行到A点后，运行到下一个点
		{
			if (run_stucture.run_reverse == 0) //正向走
			{
				if (run_stucture.set_p4_flag)
				{
					// STARTGTIME_ 0324
					run_stucture.run_reverse = 0;
					// ENDGTIME_ 0324
					run_stucture.go_p1_flag = 0;				   //运行到1点的标志
					run_stucture.go_p2_flag = 0;				   //运行到1点的标志
					run_stucture.go_p3_flag = 0;				   //运行到1点的标志
					run_stucture.go_p4_flag = 1;				   //运行到1点的标志
					lora_data_tx.decode.At_PA = 0;				   //按键显示灯
					lora_data_tx.decode.At_PB = 0;				   //按键显示灯
					lora_data_tx.decode.At_PC = 0;				   //按键显示灯
					lora_data_tx.decode.At_PD = 1;				   //按键显示灯
					Go_Point(dolly.p4, pan.p4, titl.p4, tower.p4); // no
				}
				else if (run_stucture.set_p2_flag)
				{
					run_stucture.run_reverse = 1; // 3最高，反向

					run_stucture.go_p1_flag = 0;				   //运行到1点的标志
					run_stucture.go_p2_flag = 1;				   //运行到1点的标志
					run_stucture.go_p3_flag = 0;				   //运行到1点的标志
					run_stucture.go_p4_flag = 0;				   //运行到1点的标志
					lora_data_tx.decode.At_PA = 0;				   //按键显示灯
					lora_data_tx.decode.At_PB = 1;				   //按键显示灯
					lora_data_tx.decode.At_PC = 0;				   //按键显示灯
					lora_data_tx.decode.At_PD = 0;				   //按键显示灯
					Go_Point(dolly.p2, pan.p2, titl.p2, tower.p2); // no
				}
				else if (run_stucture.set_p1_flag)
				{
					// STARTGTIME_ 0324
					run_stucture.run_reverse = 1;
					// ENDGTIME_ 0324
					run_stucture.go_p1_flag = 1;				   //运行到1点的标志
					run_stucture.go_p2_flag = 0;				   //运行到1点的标志
					run_stucture.go_p3_flag = 0;				   //运行到1点的标志
					run_stucture.go_p4_flag = 0;				   //运行到1点的标志
					lora_data_tx.decode.At_PA = 1;				   //按键显示灯
					lora_data_tx.decode.At_PB = 0;				   //按键显示灯
					lora_data_tx.decode.At_PC = 0;				   //按键显示灯
					lora_data_tx.decode.At_PD = 0;				   //按键显示灯
					Go_Point(dolly.p1, pan.p1, titl.p1, tower.p1); // no
				}
				else //只设一个关键帧则退出自动运行
				{
					run_stucture.run_reverse = 0;
					run_stucture.run_auto = 0;
					lora_data_tx.decode.is_on_running = 0;
				}
			}
			else
			{
				if (run_stucture.set_p2_flag)
				{
					// STARTGTIME_ 0324
					run_stucture.run_reverse = 1;
					// ENDGTIME_ 0324
					run_stucture.go_p1_flag = 0;				   //运行到1点的标志
					run_stucture.go_p2_flag = 1;				   //运行到1点的标志
					run_stucture.go_p3_flag = 0;				   //运行到1点的标志
					run_stucture.go_p4_flag = 0;				   //运行到1点的标志
					lora_data_tx.decode.At_PA = 0;				   //按键显示灯
					lora_data_tx.decode.At_PB = 1;				   //按键显示灯
					lora_data_tx.decode.At_PC = 0;				   //按键显示灯
					lora_data_tx.decode.At_PD = 0;				   //按键显示灯
					Go_Point(dolly.p2, pan.p2, titl.p2, tower.p2); // no
				}
				else if (run_stucture.set_p1_flag)
				{
					// STARTGTIME_ 0324
					run_stucture.run_reverse = 1;
					// ENDGTIME_ 0324
					run_stucture.go_p1_flag = 1;				   //运行到1点的标志
					run_stucture.go_p2_flag = 0;				   //运行到1点的标志
					run_stucture.go_p3_flag = 0;				   //运行到1点的标志
					run_stucture.go_p4_flag = 0;				   //运行到1点的标志
					lora_data_tx.decode.At_PA = 1;				   //按键显示灯
					lora_data_tx.decode.At_PB = 0;				   //按键显示灯
					lora_data_tx.decode.At_PC = 0;				   //按键显示灯
					lora_data_tx.decode.At_PD = 0;				   //按键显示灯
					Go_Point(dolly.p1, pan.p1, titl.p1, tower.p1); // no
				}
				else if (run_stucture.set_p4_flag)
				{
					// STARTGTIME_ 0324
					run_stucture.run_reverse = 0;
					// ENDGTIME_ 0324
					run_stucture.go_p1_flag = 0;   //运行到1点的标志
					run_stucture.go_p2_flag = 0;   //运行到1点的标志
					run_stucture.go_p3_flag = 0;   //运行到1点的标志
					run_stucture.go_p4_flag = 1;   //运行到1点的标志
					lora_data_tx.decode.At_PA = 0; //按键显示灯
					lora_data_tx.decode.At_PB = 0; //按键显示灯
					lora_data_tx.decode.At_PC = 0; //按键显示灯
					lora_data_tx.decode.At_PD = 1; //按键显示灯
				 Go_Point(dolly.p4,pan.p4,titl.p4,tower.p4);		//no
				}
				else //只设一个关键帧则退出自动运行
				{
					run_stucture.run_reverse = 0;
					run_stucture.run_auto = 0;
					lora_data_tx.decode.is_on_running = 0;
				}
			}
		}
		else if (run_stucture.At_PD) //运行到A点后，运行到下一个点
		{
			// STARTGTIME_ 0324
			run_stucture.run_reverse = 1;
			// ENDGTIME_ 0324
			if (run_stucture.set_p3_flag)
			{
				//				run_stucture.run_reverse=1;
				run_stucture.go_p1_flag = 0;				   //运行到1点的标志
				run_stucture.go_p2_flag = 0;				   //运行到1点的标志
				run_stucture.go_p3_flag = 1;				   //运行到1点的标志
				run_stucture.go_p4_flag = 0;				   //运行到1点的标志
				lora_data_tx.decode.At_PA = 0;				   //按键显示灯
				lora_data_tx.decode.At_PB = 0;				   //按键显示灯
				lora_data_tx.decode.At_PC = 1;				   //按键显示灯
				lora_data_tx.decode.At_PD = 0;				   //按键显示灯
				Go_Point(dolly.p3, pan.p3, titl.p3, tower.p3); // no
			}
			else if (run_stucture.set_p2_flag)
			{
				//				run_stucture.run_reverse=1;
				run_stucture.go_p1_flag = 0;				   //运行到1点的标志
				run_stucture.go_p2_flag = 1;				   //运行到1点的标志
				run_stucture.go_p3_flag = 0;				   //运行到1点的标志
				run_stucture.go_p4_flag = 0;				   //运行到1点的标志
				lora_data_tx.decode.At_PA = 0;				   //按键显示灯
				lora_data_tx.decode.At_PB = 1;				   //按键显示灯
				lora_data_tx.decode.At_PC = 0;				   //按键显示灯
				lora_data_tx.decode.At_PD = 0;				   //按键显示灯
				Go_Point(dolly.p2, pan.p2, titl.p2, tower.p2); // no
			}
			else if (run_stucture.set_p1_flag)
			{
				run_stucture.go_p1_flag = 1;				   //运行到1点的标志
				run_stucture.go_p2_flag = 0;				   //运行到1点的标志
				run_stucture.go_p3_flag = 0;				   //运行到1点的标志
				run_stucture.go_p4_flag = 0;				   //运行到1点的标志
				lora_data_tx.decode.At_PA = 1;				   //按键显示灯
				lora_data_tx.decode.At_PB = 0;				   //按键显示灯
				lora_data_tx.decode.At_PC = 0;				   //按键显示灯
				lora_data_tx.decode.At_PD = 0;				   //按键显示灯
				Go_Point(dolly.p1, pan.p1, titl.p1, tower.p1); // no
			}
			else //只设一个关键帧则退出自动运行
			{
				run_stucture.run_reverse = 0;
				run_stucture.run_auto = 0;
				lora_data_tx.decode.is_on_running = 0;
			}
		}
	}
}

/*
dolly.dir  方向
dolly.acc	 加速运动标志
dec					减速运动标志
set					1234点自动运行
I_C					目标速度
Run_I_C			当前速度
ON					是否运行
F						频率
*/

///////////////////////////////////////////////////////////////////
struct Motor_point_switch_struct point_switch_struct;
void point_switch_command(void)
{
	if (point_switch_struct.point_position_same == 1) //自动运行两点所有轴位置全都相同,切换点
	{
		point_switch_struct.point_position_same = 0;
		point_switch_struct.state = 1;
		point_switch_struct.tick = 0;
	}

	if (point_switch_struct.state == 1) //计算外置跟焦器(伺服电机版)同步时间
	{
		//		{
		//			point_switch_struct.zoom_time = (unsigned int)( 0 *((float)((float)(0xFF-lora_data_rx.ad_val.v_zoom)/255.0f)) );	//5000
		//		}
		point_switch_struct.zoom_time = 0;

		point_switch_struct.total_wait_time = point_switch_struct.zoom_time + 200;

		point_switch_struct.now_tick = point_switch_struct.tick;
		point_switch_struct.state = 2;
	}
}

void point_switch_handle(void)
{
	point_switch_struct.tick++;

	if (point_switch_struct.state == 2)
	{ // 等待
		if (point_switch_struct.tick - point_switch_struct.now_tick > point_switch_struct.total_wait_time)
		{
			point_switch_struct.now_tick = point_switch_struct.tick;
			point_switch_struct.state = 3;
		}
	}

	if (point_switch_struct.state == 3)
	{ // 切换点
		if (DJI_SDK_DATA.follow_focus_one_move_state == 0)
		{ //等待大疆跟焦器同步结束
			point_switch_();
			point_switch_struct.now_tick = point_switch_struct.tick;
			point_switch_struct.state = 0;
		}
	}
}

void point_switch_(void)
{
	if (lora_data_rx.key.syn_flag == 1 || (run_stucture.run_auto)) //云台同步标志
	{
		if (run_stucture.go_p1_flag) //运行到1点的标志
		{
			run_stucture.At_PA = 1;
			run_stucture.At_PB = 0;
			run_stucture.At_PC = 0;
			run_stucture.At_PD = 0;
			run_stucture.go_p1_flag = run_stucture.go_p2_flag = run_stucture.go_p3_flag = run_stucture.go_p4_flag = 0;
			if (run_stucture.run_auto)
			{
				run_stucture.run_reverse = 0;
				if (run_stucture.set_p2_flag)
				{
					run_stucture.go_p1_flag = 0; //运行到1点的标志
					run_stucture.go_p2_flag = 1; //运行到1点的标志
					run_stucture.go_p3_flag = 0; //运行到1点的标志
					run_stucture.go_p4_flag = 0; //运行到1点的标志

					lora_data_tx.decode.At_PA = 0; //按键显示灯
					lora_data_tx.decode.At_PB = 1; //按键显示灯
					lora_data_tx.decode.At_PC = 0; //按键显示灯
					lora_data_tx.decode.At_PD = 0; //按键显示灯

					Go_Point(dolly.p2, pan.p2, titl.p2, tower.p2);
				}
				else if (run_stucture.set_p3_flag)
				{
					run_stucture.go_p1_flag = 0; //运行到1点的标志
					run_stucture.go_p2_flag = 0; //运行到1点的标志
					run_stucture.go_p3_flag = 1; //运行到1点的标志
					run_stucture.go_p4_flag = 0; //运行到1点的标志

					lora_data_tx.decode.At_PA = 0; //按键显示灯
					lora_data_tx.decode.At_PB = 0; //按键显示灯
					lora_data_tx.decode.At_PC = 1; //按键显示灯
					lora_data_tx.decode.At_PD = 0; //按键显示灯

					Go_Point(dolly.p3, pan.p3, titl.p3, tower.p3);
				}
				else if (run_stucture.set_p4_flag)
				{
					run_stucture.go_p1_flag = 0; //运行到1点的标志
					run_stucture.go_p2_flag = 0; //运行到1点的标志
					run_stucture.go_p3_flag = 0; //运行到1点的标志
					run_stucture.go_p4_flag = 1; //运行到1点的标志

					lora_data_tx.decode.At_PA = 0; //按键显示灯
					lora_data_tx.decode.At_PB = 0; //按键显示灯
					lora_data_tx.decode.At_PC = 0; //按键显示灯
					lora_data_tx.decode.At_PD = 1; //按键显示灯

					Go_Point(dolly.p4, pan.p4, titl.p4, tower.p4);
				}
				else //只设一个关键帧则退出自动运行
				{
					run_stucture.run_reverse = 0;
					run_stucture.run_auto = 0;
					lora_data_tx.decode.is_on_running = 0;
				}
			}
		}
		else if (run_stucture.go_p2_flag) //运行到2点的标志
		{
			run_stucture.At_PA = 0;
			run_stucture.At_PB = 1;
			run_stucture.At_PC = 0;
			run_stucture.At_PD = 0;
			run_stucture.go_p1_flag = run_stucture.go_p2_flag = run_stucture.go_p3_flag = run_stucture.go_p4_flag = 0;
			if (run_stucture.run_auto)
			{
				if (run_stucture.run_reverse == 0) //正向走
				{
					if (run_stucture.set_p3_flag)
					{
						run_stucture.run_reverse = 0;

						run_stucture.go_p1_flag = 0;   //运行到1点的标志
						run_stucture.go_p2_flag = 0;   //运行到1点的标志
						run_stucture.go_p3_flag = 1;   //运行到1点的标志
						run_stucture.go_p4_flag = 0;   //运行到1点的标志
						lora_data_tx.decode.At_PA = 0; //按键显示灯
						lora_data_tx.decode.At_PB = 0; //按键显示灯
						lora_data_tx.decode.At_PC = 1; //按键显示灯
						lora_data_tx.decode.At_PD = 0; //按键显示灯
						Go_Point(dolly.p3, pan.p3, titl.p3, tower.p3);
					}
					else if (run_stucture.set_p4_flag)
					{
						run_stucture.run_reverse = 0;
						run_stucture.go_p1_flag = 0;   //运行到1点的标志
						run_stucture.go_p2_flag = 0;   //运行到1点的标志
						run_stucture.go_p3_flag = 0;   //运行到1点的标志
						run_stucture.go_p4_flag = 1;   //运行到1点的标志
						lora_data_tx.decode.At_PA = 0; //按键显示灯
						lora_data_tx.decode.At_PB = 0; //按键显示灯
						lora_data_tx.decode.At_PC = 0; //按键显示灯
						lora_data_tx.decode.At_PD = 1; //按键显示灯
						Go_Point(dolly.p4, pan.p4, titl.p4, tower.p4);
					}
					else if (run_stucture.set_p1_flag)
					{
						run_stucture.run_reverse = 1;

						run_stucture.go_p1_flag = 1;   //运行到1点的标志
						run_stucture.go_p2_flag = 0;   //运行到1点的标志
						run_stucture.go_p3_flag = 0;   //运行到1点的标志
						run_stucture.go_p4_flag = 0;   //运行到1点的标志
						lora_data_tx.decode.At_PA = 1; //按键显示灯
						lora_data_tx.decode.At_PB = 0; //按键显示灯
						lora_data_tx.decode.At_PC = 0; //按键显示灯
						lora_data_tx.decode.At_PD = 0; //按键显示灯
						Go_Point(dolly.p1, pan.p1, titl.p1, tower.p1);
					}
					else //只设一个关键帧则退出自动运行
					{
						run_stucture.run_reverse = 0;
						run_stucture.run_auto = 0;
						lora_data_tx.decode.is_on_running = 0;
					}
				}
				else //逆向走
				{
					if (run_stucture.set_p1_flag)
					{
						run_stucture.run_reverse = 1;

						run_stucture.go_p1_flag = 1;   //运行到1点的标志
						run_stucture.go_p2_flag = 0;   //运行到1点的标志
						run_stucture.go_p3_flag = 0;   //运行到1点的标志
						run_stucture.go_p4_flag = 0;   //运行到1点的标志
						lora_data_tx.decode.At_PA = 1; //按键显示灯
						lora_data_tx.decode.At_PB = 0; //按键显示灯
						lora_data_tx.decode.At_PC = 0; //按键显示灯
						lora_data_tx.decode.At_PD = 0; //按键显示灯
						Go_Point(dolly.p1, pan.p1, titl.p1, tower.p1);
					}
					else if (run_stucture.set_p3_flag)
					{
						run_stucture.run_reverse = 0; // 2点为最低，正向走

						run_stucture.go_p1_flag = 0;   //运行到1点的标志
						run_stucture.go_p2_flag = 0;   //运行到1点的标志
						run_stucture.go_p3_flag = 1;   //运行到1点的标志
						run_stucture.go_p4_flag = 0;   //运行到1点的标志
						lora_data_tx.decode.At_PA = 0; //按键显示灯
						lora_data_tx.decode.At_PB = 0; //按键显示灯
						lora_data_tx.decode.At_PC = 1; //按键显示灯
						lora_data_tx.decode.At_PD = 0; //按键显示灯
						Go_Point(dolly.p3, pan.p3, titl.p3, tower.p3);
					}
					else if (run_stucture.set_p4_flag)
					{

						run_stucture.run_reverse = 0;

						run_stucture.go_p1_flag = 0;   //运行到1点的标志
						run_stucture.go_p2_flag = 0;   //运行到1点的标志
						run_stucture.go_p3_flag = 0;   //运行到1点的标志
						run_stucture.go_p4_flag = 1;   //运行到1点的标志
						lora_data_tx.decode.At_PA = 0; //按键显示灯
						lora_data_tx.decode.At_PB = 0; //按键显示灯
						lora_data_tx.decode.At_PC = 0; //按键显示灯
						lora_data_tx.decode.At_PD = 1; //按键显示灯
						Go_Point(dolly.p4, pan.p4, titl.p4, tower.p4);
					}
					else //只设一个关键帧则退出自动运行
					{
						run_stucture.run_reverse = 0;
						run_stucture.run_auto = 0;
						lora_data_tx.decode.is_on_running = 0;
					}
				}
			}
		}
		else if (run_stucture.go_p3_flag) //运行到3点的标志
		{
			run_stucture.At_PA = 0;
			run_stucture.At_PB = 0;
			run_stucture.At_PC = 1;
			run_stucture.At_PD = 0;
			run_stucture.go_p1_flag = run_stucture.go_p2_flag = run_stucture.go_p3_flag = run_stucture.go_p4_flag = 0;
			if (run_stucture.run_auto) //已经在该点则自动运行到下一个点
			{
				if (run_stucture.run_reverse == 0) //正向走
				{
					if (run_stucture.set_p4_flag)
					{
						run_stucture.run_reverse = 0;

						run_stucture.go_p1_flag = 0;   //运行到1点的标志
						run_stucture.go_p2_flag = 0;   //运行到1点的标志
						run_stucture.go_p3_flag = 0;   //运行到1点的标志
						run_stucture.go_p4_flag = 1;   //运行到1点的标志
						lora_data_tx.decode.At_PA = 0; //按键显示灯
						lora_data_tx.decode.At_PB = 0; //按键显示灯
						lora_data_tx.decode.At_PC = 0; //按键显示灯
						lora_data_tx.decode.At_PD = 1; //按键显示灯
						Go_Point(dolly.p4, pan.p4, titl.p4, tower.p4);
					}
					else if (run_stucture.set_p2_flag)
					{
						run_stucture.run_reverse = 1; // 3最高，反向

						run_stucture.go_p1_flag = 0;   //运行到1点的标志
						run_stucture.go_p2_flag = 1;   //运行到1点的标志
						run_stucture.go_p3_flag = 0;   //运行到1点的标志
						run_stucture.go_p4_flag = 0;   //运行到1点的标志
						lora_data_tx.decode.At_PA = 0; //按键显示灯
						lora_data_tx.decode.At_PB = 1; //按键显示灯
						lora_data_tx.decode.At_PC = 0; //按键显示灯
						lora_data_tx.decode.At_PD = 0; //按键显示灯
						Go_Point(dolly.p2, pan.p2, titl.p2, tower.p2);
					}
					else if (run_stucture.set_p1_flag)
					{
						run_stucture.run_reverse = 1;
						run_stucture.go_p1_flag = 1;   //运行到1点的标志
						run_stucture.go_p2_flag = 0;   //运行到1点的标志
						run_stucture.go_p3_flag = 0;   //运行到1点的标志
						run_stucture.go_p4_flag = 0;   //运行到1点的标志
						lora_data_tx.decode.At_PA = 1; //按键显示灯
						lora_data_tx.decode.At_PB = 0; //按键显示灯
						lora_data_tx.decode.At_PC = 0; //按键显示灯
						lora_data_tx.decode.At_PD = 0; //按键显示灯
						Go_Point(dolly.p1, pan.p1, titl.p1, tower.p1);
					}
					else //只设一个关键帧则退出自动运行
					{
						run_stucture.run_reverse = 0;
						run_stucture.run_auto = 0;
						lora_data_tx.decode.is_on_running = 0;
					}
				}
				else
				{
					if (run_stucture.set_p2_flag)
					{
						run_stucture.run_reverse = 1;

						run_stucture.go_p1_flag = 0;   //运行到1点的标志
						run_stucture.go_p2_flag = 1;   //运行到1点的标志
						run_stucture.go_p3_flag = 0;   //运行到1点的标志
						run_stucture.go_p4_flag = 0;   //运行到1点的标志
						lora_data_tx.decode.At_PA = 0; //按键显示灯
						lora_data_tx.decode.At_PB = 1; //按键显示灯
						lora_data_tx.decode.At_PC = 0; //按键显示灯
						lora_data_tx.decode.At_PD = 0; //按键显示灯
						Go_Point(dolly.p2, pan.p2, titl.p2, tower.p2);
					}
					else if (run_stucture.set_p1_flag)
					{
						run_stucture.run_reverse = 1;

						run_stucture.go_p1_flag = 1;   //运行到1点的标志
						run_stucture.go_p2_flag = 0;   //运行到1点的标志
						run_stucture.go_p3_flag = 0;   //运行到1点的标志
						run_stucture.go_p4_flag = 0;   //运行到1点的标志
						lora_data_tx.decode.At_PA = 1; //按键显示灯
						lora_data_tx.decode.At_PB = 0; //按键显示灯
						lora_data_tx.decode.At_PC = 0; //按键显示灯
						lora_data_tx.decode.At_PD = 0; //按键显示灯
						Go_Point(dolly.p1, pan.p1, titl.p1, tower.p1);
					}
					else if (run_stucture.set_p4_flag)
					{
						run_stucture.run_reverse = 0;
						run_stucture.go_p1_flag = 0;   //运行到1点的标志
						run_stucture.go_p2_flag = 0;   //运行到1点的标志
						run_stucture.go_p3_flag = 0;   //运行到1点的标志
						run_stucture.go_p4_flag = 1;   //运行到1点的标志
						lora_data_tx.decode.At_PA = 0; //按键显示灯
						lora_data_tx.decode.At_PB = 0; //按键显示灯
						lora_data_tx.decode.At_PC = 0; //按键显示灯
						lora_data_tx.decode.At_PD = 1; //按键显示灯
						Go_Point(dolly.p4, pan.p4, titl.p4, tower.p4);
					}
					else //只设一个关键帧则退出自动运行
					{
						run_stucture.run_reverse = 0;
						run_stucture.run_auto = 0;
						lora_data_tx.decode.is_on_running = 0;
					}
				}
			}
		}
		else if (run_stucture.go_p4_flag) //运行到4点的标志
		{
			run_stucture.At_PA = 0;
			run_stucture.At_PB = 0;
			run_stucture.At_PC = 0;
			run_stucture.At_PD = 1;
			run_stucture.go_p1_flag = run_stucture.go_p2_flag = run_stucture.go_p3_flag = run_stucture.go_p4_flag = 0;
			if (run_stucture.run_auto)
			{
				run_stucture.run_reverse = 1;
				if (run_stucture.set_p3_flag)
				{
					run_stucture.go_p1_flag = 0;   //运行到1点的标志
					run_stucture.go_p2_flag = 0;   //运行到1点的标志
					run_stucture.go_p3_flag = 1;   //运行到1点的标志
					run_stucture.go_p4_flag = 0;   //运行到1点的标志
					lora_data_tx.decode.At_PA = 0; //按键显示灯
					lora_data_tx.decode.At_PB = 0; //按键显示灯
					lora_data_tx.decode.At_PC = 1; //按键显示灯
					lora_data_tx.decode.At_PD = 0; //按键显示灯
					Go_Point(dolly.p3, pan.p3, titl.p3, tower.p3);
				}
				else if (run_stucture.set_p2_flag)
				{

					run_stucture.go_p1_flag = 0;   //运行到1点的标志
					run_stucture.go_p2_flag = 1;   //运行到1点的标志
					run_stucture.go_p3_flag = 0;   //运行到1点的标志
					run_stucture.go_p4_flag = 0;   //运行到1点的标志
					lora_data_tx.decode.At_PA = 0; //按键显示灯
					lora_data_tx.decode.At_PB = 1; //按键显示灯
					lora_data_tx.decode.At_PC = 0; //按键显示灯
					lora_data_tx.decode.At_PD = 0; //按键显示灯
					Go_Point(dolly.p2, pan.p2, titl.p2, tower.p2);
				}
				else if (run_stucture.set_p1_flag)
				{
					run_stucture.go_p1_flag = 1;   //运行到1点的标志
					run_stucture.go_p2_flag = 0;   //运行到1点的标志
					run_stucture.go_p3_flag = 0;   //运行到1点的标志
					run_stucture.go_p4_flag = 0;   //运行到1点的标志
					lora_data_tx.decode.At_PA = 1; //按键显示灯
					lora_data_tx.decode.At_PB = 0; //按键显示灯
					lora_data_tx.decode.At_PC = 0; //按键显示灯
					lora_data_tx.decode.At_PD = 0; //按键显示灯
					Go_Point(dolly.p1, pan.p1, titl.p1, tower.p1);
				}
				else //只设一个关键帧则退出自动运行
				{
					run_stucture.run_reverse = 0;
					run_stucture.run_auto = 0;
					lora_data_tx.decode.is_on_running = 0;
				}
			}
		}
		else
			;
	}
}
/////////////////////////////////////////////////////////////////////////

/***********************************************************************/
//自动运行时不停止,连续运行
//设置点后先判断最边缘点
void find_run_no_stop_boundary_point(void)
{
	unsigned char boundary_amount = 0;

	run_stucture.synchronous_run.boundary_point_1 = 0;
	run_stucture.synchronous_run.boundary_point_2 = 0;

	if (run_stucture.set_p4_flag == 1)
	{
		run_stucture.synchronous_run.boundary_point_1 = 4;
		boundary_amount++;
	}
	if (run_stucture.set_p3_flag == 1)
	{
		run_stucture.synchronous_run.boundary_point_1 = 3;
		boundary_amount++;
	}
	if (run_stucture.set_p2_flag == 1)
	{
		run_stucture.synchronous_run.boundary_point_1 = 2;
		boundary_amount++;
	}
	if (run_stucture.set_p1_flag == 1)
	{
		run_stucture.synchronous_run.boundary_point_1 = 1;
		boundary_amount++;
	}

	if (boundary_amount >= 3)
	{
		run_stucture.synchronous_run.whether_no_stop = 1;
	}
	else
	{
		run_stucture.synchronous_run.whether_no_stop = 0;
	}

	if (run_stucture.set_p1_flag == 1)
	{
		run_stucture.synchronous_run.boundary_point_2 = 1;
	}
	if (run_stucture.set_p2_flag == 1)
	{
		run_stucture.synchronous_run.boundary_point_2 = 2;
	}
	if (run_stucture.set_p3_flag == 1)
	{
		run_stucture.synchronous_run.boundary_point_2 = 3;
	}
	if (run_stucture.set_p4_flag == 1)
	{
		run_stucture.synchronous_run.boundary_point_2 = 4;
	}
}
////////////////////////////////////////////////////////
/***********************************************************************/
//当前最近点判定
void find_near_point(void)
{
	long int near_p[16];
	unsigned char time_p_buf_pos = 0;
	unsigned char dolly_ = 1;
	unsigned char pan_ = 0;
	unsigned char titl_ = 0;
	
	//至少有两个点
	{
		unsigned char tmp = 0;
		if(run_stucture.set_p1_flag)tmp++;
		if(run_stucture.set_p2_flag)tmp++;
		if(run_stucture.set_p3_flag)tmp++;
		if(run_stucture.set_p4_flag)tmp++;
		if(tmp<2)return;
	}
	
	//dolly轴
	if(dolly_){
		long int *p_p = &dolly.p1;
		long int now_p = dolly.position;
		unsigned char	p_ad = 0;
		long int p_tmp = 0;
		
		p_ad = (run_stucture.set_p1_flag << 3)|(run_stucture.set_p1_flag << 2)|(run_stucture.set_p1_flag << 1)|(run_stucture.set_p1_flag << 0);
		for( unsigned char i = 0; i < 4; i++ ){
			if( ((p_ad>>i)&1) == 1 ){
				//if( now_p < 0 ){
				//	if( *(p_p+i) < 0 ){
				//		p_tmp = now_p - *(p_p+i);
				//	}else if( *(p_p+i) >= 0 ){
				//		p_tmp = m_abs(now_p);
				//		p_tmp += *(p_p+i);
				//	}
				//}else if( now_p > 0 ){
				//	if( *(p_p+i) <= 0 ){
				//		p_tmp = m_abs(*(p_p+i));
				//		p_tmp += now_p;
				//	}else if( *(p_p+i) > 0 ){
				//		p_tmp = now_p - *(p_p+i);
				//	}
				//}else{
				//	p_tmp = m_abs(*(p_p+i));
				//}
				p_tmp = m_distance(now_p,(*(p_p+i)));
				near_p[time_p_buf_pos++] = p_tmp;	//距离
			}else{
				near_p[time_p_buf_pos++] = 0x7FFFFFFF;	//距离
			}
		}
	}
	///////
	//pan轴
	if(pan_){	
		long int *p_p = &pan.p1;
		long int now_p = titl.position;
		unsigned char	p_ad = 0;
		long int p_tmp = 0;
		
		p_ad = (run_stucture.set_p1_flag << 3)|(run_stucture.set_p1_flag << 2)|(run_stucture.set_p1_flag << 1)|(run_stucture.set_p1_flag << 0);
		for( unsigned char i = 0; i < 4; i++ ){
			if( ((p_ad>>i)&1) == 1 ){
				p_tmp = m_distance(now_p,(*(p_p+i)));
				near_p[time_p_buf_pos++] = p_tmp;	//距离
			}else{
				near_p[time_p_buf_pos++] = 0x7FFFFFFF;	//距离
			}
		}
	}
	/////
	//titl轴
	if(titl_){	
		long int *p_p = &titl.p1;
		long int now_p = titl.position;
		unsigned char	p_ad = 0;
		long int p_tmp = 0;
		
		p_ad = (run_stucture.set_p1_flag << 3)|(run_stucture.set_p1_flag << 2)|(run_stucture.set_p1_flag << 1)|(run_stucture.set_p1_flag << 0);
		for( unsigned char i = 0; i < 4; i++ ){
			if( ((p_ad>>i)&1) == 1 ){
				p_tmp = m_distance(now_p,(*(p_p+i)));
				near_p[time_p_buf_pos++] = p_tmp;	//距离
			}else{
				near_p[time_p_buf_pos++] = 0x7FFFFFFF;	//距离
			}
		}
	}
	//////// 0123  4567  891011
	//比较距离,确定最近点
	{
		unsigned char point_n = 0;
		float p_t = near_p[0];
		for( unsigned char i = 0; i < time_p_buf_pos; i++ )
		{
			if( near_p[i] < p_t ){
				p_t = near_p[i];
				point_n = i;
			}
		}
		if( point_n <= 3 ){
			long int *p_p = &dolly.p1;
			if( *(p_p+point_n-0) >= dolly.position ){
				run_stucture.run_reverse = 1;
			}else{
				run_stucture.run_reverse = 0;
			}
		}else if( point_n >= 4 && point_n <= 7 ){
			long int *p_p = &pan.p1;
			if( *(p_p+point_n-4) >= pan.position ){
				run_stucture.run_reverse = 0;
			}else{
				run_stucture.run_reverse = 1;
			}
		}else if( point_n >= 8 && point_n <= 11 ){
			long int *p_p = &titl.p1;
			if( *(p_p+point_n-8) >= titl.position ){
				run_stucture.run_reverse = 0;
			}else{
				run_stucture.run_reverse = 1;
			}
		}
		run_stucture.go_p1_flag = 0;
		run_stucture.go_p2_flag = 0;
		run_stucture.go_p3_flag = 0;
		run_stucture.go_p4_flag = 0;
		switch(point_n)
		{
			case 0:{ run_stucture.go_p1_flag = 1; }break;
			case 1:{ run_stucture.go_p2_flag = 1; }break;
			case 2:{ run_stucture.go_p3_flag = 1; }break;
			case 3:{ run_stucture.go_p4_flag = 1; }break;
			case 4:{ run_stucture.go_p1_flag = 1; }break;
			case 5:{ run_stucture.go_p2_flag = 1; }break;
			case 6:{ run_stucture.go_p3_flag = 1; }break;
			case 7:{ run_stucture.go_p4_flag = 1; }break;
			case 8:{ run_stucture.go_p1_flag = 1; }break;
			case 9:{ run_stucture.go_p2_flag = 1; }break;
			case 10:{ run_stucture.go_p3_flag = 1; }break;
			case 11:{ run_stucture.go_p4_flag = 1; }break;
			default:break;
		}
	}
	
}

////////////////////////////////////////////////////////
/***********************************************************************/
////////////////////////////////////////////////////////
void no_stop_go_point_switch(void)
{
	if (run_stucture.go_p1_flag) //运行到1点的标志
	{
		run_stucture.At_PA = 1;
		run_stucture.At_PB = 0;
		run_stucture.At_PC = 0;
		run_stucture.At_PD = 0;
		run_stucture.go_p1_flag = run_stucture.go_p2_flag = run_stucture.go_p3_flag = run_stucture.go_p4_flag = 0;
		run_stucture.run_reverse = 0;
		if (run_stucture.set_p2_flag)
		{
			run_stucture.go_p1_flag = 0; //运行到1点的标志
			run_stucture.go_p2_flag = 1; //运行到1点的标志
			run_stucture.go_p3_flag = 0; //运行到1点的标志
			run_stucture.go_p4_flag = 0; //运行到1点的标志

			lora_data_tx.decode.At_PA = 0; //按键显示灯
			lora_data_tx.decode.At_PB = 1; //按键显示灯
			lora_data_tx.decode.At_PC = 0; //按键显示灯
			lora_data_tx.decode.At_PD = 0; //按键显示灯

			Go_Point(dolly.p2, pan.p2, titl.p2, tower.p2);
		}
		else if (run_stucture.set_p3_flag)
		{
			run_stucture.go_p1_flag = 0; //运行到1点的标志
			run_stucture.go_p2_flag = 0; //运行到1点的标志
			run_stucture.go_p3_flag = 1; //运行到1点的标志
			run_stucture.go_p4_flag = 0; //运行到1点的标志

			lora_data_tx.decode.At_PA = 0; //按键显示灯
			lora_data_tx.decode.At_PB = 0; //按键显示灯
			lora_data_tx.decode.At_PC = 1; //按键显示灯
			lora_data_tx.decode.At_PD = 0; //按键显示灯

			Go_Point(dolly.p3, pan.p3, titl.p3, tower.p3);
		}
		else if (run_stucture.set_p4_flag)
		{
			run_stucture.go_p1_flag = 0; //运行到1点的标志
			run_stucture.go_p2_flag = 0; //运行到1点的标志
			run_stucture.go_p3_flag = 0; //运行到1点的标志
			run_stucture.go_p4_flag = 1; //运行到1点的标志

			lora_data_tx.decode.At_PA = 0; //按键显示灯
			lora_data_tx.decode.At_PB = 0; //按键显示灯
			lora_data_tx.decode.At_PC = 0; //按键显示灯
			lora_data_tx.decode.At_PD = 1; //按键显示灯

			Go_Point(dolly.p4, pan.p4, titl.p4, tower.p4);
		}
		else //只设一个关键帧则退出自动运行
		{
			run_stucture.run_reverse = 0;
			run_stucture.run_auto = 0;
			lora_data_tx.decode.is_on_running = 0;
		}
	}
	else if (run_stucture.go_p2_flag) //运行到2点的标志
	{
		run_stucture.At_PA = 0;
		run_stucture.At_PB = 1;
		run_stucture.At_PC = 0;
		run_stucture.At_PD = 0;
		run_stucture.go_p1_flag = run_stucture.go_p2_flag = run_stucture.go_p3_flag = run_stucture.go_p4_flag = 0;
		if (run_stucture.run_reverse == 0) //正向走
		{
			if (run_stucture.set_p3_flag)
			{
				run_stucture.run_reverse = 0;

				run_stucture.go_p1_flag = 0;   //运行到1点的标志
				run_stucture.go_p2_flag = 0;   //运行到1点的标志
				run_stucture.go_p3_flag = 1;   //运行到1点的标志
				run_stucture.go_p4_flag = 0;   //运行到1点的标志
				lora_data_tx.decode.At_PA = 0; //按键显示灯
				lora_data_tx.decode.At_PB = 0; //按键显示灯
				lora_data_tx.decode.At_PC = 1; //按键显示灯
				lora_data_tx.decode.At_PD = 0; //按键显示灯
				Go_Point(dolly.p3, pan.p3, titl.p3, tower.p3);
			}
			else if (run_stucture.set_p4_flag)
			{
				run_stucture.run_reverse = 0;
				run_stucture.go_p1_flag = 0;   //运行到1点的标志
				run_stucture.go_p2_flag = 0;   //运行到1点的标志
				run_stucture.go_p3_flag = 0;   //运行到1点的标志
				run_stucture.go_p4_flag = 1;   //运行到1点的标志
				lora_data_tx.decode.At_PA = 0; //按键显示灯
				lora_data_tx.decode.At_PB = 0; //按键显示灯
				lora_data_tx.decode.At_PC = 0; //按键显示灯
				lora_data_tx.decode.At_PD = 1; //按键显示灯
				Go_Point(dolly.p4, pan.p4, titl.p4, tower.p4);
			}
			else if (run_stucture.set_p1_flag)
			{
				run_stucture.run_reverse = 1;

				run_stucture.go_p1_flag = 1;   //运行到1点的标志
				run_stucture.go_p2_flag = 0;   //运行到1点的标志
				run_stucture.go_p3_flag = 0;   //运行到1点的标志
				run_stucture.go_p4_flag = 0;   //运行到1点的标志
				lora_data_tx.decode.At_PA = 1; //按键显示灯
				lora_data_tx.decode.At_PB = 0; //按键显示灯
				lora_data_tx.decode.At_PC = 0; //按键显示灯
				lora_data_tx.decode.At_PD = 0; //按键显示灯
				Go_Point(dolly.p1, pan.p1, titl.p1, tower.p1);
			}
			else //只设一个关键帧则退出自动运行
			{
				run_stucture.run_reverse = 0;
				run_stucture.run_auto = 0;
				lora_data_tx.decode.is_on_running = 0;
			}
		}
		else //逆向走
		{
			if (run_stucture.set_p1_flag)
			{
				run_stucture.run_reverse = 1;

				run_stucture.go_p1_flag = 1;   //运行到1点的标志
				run_stucture.go_p2_flag = 0;   //运行到1点的标志
				run_stucture.go_p3_flag = 0;   //运行到1点的标志
				run_stucture.go_p4_flag = 0;   //运行到1点的标志
				lora_data_tx.decode.At_PA = 1; //按键显示灯
				lora_data_tx.decode.At_PB = 0; //按键显示灯
				lora_data_tx.decode.At_PC = 0; //按键显示灯
				lora_data_tx.decode.At_PD = 0; //按键显示灯
				Go_Point(dolly.p1, pan.p1, titl.p1, tower.p1);
			}
			else if (run_stucture.set_p3_flag)
			{
				run_stucture.run_reverse = 0; // 2点为最低，正向走

				run_stucture.go_p1_flag = 0;   //运行到1点的标志
				run_stucture.go_p2_flag = 0;   //运行到1点的标志
				run_stucture.go_p3_flag = 1;   //运行到1点的标志
				run_stucture.go_p4_flag = 0;   //运行到1点的标志
				lora_data_tx.decode.At_PA = 0; //按键显示灯
				lora_data_tx.decode.At_PB = 0; //按键显示灯
				lora_data_tx.decode.At_PC = 1; //按键显示灯
				lora_data_tx.decode.At_PD = 0; //按键显示灯
				Go_Point(dolly.p3, pan.p3, titl.p3, tower.p3);
			}
			else if (run_stucture.set_p4_flag)
			{

				run_stucture.run_reverse = 0;

				run_stucture.go_p1_flag = 0;   //运行到1点的标志
				run_stucture.go_p2_flag = 0;   //运行到1点的标志
				run_stucture.go_p3_flag = 0;   //运行到1点的标志
				run_stucture.go_p4_flag = 1;   //运行到1点的标志
				lora_data_tx.decode.At_PA = 0; //按键显示灯
				lora_data_tx.decode.At_PB = 0; //按键显示灯
				lora_data_tx.decode.At_PC = 0; //按键显示灯
				lora_data_tx.decode.At_PD = 1; //按键显示灯
				Go_Point(dolly.p4, pan.p4, titl.p4, tower.p4);
			}
			else //只设一个关键帧则退出自动运行
			{
				run_stucture.run_reverse = 0;
				run_stucture.run_auto = 0;
				lora_data_tx.decode.is_on_running = 0;
			}
		}
	}
	else if (run_stucture.go_p3_flag) //运行到3点的标志
	{
		run_stucture.At_PA = 0;
		run_stucture.At_PB = 0;
		run_stucture.At_PC = 1;
		run_stucture.At_PD = 0;
		run_stucture.go_p1_flag = run_stucture.go_p2_flag = run_stucture.go_p3_flag = run_stucture.go_p4_flag = 0;
		if (run_stucture.run_reverse == 0) //正向走
		{
			if (run_stucture.set_p4_flag)
			{
				run_stucture.run_reverse = 0;

				run_stucture.go_p1_flag = 0;   //运行到1点的标志
				run_stucture.go_p2_flag = 0;   //运行到1点的标志
				run_stucture.go_p3_flag = 0;   //运行到1点的标志
				run_stucture.go_p4_flag = 1;   //运行到1点的标志
				lora_data_tx.decode.At_PA = 0; //按键显示灯
				lora_data_tx.decode.At_PB = 0; //按键显示灯
				lora_data_tx.decode.At_PC = 0; //按键显示灯
				lora_data_tx.decode.At_PD = 1; //按键显示灯
				Go_Point(dolly.p4, pan.p4, titl.p4, tower.p4);
			}
			else if (run_stucture.set_p2_flag)
			{
				run_stucture.run_reverse = 1; // 3最高，反向

				run_stucture.go_p1_flag = 0;   //运行到1点的标志
				run_stucture.go_p2_flag = 1;   //运行到1点的标志
				run_stucture.go_p3_flag = 0;   //运行到1点的标志
				run_stucture.go_p4_flag = 0;   //运行到1点的标志
				lora_data_tx.decode.At_PA = 0; //按键显示灯
				lora_data_tx.decode.At_PB = 1; //按键显示灯
				lora_data_tx.decode.At_PC = 0; //按键显示灯
				lora_data_tx.decode.At_PD = 0; //按键显示灯
				Go_Point(dolly.p2, pan.p2, titl.p2, tower.p2);
			}
			else if (run_stucture.set_p1_flag)
			{
				run_stucture.run_reverse = 1;
				run_stucture.go_p1_flag = 1;   //运行到1点的标志
				run_stucture.go_p2_flag = 0;   //运行到1点的标志
				run_stucture.go_p3_flag = 0;   //运行到1点的标志
				run_stucture.go_p4_flag = 0;   //运行到1点的标志
				lora_data_tx.decode.At_PA = 1; //按键显示灯
				lora_data_tx.decode.At_PB = 0; //按键显示灯
				lora_data_tx.decode.At_PC = 0; //按键显示灯
				lora_data_tx.decode.At_PD = 0; //按键显示灯
				Go_Point(dolly.p1, pan.p1, titl.p1, tower.p1);
			}
			else //只设一个关键帧则退出自动运行
			{
				run_stucture.run_reverse = 0;
				run_stucture.run_auto = 0;
				lora_data_tx.decode.is_on_running = 0;
			}
		}
		else
		{
			if (run_stucture.set_p2_flag)
			{
				run_stucture.run_reverse = 1;

				run_stucture.go_p1_flag = 0;   //运行到1点的标志
				run_stucture.go_p2_flag = 1;   //运行到1点的标志
				run_stucture.go_p3_flag = 0;   //运行到1点的标志
				run_stucture.go_p4_flag = 0;   //运行到1点的标志
				lora_data_tx.decode.At_PA = 0; //按键显示灯
				lora_data_tx.decode.At_PB = 1; //按键显示灯
				lora_data_tx.decode.At_PC = 0; //按键显示灯
				lora_data_tx.decode.At_PD = 0; //按键显示灯
				Go_Point(dolly.p2, pan.p2, titl.p2, tower.p2);
			}
			else if (run_stucture.set_p1_flag)
			{
				run_stucture.run_reverse = 1;

				run_stucture.go_p1_flag = 1;   //运行到1点的标志
				run_stucture.go_p2_flag = 0;   //运行到1点的标志
				run_stucture.go_p3_flag = 0;   //运行到1点的标志
				run_stucture.go_p4_flag = 0;   //运行到1点的标志
				lora_data_tx.decode.At_PA = 1; //按键显示灯
				lora_data_tx.decode.At_PB = 0; //按键显示灯
				lora_data_tx.decode.At_PC = 0; //按键显示灯
				lora_data_tx.decode.At_PD = 0; //按键显示灯
				Go_Point(dolly.p1, pan.p1, titl.p1, tower.p1);
			}
			else if (run_stucture.set_p4_flag)
			{
				run_stucture.run_reverse = 0;
				run_stucture.go_p1_flag = 0;   //运行到1点的标志
				run_stucture.go_p2_flag = 0;   //运行到1点的标志
				run_stucture.go_p3_flag = 0;   //运行到1点的标志
				run_stucture.go_p4_flag = 1;   //运行到1点的标志
				lora_data_tx.decode.At_PA = 0; //按键显示灯
				lora_data_tx.decode.At_PB = 0; //按键显示灯
				lora_data_tx.decode.At_PC = 0; //按键显示灯
				lora_data_tx.decode.At_PD = 1; //按键显示灯
				Go_Point(dolly.p4, pan.p4, titl.p4, tower.p4);
			}
			else //只设一个关键帧则退出自动运行
			{
				run_stucture.run_reverse = 0;
				run_stucture.run_auto = 0;
				lora_data_tx.decode.is_on_running = 0;
			}
		}
	}
	else if (run_stucture.go_p4_flag) //运行到4点的标志
	{
		run_stucture.At_PA = 0;
		run_stucture.At_PB = 0;
		run_stucture.At_PC = 0;
		run_stucture.At_PD = 1;
		run_stucture.go_p1_flag = run_stucture.go_p2_flag = run_stucture.go_p3_flag = run_stucture.go_p4_flag = 0;
		run_stucture.run_reverse = 1;
		if (run_stucture.set_p3_flag)
		{
			run_stucture.go_p1_flag = 0;   //运行到1点的标志
			run_stucture.go_p2_flag = 0;   //运行到1点的标志
			run_stucture.go_p3_flag = 1;   //运行到1点的标志
			run_stucture.go_p4_flag = 0;   //运行到1点的标志
			lora_data_tx.decode.At_PA = 0; //按键显示灯
			lora_data_tx.decode.At_PB = 0; //按键显示灯
			lora_data_tx.decode.At_PC = 1; //按键显示灯
			lora_data_tx.decode.At_PD = 0; //按键显示灯
			Go_Point(dolly.p3, pan.p3, titl.p3, tower.p3);
		}
		else if (run_stucture.set_p2_flag)
		{

			run_stucture.go_p1_flag = 0;   //运行到1点的标志
			run_stucture.go_p2_flag = 1;   //运行到1点的标志
			run_stucture.go_p3_flag = 0;   //运行到1点的标志
			run_stucture.go_p4_flag = 0;   //运行到1点的标志
			lora_data_tx.decode.At_PA = 0; //按键显示灯
			lora_data_tx.decode.At_PB = 1; //按键显示灯
			lora_data_tx.decode.At_PC = 0; //按键显示灯
			lora_data_tx.decode.At_PD = 0; //按键显示灯
			Go_Point(dolly.p2, pan.p2, titl.p2, tower.p2);
		}
		else if (run_stucture.set_p1_flag)
		{
			run_stucture.go_p1_flag = 1;   //运行到1点的标志
			run_stucture.go_p2_flag = 0;   //运行到1点的标志
			run_stucture.go_p3_flag = 0;   //运行到1点的标志
			run_stucture.go_p4_flag = 0;   //运行到1点的标志
			lora_data_tx.decode.At_PA = 1; //按键显示灯
			lora_data_tx.decode.At_PB = 0; //按键显示灯
			lora_data_tx.decode.At_PC = 0; //按键显示灯
			lora_data_tx.decode.At_PD = 0; //按键显示灯
			Go_Point(dolly.p1, pan.p1, titl.p1, tower.p1);
		}
		else //只设一个关键帧则退出自动运行
		{
			run_stucture.run_reverse = 0;
			run_stucture.run_auto = 0;
			lora_data_tx.decode.is_on_running = 0;
		}
	}
	else
		;
}
/***********************************************************************/
//限位区距离和速度计算
void limit_speed_distance_handle(void)
{

	long int tmp = 0;
	unsigned int D_tmp = 0;
	dolly_limit_point.Damping_v = 120;
	tmp = m_distance(dolly.pleft,dolly.pright);
	dolly.S_MAX_I_C = Check_J_MAX(tmp, dolly.Run_I_C); //路程对应的最大速度（加速的最高次数）
	if (dolly.V_MAX_I_C > dolly.S_MAX_I_C) //选择小的最高速度
	{
		dolly_limit_point.I_C_ = dolly.S_MAX_I_C;
	}
	else
	{
		dolly_limit_point.I_C_ = dolly.V_MAX_I_C;
	}

	D_tmp = 15*dolly_limit_point.Damping_v/255;
	if( D_tmp < 1)D_tmp = 1;
	dolly_limit_point.S_DRC = 1 + (dolly_limit_point.I_C_ + 1) * dolly_limit_point.I_C_ / D_tmp + dolly_limit_point.I_C_ / 5 * 3; //计算减速距离
	
	dolly_limit_point.A_dec_position = (dolly_limit_point.A_position + dolly_limit_point.S_DRC);
	dolly_limit_point.B_dec_position = (dolly_limit_point.B_position - dolly_limit_point.S_DRC);
	if( dolly_limit_point.A_dec_position >= dolly_limit_point.B_position ){
		dolly_limit_point.A_dec_position = dolly_limit_point.B_position;
	}
	if( dolly_limit_point.B_dec_position <= dolly_limit_point.A_position ){
		dolly_limit_point.B_dec_position = dolly_limit_point.A_position;
	}

}
/***********************************************************************/
/***********************************************************************/
//描述：双击限位点A或限位点B，车子自动运行到限位点

/**********************************************************************/
void Car_Auto_Set_Limit_Point(void)
{
	unsigned long int i_comtt=0;
	if(lora_data_rx.tmp ==0x01)											//运行到A点
	{
		AutoLimit.PointA_or_B_is_down=1;											//A点被双击
		Set_A_Point:
		lora_data_tx.back_tmp=0x01;
		lora_data_rx.tmp=0; 
		CW_1;
		dolly.dir=1;
		SetPWM(8000);
		TIM_Cmd(TIM10, ENABLE);
		AutoLimit.move_to_A_or_B_flag=1;											//向A点运动=1;		
	}	
	else if(lora_data_rx.tmp ==0x02)							//运行到B点
	{
		AutoLimit.PointA_or_B_is_down=2;										//B点被双击
		Set_B_Point:
		lora_data_rx.tmp=0;
		lora_data_tx.back_tmp=0x02;
		CW_0;
		dolly.dir=0;
		SetPWM(8000);
		TIM_Cmd(TIM10, ENABLE);
		AutoLimit.move_to_A_or_B_flag=2;											//向B点运动

	}
	if(AutoLimit.MOTO_Stall_Flag)			//电机堵转
	{	
		AutoLimit.auto_set_limit_point_flag=1;							//不允许操作了
		if(AutoLimit.move_to_A_or_B_flag == 1)									//A 
		{		
				
			CW_0;								//反向
			dolly.dir=0;
			SetPWM(10000);
			TIM_Cmd(TIM10, ENABLE);
			AutoLimit.move_to_A_or_B_flag=0;			
			AutoLimit.record_MOTO_current_Position=dolly.position;
			AutoLimit.set_A_OR_D_Point=1;

 			for(i_comtt=0;i_comtt<0x5FFFFF;i_comtt++); 
			for(i_comtt=0;i_comtt<0x5FFFFF;i_comtt++);
			for(i_comtt=0;i_comtt<0x5FFFFF;i_comtt++);	
			for(i_comtt=0;i_comtt<0x5FFFFF;i_comtt++);
			for(i_comtt=0;i_comtt<0x5FFFFF;i_comtt++); 
			for(i_comtt=0;i_comtt<0x5FFFFF;i_comtt++);
			for(i_comtt=0;i_comtt<0x5FFFFF;i_comtt++);	
			for(i_comtt=0;i_comtt<0x5FFFFF;i_comtt++); 
			for(i_comtt=0;i_comtt<0x5FFFFF;i_comtt++);
			for(i_comtt=0;i_comtt<0x5FFFFF;i_comtt++);	
		}
		else if(AutoLimit.move_to_A_or_B_flag == 2)
		{
	
			CW_1;								//反向
			dolly.dir=1;
			SetPWM(10000);
			TIM_Cmd(TIM10, ENABLE);
			AutoLimit.move_to_A_or_B_flag=0;
			AutoLimit.record_MOTO_current_Position=dolly.position;
			AutoLimit.set_A_OR_D_Point=2;

			for(i_comtt=0;i_comtt<0x5FFFFF;i_comtt++);
			for(i_comtt=0;i_comtt<0x5FFFFF;i_comtt++);
			for(i_comtt=0;i_comtt<0x5FFFFF;i_comtt++);	
			for(i_comtt=0;i_comtt<0x5FFFFF;i_comtt++);
			for(i_comtt=0;i_comtt<0x5FFFFF;i_comtt++); 
			for(i_comtt=0;i_comtt<0x5FFFFF;i_comtt++);
			for(i_comtt=0;i_comtt<0x5FFFFF;i_comtt++);
			for(i_comtt=0;i_comtt<0x5FFFFF;i_comtt++); 
			for(i_comtt=0;i_comtt<0x5FFFFF;i_comtt++);
			for(i_comtt=0;i_comtt<0x5FFFFF;i_comtt++);	
		}
		else if(dolly.dir == 1 && run_stucture.run_auto == 0&&AutoLimit.set_A_OR_D_Point==0)				//非自动运行情况下
		{
				motor_alarm_query();				//发送数据
				CW_0;								//反向
				dolly.dir=0;
				SetPWM(8000);
				TIM_Cmd(TIM10, ENABLE);
				AutoLimit.record_MOTO_current_Position=dolly.position;
				AutoLimit.auto_set_limit_point_flag=1;
				while(1)
				{
						CW_0;								//反向
				dolly.dir=0;
				SetPWM(8000);
				TIM_Cmd(TIM10, ENABLE);
						timer_event_handle();
					if(abs(dolly.position-AutoLimit.record_MOTO_current_Position)>3500)
					{
						break;
					}
//					if(car_back_time_flag >8000)
//					{
//						car_back_time_flag=0;
//						break;
//					}
				}
				TIM_Cmd(TIM10, DISABLE);
				AutoLimit.MOTO_Stall_Flag=0;
			
			for(i_comtt=0;i_comtt<0x5FFFFF;i_comtt++);	
			motor_output_enable();
			dolly.yg_on =0;
			AutoLimit.auto_set_limit_point_flag=0;
			return;
		}
		else if(dolly.dir == 0 && run_stucture.run_auto == 0&&AutoLimit.set_A_OR_D_Point==0)
		{
			motor_output_enable();
			//发送数据
			CW_1;								//反向
			dolly.dir=1;
			SetPWM(8000);
			TIM_Cmd(TIM10, ENABLE);
			AutoLimit.record_MOTO_current_Position=dolly.position;
			AutoLimit.auto_set_limit_point_flag=1;
			while(1)
			{
					CW_1;								//反向
			dolly.dir=1;
			SetPWM(8000);
			TIM_Cmd(TIM10, ENABLE);
					timer_event_handle();
				if(abs(dolly.position-AutoLimit.record_MOTO_current_Position)>3500)
					{
						break;
					}
//				if(car_back_time_flag >8000)
//				{
//					car_back_time_flag=0;
//					break;
//				}
			}
			TIM_Cmd(TIM10,DISABLE); 
			AutoLimit.MOTO_Stall_Flag=0;
			
			for(i_comtt=0;i_comtt<0x5FFFFF;i_comtt++);
			motor_output_enable();
			dolly.yg_on =0;
			AutoLimit.auto_set_limit_point_flag=0;
			return;
		}

		if(abs(dolly.position-AutoLimit.record_MOTO_current_Position)>AutoLimit.MOTO_Position)
		{
			TIM_Cmd(TIM10, DISABLE);						//停车
			AutoLimit.record_MOTO_current_Position=dolly.position;
			AutoLimit.MOTO_Stall_Flag=0;	
			lora_data_tx.back_tmp=0x0A;					//结束
			AutoLimit.auto_set_limit_point_flag=0;
			if(AutoLimit.set_A_OR_D_Point ==1)
			{
				AutoLimit.set_A_OR_D_Point=0;

				lora_data_rx.key.is_set_PA=1;
				SetPoint();
				DeletePoint();
				
				if(AutoLimit.PointA_or_B_is_down==1)
				{
					AutoLimit.PointA_or_B_is_down=0;
				  goto Set_B_Point;
				}
				else
				{
				 
				}
			
			}
			else if(AutoLimit.set_A_OR_D_Point ==2)
			{
				AutoLimit.set_A_OR_D_Point=0;
				lora_data_rx.key.is_set_PD=1;
				SetPoint();
				DeletePoint();
				AutoLimit.auto_set_limit_point_flag=0;
				if(AutoLimit.PointA_or_B_is_down==2)
				{
					AutoLimit.PointA_or_B_is_down=0; 
					goto Set_A_Point;
				}
				else
				{
					
				}
			}
		}	
	}
}

/*******************************************************8
add by hwz 
********************************************************/
void  Set_zoom_cntl_focus_speed(void)
{
	if((lora_data_rx.ad_val.v_zoom > 5 )&&lora_data_rx.ad_val.v_zoom < 32)			//最小的
	{
		zoom_focus_speed =1;
	}
	else if((lora_data_rx.ad_val.v_zoom > 31 )&&lora_data_rx.ad_val.v_zoom < 63)			//最小的
	{
			zoom_focus_speed =3;
	}
	else if((lora_data_rx.ad_val.v_zoom > 62 )&&lora_data_rx.ad_val.v_zoom < 94)			//最小的
	{
			zoom_focus_speed =5;
	}
	else if((lora_data_rx.ad_val.v_zoom > 93 )&&lora_data_rx.ad_val.v_zoom < 125)			//最小的
	{
			zoom_focus_speed =7;
	}
	else if((lora_data_rx.ad_val.v_zoom > 124 )&&lora_data_rx.ad_val.v_zoom < 156)			//最小的
	{
			zoom_focus_speed =9;
	}
	else if((lora_data_rx.ad_val.v_zoom > 155 )&&lora_data_rx.ad_val.v_zoom < 187)			//最小的
	{
			zoom_focus_speed =11;
	}
	else if((lora_data_rx.ad_val.v_zoom > 186 )&&lora_data_rx.ad_val.v_zoom < 218)			//最小的
	{
			zoom_focus_speed =13;
	}
	else if((lora_data_rx.ad_val.v_zoom > 217 )&&lora_data_rx.ad_val.v_zoom <= 255)			//最小的
	{
			zoom_focus_speed =15;
	}
	else if(lora_data_rx.ad_val.v_zoom < 5)
	{
			zoom_focus_speed =0;
	}
}
