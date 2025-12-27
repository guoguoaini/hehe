
#ifndef __PRESET_POINT_MACRO_H
#define __PRESET_POINT_MACRO_H

#include "utlis.h"

typedef struct  
{
	struct
	{
		unsigned char set_p1_flag;
		unsigned char set_p2_flag;
		unsigned char set_p3_flag;
		unsigned char set_p4_flag;
		struct
		{
			long int		p1;					//记录位置1
			long int		p2;					//记录位置2
			long int		p3;					//记录位置3
			long int		p4;					//记录位置4
			long int		pleft;			//记录左边限位点位置
			long int		pright;			//记录右边限位点位置
			unsigned char set_pleft_flag;
			unsigned char set_pright_flag;
		} dolly;
		struct
		{
			long int		p1;					//记录位置1
			long int		p2;					//记录位置2
			long int		p3;					//记录位置3
			long int		p4;					//记录位置4
		} pan;
		struct
		{
			long int		p1;					//记录位置1
			long int		p2;					//记录位置2
			long int		p3;					//记录位置3
			long int		p4;					//记录位置4
		} titl;
		struct
		{
			long int		p1;					//记录位置1
			long int		p2;					//记录位置2
			long int		p3;					//记录位置3
			long int		p4;					//记录位置4
		} tower;
	} car_point;
	
	struct
	{
		unsigned char p1_set_flag;
		unsigned char p2_set_flag;
		unsigned char p3_set_flag;
		unsigned char p4_set_flag;
		struct
		{
			short p1;
			short p2;
			short p3;
			short p4;
		}yaw_point;
		
		struct
		{
			short p1;
			short p2;
			short p3;
			short p4;

		}roll_point;
		
		struct
		{
			short p1;
			short p2;
			short p3;
			short p4;
		}pitch_point;
		
		struct
		{
			unsigned short 	p1;
			unsigned short  p2;
			unsigned short  p3;
			unsigned short  p4;
			unsigned char p1_set_flag;
			unsigned char p2_set_flag;
			unsigned char p3_set_flag;
			unsigned char p4_set_flag;
		}follow_focus_point;
		
	} dji_camera_stabilizer_point;
	
		struct
		{
			unsigned char p1_num;
			unsigned char p2_num;
			unsigned char p3_num;
			unsigned char p4_num;
			unsigned char p1_set_flag;
			unsigned char p2_set_flag;
			unsigned char p3_set_flag;
			unsigned char p4_set_flag;
		}hx_follow_focus_point;
		
}PRESET_POINT_MACRO_STRUCT;

#endif


