
#include "preset_point_macro.h"
#include "control.h"
#include "dji_sdk.h"
#include "followfocus.h"

PRESET_POINT_MACRO_STRUCT point_macro_struct_data[5];
unsigned char macro_num = 0;

void preset_point_macro_init_handle(void)
{
	memset(&point_macro_struct_data[0],0,sizeof(PRESET_POINT_MACRO_STRUCT));
	memset(&point_macro_struct_data[1],0,sizeof(PRESET_POINT_MACRO_STRUCT));
	memset(&point_macro_struct_data[2],0,sizeof(PRESET_POINT_MACRO_STRUCT));
	memset(&point_macro_struct_data[3],0,sizeof(PRESET_POINT_MACRO_STRUCT));
	memset(&point_macro_struct_data[4],0,sizeof(PRESET_POINT_MACRO_STRUCT));
}

void preset_point_macro_read_handle(void);
void preset_point_macro_switch_handle(unsigned char macro_num_tmp)
{
	if( macro_num != macro_num_tmp){
		macro_num = macro_num_tmp;
		if( macro_num > 4)macro_num = 0;
		preset_point_macro_read_handle();
	}
}

void preset_point_macro_set_handle(void)
{
	
	if( run_stucture.set_p1_flag == 1	/*车上轴点设置完成*/ )	//所有点设置完成，控制器LED灯亮起
	{
		//车上的点
		point_macro_struct_data[macro_num].car_point.set_p1_flag = 1;
		point_macro_struct_data[macro_num].car_point.dolly.p1 = dolly.p1;
		point_macro_struct_data[macro_num].car_point.dolly.set_pleft_flag = 1;
		point_macro_struct_data[macro_num].car_point.pan.p1 = pan.p1;
		point_macro_struct_data[macro_num].car_point.titl.p1 = titl.p1;
		point_macro_struct_data[macro_num].car_point.tower.p1 = tower.p1;
		
		//大疆稳定器设置
		if( DJI_SDK_DATA.three_axis_point.p1_set_flag == 1 	/*大疆稳定器点设置完成*/
			)
		{
			//大疆稳定器上的点
			point_macro_struct_data[macro_num].dji_camera_stabilizer_point.p1_set_flag = 1;
			point_macro_struct_data[macro_num].dji_camera_stabilizer_point.yaw_point.p1 = DJI_SDK_DATA.three_axis_point.yaw_point.p1;
			point_macro_struct_data[macro_num].dji_camera_stabilizer_point.pitch_point.p1 = DJI_SDK_DATA.three_axis_point.pitch_point.p1;
			point_macro_struct_data[macro_num].dji_camera_stabilizer_point.roll_point.p1 = DJI_SDK_DATA.three_axis_point.roll_point.p1;
			
			if( DJI_SDK_DATA.follow_focus_point.p1_set_flag == 1	/*大疆跟焦器上的点设置完成*/ )
			{
				//大疆跟焦器上的点
				point_macro_struct_data[macro_num].dji_camera_stabilizer_point.follow_focus_point.p1 = DJI_SDK_DATA.follow_focus_point.p1;
				point_macro_struct_data[macro_num].dji_camera_stabilizer_point.follow_focus_point.p1_set_flag = 1;
			}
		}
		
		if( FollowFocus1.CompleteSetP1Flag == 1		/*zoom 外置跟焦器点设置完成,在车板上*/ )
		{
			
		}
		
//		if( FollowFocus2.CompleteSetP1Flag == 1		/*focus 外置跟焦器点设置完成,在相机控制板上*/ )
//		{
//			
//		}
		
	}
}

void preset_point_macro_read_handle(void)
{
		/******************************读取宏组里车上点的数据******************************/
		//点1的数据
		run_stucture.set_p1_flag = point_macro_struct_data[macro_num].car_point.set_p1_flag;
		dolly.p1 = point_macro_struct_data[macro_num].car_point.dolly.p1;
		run_stucture.set_left_flag = point_macro_struct_data[macro_num].car_point.set_p1_flag;	//1点也是限位点
		dolly.pleft = point_macro_struct_data[macro_num].car_point.dolly.p1;	//1点也是限位点
		pan.p1 = point_macro_struct_data[macro_num].car_point.pan.p1;
		titl.p1 = point_macro_struct_data[macro_num].car_point.titl.p1;
		tower.p1 = point_macro_struct_data[macro_num].car_point.tower.p1;
		//点2的数据
		run_stucture.set_p2_flag = point_macro_struct_data[macro_num].car_point.set_p2_flag;
		dolly.p2 = point_macro_struct_data[macro_num].car_point.dolly.p2;
		pan.p2 = point_macro_struct_data[macro_num].car_point.pan.p2;
		titl.p2 = point_macro_struct_data[macro_num].car_point.titl.p2;
		tower.p2 = point_macro_struct_data[macro_num].car_point.tower.p2;
		//点3的数据
		run_stucture.set_p3_flag = point_macro_struct_data[macro_num].car_point.set_p3_flag;
		dolly.p3 = point_macro_struct_data[macro_num].car_point.dolly.p3;
		pan.p3 = point_macro_struct_data[macro_num].car_point.pan.p3;
		titl.p3 = point_macro_struct_data[macro_num].car_point.titl.p3;
		tower.p3 = point_macro_struct_data[macro_num].car_point.tower.p3;
		//点4的数据
		run_stucture.set_p4_flag = point_macro_struct_data[macro_num].car_point.set_p4_flag;
		dolly.p4 = point_macro_struct_data[macro_num].car_point.dolly.p4;
		run_stucture.set_left_flag = point_macro_struct_data[macro_num].car_point.set_p4_flag;	//4点也是限位点
		dolly.pright = point_macro_struct_data[macro_num].car_point.dolly.p4;	//4点也是限位点
		pan.p4 = point_macro_struct_data[macro_num].car_point.pan.p4;
		titl.p4 = point_macro_struct_data[macro_num].car_point.titl.p4;
		tower.p4 = point_macro_struct_data[macro_num].car_point.tower.p4;
		
		if( run_stucture.set_p1_flag == 1 && run_stucture.set_p4_flag == 1)		//1点和4点是限位点
		{
			if (run_stucture.set_left_flag == 1 && run_stucture.set_right_flag == 1)
			{
			}
		}
		
		/******************************读取宏组里大疆稳定器点的数据******************************/
		
		/******************************读取宏组里外置跟焦器点的数据******************************/
}
