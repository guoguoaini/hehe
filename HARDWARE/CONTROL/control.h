#ifndef __CONTROL_H
#define __CONTROL_H
#include "sys.h"
#include "delay.h"


//STARTGTIME_ 0317
//	左边为正		dolly.position		右边为负
#define FindMax(a,b)	((a)>=(b)?(a):(b))
#define FindMin(a,b)	((a)<=(b)?(a):(b))
#define	Compare(a,b)	((a)>=(b)?(1):(0))
void InitData(void);
//ENDGTIME_ 0317

void SetPoint(void);//记录点的坐标
void DeletePoint(void);//删除点的坐标
void Car_Auto_Set_Limit_Point(void);
void Process_Go_Point(void);

void Go_Point(long int Point_d, long int Point_x, long int Point_y, long int Point_t);//运行到坐标点

void YG_control(void);//摇杆控制
void YG_dolly_control(void);
void YG_tower_control(void);
void Tower_limit_control(void);
void YG_pan_control(void);
void YG_titl_control(void);
void YG_follow_focus_zoom(void);

void JT_dolly_control(void);
extern uint8_t JtDirection;	//脚踏方向
void  Set_zoom_cntl_focus_speed(void);
void pan_limit_control(void);
void MAX_V_calculation(void);//摇杆控制

u8 Check_v_AD_chuange_1(u16 data,u16 Record_data);//检测数值是否变化

u8 Check_v_AD_chuange_2(u8 data,u8 Record_data);

void Detection_position(void);//检测位置

void	to_and_fro_movement(void);//往返运动

struct	Motor_Control1//电机控制参数
{
  uint8_t		yg_on: 1;			//摇杆控制运行
	uint8_t		dir: 1; 			//方向
	uint8_t		acc: 1;				//加速标志
	uint8_t		dec: 1;				//减速标志
	uint8_t		lead: 1;			//主轴标志
	uint8_t		set: 1;				//需要运行标志
	uint8_t		ON: 1;				//在运行
	uint8_t 	key_on : 1;
	
	uint16_t		RX_V;					//接收的AD速度
	uint16_t		F;
	uint16_t		I_C;				//最大速度对应的加减速次数(目标速度)（I_C与速度成正比）
	uint16_t		Run_I_C;		//当前速度（I_C与速度成正比）
	uint16_t		C_inter_T;	//Current_interrupt_times当前中断次数
	uint16_t		T_inter_T;	//Target interrupt times目标中断次
	
	uint32_t	M_V_MAX;			//根据限速确定最大重装载值
	uint32_t	M_N_MAX;			//当前重装载值
	uint32_t	S_DRC;
	uint32_t	S_MAX_I_C;		//根据距离确定最大速度（I_C与速度成正比）
	uint32_t	V_MAX_I_C;		//根据限速确定最大速度（I_C与速度成正比）
	
	long int		position;		//当前位置
	long int		p1;					//记录位置1
	long int		p2;					//记录位置2
	long int		p3;					//记录位置3
	long int		p4;					//记录位置4
	long int		pleft;			//记录左边限位点位置
	long int		pright;			//记录右边限位点位置
	long int		S;					//距离到目标点的长度
	
	long int	p_DRC;				//减速的位置
	long int	go_p;					//要运行到的位置
	uint32_t	M_max;				//最大重装载值
	
	// STARTGTIME_ 0409	虚拟边界带减速距离停止
	long int Limit_S; //距离到目标点的长度
	uint32_t Limit_S_DRC;
	long int Limit_p_DRC;
	uint16_t Limit_I_C;
	long int Limit_go_p;				//要运行到的位置
	uint8_t LimitPWMFlag;				//停止后启动标志
	uint32_t LimitPWMVlue;				//停止后启动速度
	long int Limit_p_DRC_Dead_zone;		//停止后死区区域
	uint8_t Limit_p_DRC_Dead_zone_Flag; //死区区域标志位,离开死区后取消
	// ENDGTIME_ 0409

	unsigned char KnobZeroFlag;	//低速限制,速度旋钮为零,屏蔽运动
	
};

struct Motor_Control2//-2byte
{
	
	uint8_t		yg_on	: 1;
	uint8_t		dir: 1; 
	uint8_t		acc: 1;
	uint8_t		dec: 1;
	uint8_t		lead: 1;
	uint8_t		set: 1; 
	uint8_t		ON: 1;						//在运行
	uint8_t 	key_on : 1;
	
	uint8_t 	R_limit_flag : 1;
	uint8_t 	L_limit_flag : 1;
	
	uint8_t 	RX_V;
	uint16_t		F;
	uint16_t		I_C;						//最大速度对应的加减速次数(目标速度)
	uint16_t		Run_I_C;
	uint16_t		C_inter_T;			//Current_interrupt_times当前中断次数
	uint16_t		T_inter_T;			//Target interrupt times目标中断次
	uint32_t	M_V_MAX;					//根据限速确定最大重装载值
	uint32_t	M_N_MAX;					//当前重装载值
	uint32_t	S_MAX_I_C;				//根据距离确定最大速度（I_C与速度成正比）
	uint32_t	V_MAX_I_C;				//根据限速确定最大速度（I_C与速度成正比）
	uint32_t	S_DRC;						//加减速的距离
	
	long int		position;		//当前位置
	long int		p1;					//记录位置1
	long int		p2;					//记录位置2
	long int		p3;					//记录位置3
	long int		p4;					//记录位置4
	long int		pmax;				//记录最大位置
	long int		pmin;				//记录最小位置
	long int		S;					//距离到目标点的长度
	long int	p_DRC;				//减速的位置
	long int	go_p;					//要运行到的位置
	uint32_t	M_max;				//最大重装载值
	
	unsigned char KnobZeroFlag;	//低速限制,速度旋钮为零,屏蔽运动
};

struct tower_run_stucture//-2byte
{
	uint8_t		yg_on	: 1;
	uint8_t		dir: 1; 
	uint8_t		acc: 1;
	uint8_t		dec: 1;
	uint8_t		lead: 1;
	uint8_t		set: 1; 
	uint8_t		ON: 1;//在运行
	uint8_t 	key_on : 1;
	
	uint8_t		extension: 1;		//伸到最长标志
	uint8_t		compression: 1;	//缩到最短标志
	uint8_t		resvl2: 1;//
	uint8_t		resvl3: 1;//
	uint8_t		resvl4: 1;//
	uint8_t		resvl5: 1;//
	uint8_t 	resvl6 : 1;//
	uint8_t 	resvl7: 1;
	
	uint8_t 	RX_V;
	uint16_t		F;
	uint16_t		I_C;//最大速度对应的加减速次数(目标速度)
	uint16_t		Run_I_C;//当前运行速度
	uint16_t		C_inter_T;//Current_interrupt_times当前中断次数
	uint16_t		T_inter_T;//Target interrupt times目标中断次
	uint32_t	M_V_MAX;//根据限速确定最大重装载值
	uint32_t	M_N_MAX;//当前重装载值
	uint32_t	S_MAX_I_C;//根据距离确定最大速度（I_C与速度成正比）
	uint32_t	V_MAX_I_C;//根据限速确定最大速度（I_C与速度成正比）
	uint32_t	S_DRC;//加减速的距离
	
	long int		position;		//当前位置
	long int		p1;					//记录位置1
	long int		p2;					//记录位置2
	long int		p3;					//记录位置3
	long int		p4;					//记录位置4
	long int		pmax;				//记录最大位置
	long int		pmin;				//记录最小位置
	long int		S;					//距离到目标点的长度
	long int	p_DRC;				//减速的位置
	long int	go_p;					//要运行到的位置
	uint32_t	M_max;				//最大重装载值
};

struct Motor_run_stucture
{
	uint8_t		set_p1_flag: 1;//已经设置位置1标志
	uint8_t		set_p2_flag: 1;//已经设置位置2标志
	uint8_t		set_p3_flag: 1;//已经设置位置3标志
	uint8_t		set_p4_flag: 1;//已经设置位置4标志
	uint8_t		go_p1_flag: 1;//运行至位置1标志
	uint8_t		go_p2_flag: 1;//运行至位置2标志
	uint8_t		go_p3_flag: 1;//运行至位置3标志
	uint8_t		go_p4_flag: 1;//运行至位置4标志
	
	uint8_t		set_left_flag: 1;	//已经设置最大位置标志
	uint8_t		set_right_flag: 1;	//已经设置最小位置标志
	uint8_t		go_left_flag: 1;		//运行至最大位置标志
	uint8_t		go_right_flag: 1;		//运行至最小位置标志
	uint8_t		At_PLEFT: 1;		
	uint8_t		At_PRIGHT: 1;		
	uint8_t		a: 1;	
	uint8_t		b: 1;	
	
	uint8_t		At_PA: 1;//往返运行标志
	uint8_t		At_PB: 1;//往返运行标志
	uint8_t		At_PC: 1;//往返运行标志
	uint8_t		At_PD: 1;//往返运行标志
	uint8_t		ON: 1;//运行标志
	uint8_t		run_auto: 1;//往返运行标志
	uint8_t 	run_reverse : 1;//自动运行正反向
	uint8_t 	stop_and_run: 1;
	
	uint8_t 	syn_flag: 1;//记录同步标志
	
	uint8_t auto_start_flag;//自动运行到点再启动标志
	uint16_t i_auto_start;//定时器启动计数，到点停止一段时间后继续运行
	unsigned int auto_wait_time;
		
	uint32_t	run_time;//运行时间
		
	struct	//连续自动运行
	{
		unsigned char go_some_one_point;	//运行到某个点,不需要连续运行
		unsigned char point_switch;	//切换点
		unsigned char whether_no_stop;	//是否需要停止
		unsigned char run_no_stop;	//停止标志
		unsigned char boundary_point_1;		//连续运行是边界点记录
		unsigned char boundary_point_2;
		
		unsigned char same_point_1_and_2;
		unsigned char same_point_1_and_3;
		unsigned char same_point_1_and_4;
		unsigned char same_point_2_and_3;
		unsigned char same_point_2_and_4;
		unsigned char same_point_3_and_4;
		
	}synchronous_run;
	
	struct
	{
		unsigned char state;
		unsigned char stop_point;
		unsigned char target_point;
	}syn_stop_point;
	
};

extern	struct	Motor_Control1	dolly;//

extern	struct	tower_run_stucture	tower;

extern	struct	Motor_Control2	pan;
extern	struct	Motor_Control2	titl;
extern  struct	Motor_Control2	roll;
extern  struct	Motor_Control2	follow_focus_zoom;

extern	struct	Motor_run_stucture	run_stucture;

extern uint8_t PanLimitFlag;
extern uint32_t PanLimitPWMVlue;

///////////////////////////////////////////////////////////////////
//切换点
struct Motor_point_switch_struct
{
	unsigned int tick;
	
	unsigned int now_tick;
	unsigned char state;		
	unsigned char point_position_same;	//预置点位置相同
	unsigned int zoom_time;
	unsigned int total_wait_time;
};
extern	struct	Motor_point_switch_struct	point_switch_struct;
void point_switch_command(void);	//切换点指令处理
void point_switch_handle(void); //预置点位置相同时,切换点
void point_switch_(void); //预置点位置相同时,切换点
///////////////////////////////////////////////////////////////////


///////////////////////////////////////////////////////////////////
//不停顿自动运行
void Go_Point_No_Stop(long int *data,unsigned char len);
void find_run_no_stop_boundary_point(void);
void find_near_point(void);
void no_stop_go_point_switch(void);
///////////////////////////////////////////////////////////////////
//dolly 轴限位点
//虚拟边界
typedef struct dolly_limit_point
{
	unsigned char Damping_v;
	unsigned char A_set;	//限位点设置标志
	unsigned char B_set;
	unsigned char A_dec;	//限位区限位标志,用于运行定时器限位使用
	unsigned char B_dec;
	unsigned char A_stop;
	unsigned char B_stop;
	
	long int A_position;	//限位点具体值
	long int B_position;
	long int A_dec_position;	//当前速度减速点
	long int B_dec_position;
	
	unsigned int Limit_I_C;
	unsigned int I_C_;
	unsigned int S_DRC;
	unsigned int I_C_Tmp;
	unsigned int S_DRC_Tmp;
}DOLLY_LIMIT_POINT_STRUCT;
extern DOLLY_LIMIT_POINT_STRUCT dolly_limit_point;
void limit_speed_distance_handle(void);
///////////////////////////////////////////////////////////////////
//限位点
typedef struct limit_point
{
	unsigned char limit_point_A_set;	//限位点设置标志
	unsigned char limit_point_B_set;
	long int limit_point_A;	//限位点具体值
	long int limit_point_B;
	
	long int limit_point_left;	//正向限位点
	long int limit_point_right;	//负向限位点
	unsigned char limit_direction;	//限位方向,正向左边为1,负向右边为2
	
	unsigned int M_N_MAX;	//限位时的速度,反向运行时从该速度启动
}LIMIT_POINT_STRUCT;
extern LIMIT_POINT_STRUCT limit_point_follow_focus_zoom;
///////////////////////////////////////////////////////////////////

#endif

