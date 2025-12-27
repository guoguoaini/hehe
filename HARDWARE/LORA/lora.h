/*
 * @Copyright (c), Te., Co., Ltd: XZ
 * @Author: zdl(jodelin)
 * @version: v1
 * @Descripttion: 
 * @Date: 2021-07-07 16:59:14
 * @LastEditTime: 2021-07-14 17:00:40
 */
#ifndef _LORA_H_
#define _LORA_H_
#include "sys.h"
/*
//特殊指令
#define AT "AT\r\n"   //测试AT指令
#define ATI "ATI\r\n" //版本信息
#define ATJ "+++"     //进入AT配置模式
#define ATT "ATT\r\n" //退出AT配置模式
#define ATZ "ATZ\r\n" //恢复默认参数
#define ATR "ATR\r\n" //软件复位命令
#define ATH "ATH\r\n" //帮助指令
//查询指令
#define ATC_CFG "AT+CFG?\r\n"     //查询接收配置参数.
#define ATC_ID "AT+ID?\r\n"       //查询设备ID/16位（0022DC6B0C552475）
#define ATC_CSQ "AT+CSQ?\r\n"     //查询无线接收信号质量
#define ATC_AK "AT+AK?\r\n"       //查询密钥
#define ATC_ADDR "AT+ADDR?\r\n"   //查询单播地址
#define ATC_MADDR "AT+MADDR?\r\n" //查询组播地址
#define ATC_SYNC "AT+SYNC?\r\n"   //查询同步字配置
#define ATC_POW "AT+POW?\r\n"     //查询发射功率
#define ATC_BW "AT+BW?\r\n"       //查询带宽
#define ATC_CR "AT+CR?\r\n"       //查询编码率
#define ATC_CRC "AT+CRC?\r\n"     //查询无线CRC开关
#define ATC_TFREQ "AT+TFREQ?\r\n" //查询发射频点
#define ATC_RFREQ "AT+RFREQ?\r\n" //查询接收频点
#define ATC_FREQA "AT+FREQA?\r\n" //查询网关 A通道起始频点
#define ATC_FREQB "AT+FREQB?\r\n" //查询网关 B通道起始频点
#define ATC_TSF "AT+TSF?\r\n"     //查询发射扩频因子
#define ATC_RSF "AT+RSF?\r\n"     //查询接收扩频因子
//设置指令
#define ATS_NET "AT+NET="     //设置网络模式
#define ATS_AK "AT+AK="       //设置AES秘钥
#define ATS_ADDR "AT+ADDR="   //设置单播地址.
#define ATS_MADDR "AT+MADDR=" //设置组播地址
#define ATS_MODE "AT+MODE="   //设置调制方式
#define ATS_TPREM "AT+TPREM=" //设置前导码
#define ATS_RPREM "AT+RPREM=" //设置前导码
#define ATS_LDR "AT+LDR="     //设置低速率优化
#define ATS_SYNC "AT+SYNC="   //设置同步字
#define ATS_POW "AT+POW="     //设置发送功率
#define ATS_BW "AT+BW="       //设置带宽
#define ATS_CR "AT+CR="       //设置编码速率
#define ATS_TFREQ "AT+TFREQ=" //设置发送频率.
#define ATS_RFREQ "AT+RFREQ=" //设置接收频点
#define ATS_FREQA "AT+FREQA=" //设置通道A起始频点
#define ATS_FREQB "AT+FREQB=" //设置通道B起始频点
#define ATS_TSF "AT+TSF="     //设置发送扩频因子
#define ATS_RSF "AT+RSF="     //设置接收扩频因子
#define ATS_TIQ "AT+TIQ="     //设置发送载波反转
#define ATS_RIQ "AT+RIQ="     //设置接收载波反转
#define ATS_SIP "AT+SIP="     //设置序号及协议功能
#define ATS_ACK "AT+ACK="     //设置模块应答开关
#define ATS_BRATE "AT+BRATE=" //设置串口波特率
#define ATS_PAR "AT+PAR="     //设置串口奇偶校验
#define ATS_TYPE "AT+TYPE="   //设置基站数据格式
#define ATS_TYPE "AT+TYPE="   //设置终端特殊配置
#define ATS_TX "AT+TX="       //设置发送数据.
#define ATS_RX "AT+RX="       //设置接收测试
#define ATS_LCP "AT+LCP="     //设置链路检测周期
#define ATS_LFT "AT+LFT="     //设置存活周期
#define ATS_LAT "AT+LAT="     //设置纬度
#define ATS_LGT "AT+LGT="     //设置经度
#define ATS_EL "AT+EL="       //设置休眠时间
#define ATS_PARAM "AT+PARAM=" //设置扩展参数
#define ATS_CMD "AT+CMD="     //扩展命令
#define ATS_TFIX "AT+TFIX="   //固定发送长度
#define ATS_RFIX "AT+RFIX="   //固定接收长度
#define ATS_FNB "AT+FNB="     //退避策略
#define ATS_RXW "AT+RXW="     //接收窗口时间
//AT指令错误代码
#define ER00 "ER00" //语法错误
#define ER01 "ER01" //参数错误
#define ER02 "ER02" //执行失败
#define ER03 "ER03" //信道忙
#define ER04 "ER04" //长度错误
#define ER05 "ER05" //保存失败
#define ER06 "ER06" //缓冲区满
#define ER07 "ER07" //发送超时
#define ER08 "ER08" //命令不支持
#define ER09 "ER09" //不可读
*/
typedef struct lora
{
    unsigned char head; //0xA5
    unsigned char addr; //0x00 主机 ；0~255
    unsigned char dlen; //数据长度
    struct        //-3byte
    {
        unsigned char is_set_PA : 1;
        unsigned char is_set_PB : 1;
        unsigned char is_set_PC : 1;
        unsigned char is_set_PD : 1;
        unsigned char is_reset_PA : 1;
        unsigned char is_reset_PB : 1;
        unsigned char is_reset_PC : 1;
        unsigned char is_reset_PD : 1;
			
        unsigned char is_run_PA : 1;
        unsigned char is_run_PB : 1;
        unsigned char is_run_PC : 1;
        unsigned char is_run_PD : 1;
        unsigned char run_auto : 1;
        unsigned char syn_flag : 1;//synchronization,云台同步标志
        unsigned char iris_auto : 1;
        unsigned char focus_auto : 1;
		
    } key;
    struct //-4byte
    {
		unsigned char iris;       //光圈
		unsigned char iris_H;
		unsigned char focus;      //聚焦
		unsigned char focus_H;
    } decode;
    struct //-2byte
    {
		unsigned char REC : 1;
		unsigned char POWER : 1;
		unsigned char focus_auto : 1;
		unsigned char focus_dir: 1;
		unsigned char focus : 4;

		unsigned char midpoint : 1;
		unsigned char tracking : 1;
		unsigned char iris_auto : 1;
		unsigned char iris_dir : 1;
		unsigned char iris : 4;
    } decode2;
    struct //ad发送值  -13byte
    {
		unsigned char dolly;
		unsigned char pan;
		unsigned char titl;
		unsigned char tower;
		unsigned char  roll;
		unsigned char zoom;
		unsigned char v_dolly_h;
		unsigned char v_dolly_L;
		unsigned char v_pan;
		unsigned char v_titl;
		unsigned char v_tower;
		unsigned char  v_roll;
		unsigned char v_zoom;
    } ad_val;
		
		unsigned char is_set_PLEFT : 1;		//MAX
		unsigned char is_set_PRIGHT : 1;		//MIN
		unsigned char is_reset_PLEFT : 1;
		unsigned char is_reset_PRIGHT : 1;
		unsigned char is_run_PLEFT : 1;		
		unsigned char is_run_PRIGHT : 1;
		unsigned char is_JtLeft : 1;				//脚踏开关,两位,10往左,01往右,00不操作
		unsigned char is_JtRight : 1;				//脚踏开关
		
		unsigned char camera_take_picture : 1;
		unsigned char camera_autofocus : 1;
		unsigned char camera_stabilizer_dormancy : 1;
		unsigned char dji_ronin_follow_mode : 2;		//大疆稳定器跟随模式
		unsigned char tmp : 3;
		
		unsigned char car_camera_state;
		unsigned char follow_focus_target_point;
		unsigned char follow_focus_go_point_time[4];
		
} lora_rxdata_type_t;

typedef struct txlora		//10byte
{
    unsigned char head; //0xA5
    unsigned char addr; //0x00 主机 ；0~255
    unsigned char dlen; //数据长度
    struct        //-3byte
    {
		unsigned char is_set_PA : 1;
		unsigned char is_set_PB : 1;
		unsigned char is_set_PC : 1;
		unsigned char is_set_PD : 1;
		unsigned char is_reset_PA : 1;
		unsigned char is_reset_PB : 1;
		unsigned char is_reset_PC : 1;

		unsigned char is_reset_PD : 1;
		unsigned char is_run_PA : 1;
		unsigned char is_run_PB : 1;
		unsigned char is_run_PC : 1;
		unsigned char is_run_PD : 1;
		unsigned char run_auto : 1;
		unsigned char syn_flag : 1;//synchronization,云台同步标志
		unsigned char iris_auto : 1;
		unsigned char focus_auto : 1;

		unsigned char is_set_PLEFT : 1;		//灯状态反馈
		unsigned char is_set_PRIGHT : 1;
		unsigned char is_reset_PLEFT : 1;
		unsigned char is_reset_PRIGHT : 1;
		unsigned char is_run_PLEFT : 1;
		unsigned char is_run_PRIGHT : 1;
		unsigned char REC_led : 1;
		unsigned char B : 1;
     } key;
	
    struct //-3byte
    {
		unsigned char Already_set_PA : 1;	// is_seted_PA
		unsigned char Already_set_PB : 1;	// is_seted_PB
		unsigned char Already_set_PC : 1;	// is_seted_PC
		unsigned char Already_set_PD : 1;	// is_seted_PD
		unsigned char At_PA : 1;
		unsigned char At_PB : 1;
		unsigned char At_PC : 1;
		unsigned char At_PD : 1;

		unsigned char run_outo : 1;
//		unsigned char run_stop : 1;
		unsigned char tracking : 1;			
		unsigned char is_on_running : 1;
		unsigned char focus_auto : 1;
		unsigned char iris_auto : 1;
		unsigned char REC : 1;
		unsigned char POWER : 1;
		unsigned char midpoint : 1;

			
		unsigned char Already_set_PLEFT : 1;	// is_seted_PLEFT
		unsigned char Already_set_PRIGHT : 1;	// is_seted_PRIGHT
		unsigned char At_PLEFT : 1;
		unsigned char At_PRIGHT : 1;
		unsigned char camera_take_picture : 1;
		unsigned char camera_autofocus : 1;	
		unsigned char camera_stabilizer_dormancy : 1;		
		unsigned char camera_stabilizer_dormancy_led : 1;
	} decode;		//对应控制器端的func
		
		unsigned char back_tmp;
		unsigned char car_camera_state;
		unsigned char follow_focus_target_point;
		unsigned char follow_focus_go_point_time[4];

		unsigned char checksum; //校验码,-1byte
} lora_txdata_type_t;


struct RX_val
{
	unsigned char dolly;//车
	unsigned char a_dolly;//车
	unsigned char pan;//球机
	unsigned char titl;//球机
	unsigned char pan2;//2轴云台
	unsigned char titl2;//2轴云台
	unsigned char tower;
	unsigned char zoom;
	unsigned short int v_dolly;
	unsigned char v_pan;//球机
	unsigned char v_titl;//球机
	unsigned char v_pan2;//2轴云台
	unsigned char v_titl2;//2轴云台
	unsigned char v_roll;
	unsigned char v_tower;
	unsigned char v_zoom;
	unsigned char iris;       //光圈
  unsigned char focus;      //聚焦
	
	struct
	{
		unsigned char zoom;
		unsigned char v_zoom;
	}follow_focus;	//外置跟焦器
	
}	;

struct UE155_information
{
	unsigned char focus_auto;//是否自动
	unsigned char iris_auto;//是否自动
	unsigned char position;//云台位置
	unsigned char	run_time;//云台运行时间
	unsigned char	go_point_flag;//云台需要运行标志
	
	unsigned char	tx_stop_422_flag;//422已经有一个参数在发送,和一个在等待发送
	unsigned char	i_stop_422_flag;//422已经有一个参数在发送,和一个在等待发送
	
	unsigned char	going_point_flag;//422已经有一个参数在发送,和一个在等待发送
	unsigned int	i_going_point_flag;//422已经有一个参数在发送,和一个在等待发送
	
	unsigned char	read_flge;
	unsigned char	read_flge1;
	unsigned char	read_flge2;
	unsigned char	read_flge3;
	unsigned char	read_flge4;
	unsigned char	check_position;
	unsigned char	ON_position_flge;//1代表在A点，2代表在B点，3代表在C点，4代表在D点，0代表不在点上
	unsigned char	stop_flage;//ACR_BYTE0_ADDRESS
	
	
	unsigned short int	i_Check_wiring;//球机检测计数
	unsigned char Check_wiring : 1;//检测是否连接标志
	unsigned char On_off  : 1;	//球机是否连接
	unsigned char resvl1 	: 1;//检测是否连接标志
	unsigned char resvl2  : 1;//球机是否连接
	unsigned char resvl3 	: 1;//检测是否连接标志
	unsigned char resvl4 	: 1;//球机是否连接
	unsigned char resvl5 	: 1;//检测是否连接标志
	unsigned char resvl6  : 1;//球机是否连接
};
typedef struct lora_reg_cfg
{
	unsigned char 	Config_Lora_TX_Date[32];//发送数据的数组
	unsigned char		Reg_Comm_Flag;//为1是Lora内部寄存器通讯的标志，为0是Lora模块之间通讯
	unsigned char		Config_Flag;//配置成功为1，否则为0
	unsigned char  	RS485_Communication_Flag;//只要通信成功，置1
	unsigned char  	Lora_Communication_Flag;//只要通信成功，置1
	unsigned char   Uart_send_done; //发送完成标志位
	unsigned char		Config_Gpio_Check_Falg;
	unsigned char   Lora_Change_Mode;//Lora_Change_Mode=0默认为E28模块，Lora_Change_Mode=1为E22模块868频率，Lora_Change_Mode=2为E22模块915频率
	unsigned char 	is_send_done;
	
	unsigned char 	RS485_LED_FLASH;
	unsigned char 	Lora_LED_FLASH;
	
	unsigned char AUX;
	unsigned int tick;
	unsigned char init_ok;
	/////////////////////////
	//切换地址
	struct{
		unsigned char addh;
		unsigned char addl;
		unsigned char netid;
		unsigned short frequency_band;
		unsigned char value;
		
		unsigned char state;
		unsigned int tick;
	}change_address;
	/////////////////////////
	
} lora_reg_cfg_type_t;
extern lora_reg_cfg_type_t lora_reg;

extern lora_rxdata_type_t	lora_data_rx;

extern lora_txdata_type_t lora_data_tx;

extern  struct	RX_val	Record_data;

extern  struct	UE155_information	UE155;
extern u8 wait_rec_done;
//STARTGTIME_ 0322

#define Lora_M0_set	GPIO_SetBits(GPIOC, GPIO_Pin_1)
#define Lora_M0_clr	GPIO_ResetBits(GPIOC, GPIO_Pin_1)

#define Lora_M1_set	GPIO_SetBits(GPIOC, GPIO_Pin_0)
#define Lora_M1_clr	GPIO_ResetBits(GPIOC, GPIO_Pin_0)

#define Lora_E22_M0_set	GPIO_SetBits(GPIOB, GPIO_Pin_7)
#define Lora_E22_M0_clr	GPIO_ResetBits(GPIOB, GPIO_Pin_7)

#define Lora_E22_M1_set	GPIO_SetBits(GPIOB, GPIO_Pin_9)
#define Lora_E22_M1_clr	GPIO_ResetBits(GPIOB, GPIO_Pin_9)

#define Lora_E28_M0_set	GPIO_SetBits(GPIOC, GPIO_Pin_1)
#define Lora_E28_M0_clr	GPIO_ResetBits(GPIOC, GPIO_Pin_1)

#define Lora_E28_M1_set	GPIO_SetBits(GPIOC, GPIO_Pin_0)
#define Lora_E28_M1_clr	GPIO_ResetBits(GPIOC, GPIO_Pin_0)

void lora_E28_init(unsigned int baudrate);
void lora_E28_baudrate_Change(unsigned int baudrate);

void lora_E22_GPIO_init(void);
void lora_E28_GPIO_init(void);
void lora_E22_init(unsigned int baudrate);
void Chcek_switch_Fre(void);	//判断按键选择不同模式
void lora_GPIO_init(void);
void lora_init(uint32_t baudrate);
unsigned char Frequency_Hopping_Module_Init(void);
void LOAR_DMA_tx(uint8_t *data,uint16_t size);  //DMA发送数据
unsigned char lora_check_locat(unsigned char *check_dat);
unsigned char Config_Lora_Fre(uint16_t Fre,uint8_t rate);
void check_dip_switch_fre(void);	//拨码开关切换频段或地址
void lora_address_change_handle(void);	//频段或地址改变后修改模块参数

void check_use_uart(void);		//切换数据传输方式	1:使用串口6		2:使用串口1
extern unsigned char SendDataMode;		//串口3: SendDataMode = 1; 串口6: SendDataMode = 2;	
void loar_data_tx_packet(void);
extern unsigned short int Lora_RX;
extern u8	LoraTxBuf[64];
extern u8	LoraRxBuf[0xFF];
extern void  Sent_Uart_Err(unsigned char err_dat,unsigned char temp,unsigned char temp1);

extern u8	v_pan_max,v_titl_max,v_zoom_max;
extern u8 rs485_recv_done,lora_recv_done,zhuanTxBuf[64];
//指示灯
void led_display_handle(void);

////////////分包接收
typedef struct package_struct
{
	unsigned char state;
	unsigned char package_buf[64];
	unsigned char package_buf_len;
}package_receive;
extern package_receive package_receive_data;

unsigned char package_receive_handle(void *d,unsigned char l);
////////////

#endif

