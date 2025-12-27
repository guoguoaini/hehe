
#ifndef __ADDR_ENTRY_DEVICE_H
#define __ADDR_ENTRY_DEVICE_H
#include "sys.h"

#define 	STARTGTIME_0706 		(1)

typedef struct 
{
	unsigned int tick;
	unsigned int time;
	unsigned char state;
	unsigned char timeout;	//超时没收到数据,把地址切换回0x01
	
	unsigned char RxBuf[32];
	unsigned char TxBuf[32];
	
}ADDR_ENTRY_DATA;

extern ADDR_ENTRY_DATA	device_switch_data;

void Addr_Entry_Device_Data_Copy(unsigned char *Buf,unsigned int len);
void Addr_Entry_Device_Handle(void);

#endif


