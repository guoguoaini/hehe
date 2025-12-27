#ifndef _IWDG__H_
#define _IWDG__H_
#include "sys.h"
 
void IWDG_Init(unsigned char prer,unsigned int rlr);

void IWDG_FEED(void);

void WWDG_Init(u8 tr,u8 wr,u32 fprer);
#endif
