
#ifndef __DECODE_H
#define __DECODE_H
#include "sys.h"

//端口定义
#define EC1A GPIO_ReadInputDataBit(GPIOC, GPIO_Pin_4)
#define EC1B GPIO_ReadInputDataBit(GPIOC, GPIO_Pin_5)
#define EC1Z GPIO_ReadInputDataBit(GPIOC, GPIO_Pin_13)

typedef struct decode
{
	int position;
}decode_data_struct;
extern decode_data_struct decode;

void Decode_Init(void); //初始化
void decode_key_handle(void);

#endif
