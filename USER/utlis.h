/*
 * @Copyright (c), Te., Co., Ltd:
 * @Author:		gui
 * @version: v1.0.0
 * @Descripttion:
 * @Date: 2022-03-28 14:45:03
 * @LastEditTime: 2022-04-06 10:49:50
 */
#ifndef _UTLIS_H_
#define _UTLIS_H_

//#include "sys.h"

typedef enum
{
    FALSE = 0,
    TRUE = 1
} bool;

#define NULL 0

#define ByByteToBit(a, b) ((a >> (b - 1)) & 0x01)
#define m_abs(a) (a < 0 ? -a : a)
#define CompareMin(a,b)	((a<=b)?a:b)
#define CompareMax(a,b)	((a>=b)?a:b)
#define m_Sv(a,b) (a <= 0 ? b<=0?-a+-b:-a+b : b<=0?a+-b:a+b )
#define m_distance(a,b) (a <= 0 ? b<=0? a<=b?-a-(-b):-b-(-a) : -a+b : b>=0? a>=b?a-b:b-a : -b+a )

void utlisDelay(unsigned int n); //软件延时,时间复杂度o(n^2)
void *memcpy(void *dst, const void *src, unsigned int len);
void *memset(void *s, int c, unsigned int n);
//float转char数组，一次转一个
unsigned short int floatTochar(float value/*需要转换的值*/,
    char* cSendBuff/*结果存储的数组*/, int Decimals/*小数位的长度*/);
unsigned short int FloatToByte(float value/*需要转换的值*/,unsigned char *data,unsigned char len);
float ByteToFloat(unsigned char *data,unsigned char len);

//数据简单加解密
unsigned char data_encryption(unsigned char *buf,unsigned short int len,unsigned char *pwd,unsigned char pwdLen);//加密
unsigned char data_decryption(unsigned char *buf,unsigned short int len,unsigned char *pwd,unsigned char pwdLen);//解密

void bubble_sort(int arr[], int len);      //冒泡排序
void selection_sort(int a[], int len);     //选择排序
void insertion_sort(int arr[], int len);   //插入排序
void shell_sort(int arr[], int len);       //希尔排序
void merge_sort(int arr[], int len);       //归并排序
void quick_sort(int arr[], const int len); //快速排序

#endif
