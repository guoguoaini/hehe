/*
 * @Copyright (c), Te., Co., Ltd:
 * @Author:	 gui
 * @version: v1.0.0
 * @Descripttion:
 * @Date: 2022-03-28 14:45:03
 * @LastEditTime: 2022-04-06 10:49:36
 */

#include "utlis.h"

/******************************************************************************/
void utlisDelay(unsigned int n)
{
	unsigned int i = 0;
	unsigned int j = 0;
	for (i = n; i > 0; i--)
		for (j = n; j > 0; j--)
			;
}
/******************************************************************************/
void *memcpy(void *dst, const void *src, unsigned int len)
{
	void *ret = dst;

	if (NULL == dst || NULL == src)
	{
		return NULL;
	}
	if (dst <= src || (char *)dst >= (char *)src + len)
	{
		//没有内存重叠，从低地址开始复制
		while (len--)
		{
			*(char *)dst = *(char *)src;
			dst = (char *)dst + 1;
			src = (char *)src + 1;
		}
	}
	else
	{
		//有内存重叠，从高地址开始复制
		src = (char *)src + len - 1;
		dst = (char *)dst + len - 1;
		while (len--)
		{
			*(char *)dst = *(char *)src;
			dst = (char *)dst - 1;
			src = (char *)src - 1;
		}
	}
	return ret;
}
/******************************************************************************/
void *memset(void *s, int c, unsigned int n)
{
	const unsigned char uc = c; // unsigned char占1字节，意味着只截取c的后八位
	unsigned char *su;
	for (su = s; 0 < n; ++su, --n)
		*su = uc;
	return s;
}
/******************************************************************************/
double pow(double a,double b)                //***调用的pow函数***//
{
    double c;
    if(b==1)                                //***b==1，a的b次方是a本身***//
    {
        c=a;
    }
    else                                    //***b不为1时，就进行下面的运算***//
    {
        c=a*pow(a,b-1);
    }
    return (c);                             //***把c返回给值result***//
}
//float转char数组，一次转一个
unsigned short int floatTochar(float value/*需要转换的值*/,
    char* cSendBuff/*结果存储的数组*/, int Decimals/*小数位的长度*/)
{
	int i = 1, k = 0;
	int integer = m_abs(value);//整数部分
	int decimal = (m_abs(value) - integer)*pow(10, Decimals);//小数部分
	int temp = integer;
	if (value < 0)cSendBuff[k++] = '-';//如果小于0，加个负号
	while (temp /= 10)
	{
		i*=10;
	}
	while (integer) {
		cSendBuff[k++] = integer / i + '0';
		integer %= i;
		i /= 10;
	}
	if(integer == 0){
		cSendBuff[k++] = '0';
	}
	
	if (Decimals == 0) {	//如果没有小数位，直接返回
		cSendBuff[k++] = '\0';
		return k-1;
	}
	cSendBuff[k++] = '.';    //加小数点
	temp = decimal;
	i = 1;
	while (temp /= 10)
	{
		i *= 10;
	}
	while (decimal) {
		cSendBuff[k++] = decimal / i + '0';
		decimal %= i;
		i /= 10;
	}
	cSendBuff[k++] = '\0';	
	return k-1;
}
/******************************************************************************/
unsigned short int FloatToByte(float value/*需要转换的值*/,
	unsigned char *data,unsigned char len)
{
	unsigned short i=0;  
	float floatVariable = value;   
	unsigned char *pdata = (unsigned char *)&floatVariable;
	for(i=0;i<len;i++)  
	{  
		*(data+i) = *(pdata+i);//float转BYTE
	}  

	return 4;
}
/******************************************************************************/
//加密
unsigned char data_encryption(unsigned char *buf,unsigned short int len,unsigned char *pwd,unsigned char pwdLen)
{
	unsigned int i = 0;
	unsigned char tmp = 0;
	
	return 1;
	
	if(pwdLen<2)return 0;
	for(i = 0; i < len; i++){
		tmp = *(buf+i);
		if((i&0x01) == 0){
			*(buf+i) = (tmp^(*(pwd+0)));
		}else{
			*(buf+i) = (tmp^(*(pwd+1)));
		}
	}
	return 1;
}

//解密
unsigned char data_decryption(unsigned char *buf,unsigned short int len,unsigned char *pwd,unsigned char pwdLen)
{
	unsigned int i = 0;
	unsigned char tmp = 0;
	
	return 1;
	
	if(pwdLen<2)return 0;
	for(i = 0; i < len; i++){
		tmp = *(buf+i);
		if((i&0x01) == 0){
			*(buf+i) = (tmp^(*(pwd+0)));
		}else{
			*(buf+i) = (tmp^(*(pwd+1)));
		}
	}
	return 1;
}
/******************************************************************************/
float ByteToFloat(unsigned char *data,unsigned char len)
{
	float CurrentReceiveData=0;
	unsigned char * px;
	void   *pf;
	int j = 0;
	pf = &CurrentReceiveData;
	
	px = data;
	for(j=0;j<len;j++)
	{
	 *((unsigned char *)pf+j)=*(px+j);
	}
	
	return CurrentReceiveData;
}
/******************************************************************************/
/**
 * @Name:
 * @Description: 冒泡排序
 * @Return:
 * @Date: 2022-04-06 09:17:21
 * @param {int} arr
 * @param {int} len
 */
void bubble_sort(int arr[], int len)
{
	int i, j, temp;
	for (i = 0; i < len - 1; i++)
		for (j = 0; j < len - 1 - i; j++)
			if (arr[j] > arr[j + 1])
			{
				temp = arr[j];
				arr[j] = arr[j + 1];
				arr[j + 1] = temp;
			}
}

/**
 * @Name:
 * @Description: 选择排序
 * @Return:
 * @Date: 2022-04-06 09:21:05
 * @param {int} a
 * @param {int} len
 */
void selection_sort(int a[], int len)
{
	int i, j, temp;

	for (i = 0; i < len - 1; i++)
	{
		int min = i;				  // 记录最小值，第一个元素默认最小
		for (j = i + 1; j < len; j++) // 访问未排序的元素
		{
			if (a[j] < a[min]) // 找到目前最小值
			{
				min = j; // 记录最小值
			}
		}
		if (min != i)
		{
			temp = a[min]; // 交换两个变量
			a[min] = a[i];
			a[i] = temp;
		}
	}
}

/**
 * @Name:
 * @Description: 插入排序
 * @Return:
 * @Date: 2022-04-06 09:24:13
 * @param {int} arr
 * @param {int} len
 */
void insertion_sort(int arr[], int len)
{
	int i, j, temp;
	for (i = 1; i < len; i++)
	{
		temp = arr[i];
		for (j = i; j > 0 && arr[j - 1] > temp; j--)
			arr[j] = arr[j - 1];
		arr[j] = temp;
	}
}

/**
 * @Name:
 * @Description: 希尔排序
 * @Return:
 * @Date: 2022-04-06 09:25:11
 * @param {int} arr
 * @param {int} len
 */
void shell_sort(int arr[], int len)
{
	int gap, i, j;
	int temp;
	for (gap = len >> 1; gap > 0; gap = gap >> 1)
		for (i = gap; i < len; i++)
		{
			temp = arr[i];
			for (j = i - gap; j >= 0 && arr[j] > temp; j -= gap)
				arr[j + gap] = arr[j];
			arr[j + gap] = temp;
		}
}

/**
 * @Name:
 * @Description: 归并排序
 * @Return:
 * @Date: 2022-04-06 09:25:44
 */
void merge_sort_recursive(int arr[], int reg[], int start, int end) {
		int len,mid,start1,start2,end1,end2,k;
    if (start >= end)
        return;
    len = end - start, mid = (len >> 1) + start;
    start1 = start, end1 = mid;
    start2 = mid + 1, end2 = end;
    merge_sort_recursive(arr, reg, start1, end1);
    merge_sort_recursive(arr, reg, start2, end2);
    k = start;
    while (start1 <= end1 && start2 <= end2)
        reg[k++] = arr[start1] < arr[start2] ? arr[start1++] : arr[start2++];
    while (start1 <= end1)
        reg[k++] = arr[start1++];
    while (start2 <= end2)
        reg[k++] = arr[start2++];
    for (k = start; k <= end; k++)
        arr[k] = reg[k];
}
void merge_sort(int arr[], const int len) {
//		int reg[len];
    int reg[0xfff];
    merge_sort_recursive(arr, reg, 0, len - 1);
}

/**
 * @Name:
 * @Description: 快速排序
 * @Return:
 * @Date: 2022-04-06 09:26:18
 */
void swap(int *x, int *y) {
    int t = *x;
    *x = *y;
    *y = t;
}
void quick_sort_recursive(int arr[], int start, int end) {
		int mid,left,right;
    if (start >= end)
        return;
    mid = arr[end];
    left = start, right = end - 1;
    while (left < right) {
        while (arr[left] < mid && left < right)
            left++;
        while (arr[right] >= mid && left < right)
            right--;
        swap(&arr[left], &arr[right]);
    }
    if (arr[left] >= arr[end])
        swap(&arr[left], &arr[end]);
    else
        left++;
    if (left)
        quick_sort_recursive(arr, start, left - 1);
    quick_sort_recursive(arr, left + 1, end);
}
void quick_sort(int arr[], int len) {
    quick_sort_recursive(arr, 0, len - 1);
}


