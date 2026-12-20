#ifndef VOFA_H
#define VOFA_H


#include "stdint.h"
#include "string.h"
#include "usbd_cdc_if.h"
/*================== 宏定义 ==================*/
#define data_num  15                    /* I0～I11 原通道，I12 上升时间(ms)，I13 带宽(Hz)，I14 状态 */
#define data_len  (data_num * 4 + 4)     /* 定义发送长度 */


/*================== 结构体 ==================*/
typedef struct 
{
    float Send_Data_Array[data_num];        
    uint8_t Byte_Data_Array[data_len];
    volatile uint32_t Control_Tick;  /* ADC 中断发布的完整样本周期号 */
}VofaSend_TypeDef;


/*================== 变量声明 ==================*/
extern VofaSend_TypeDef VofaSend;


/*================== 函数声明 ==================*/
void Vofa_Capture(void);
void Vofa_Send_Task(void);
void Vofa_Data_Process(void);

#endif
