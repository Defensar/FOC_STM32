#ifndef HardWare_Driver_H
#define HardWare_Driver_H

#include "stdint.h"

struct Motor;

typedef struct
{
    uint8_t Speed_Loop_Active;  /* 上一控制周期是否启用速度环 */
    uint8_t Vf_Active;  /* 上一控制周期是否为开环强拖 */
    volatile uint8_t Motor_Enable;  /* 就绪时写 1 请求启动，写 0 失能 */
    volatile uint8_t Motor_Fault_Reset;  /* 故障时写 1 请求复位，处理后自动清零 */
    volatile uint8_t Zero_Mode_Current_Loop_Enable;  /* 仅模式 0：1 电流闭环，测试电流环带宽，0 手动 Vd 调零 */
    volatile uint8_t Encoder_Mode_Speed_Loop_Enable;  /* 仅模式 2：0 电流单闭环，1 速度电流双闭环 */
    volatile uint8_t Iq_TD_Enable;  /* 仅模式 2 电流单闭环，1 平滑手动 Iq，0 直接给定 */
    volatile uint8_t Id_TD_Enable;  /* 仅模式 2 电流单闭环，1 平滑手动 Id，0 直接给定 */
    volatile uint8_t Speed_TD_Enable;  /* 仅模式 2 双闭环，1 平滑速度给定，0 直接给定 */
} HardWare_State_Typedef;

void Motor_HardWare_Init(void);
void Motor_Enable_PWM(void);
void Motor_Disable_PWM(void);
void Motor_SetPWM(uint16_t Tcmp_U,uint16_t Tcmp_V,uint16_t Tcmp_W);
void Motor_ResetControl(struct Motor *MotorState);
uint16_t MT6701_ReadData(void);

#endif
