#ifndef HardWare_Driver_H
#define HardWare_Driver_H

#include "stdint.h"
#include "Pid.h"
#include "FOC_Algorithm.h"

void Motor_HardWare_Init(void);
void Motor_Enable_PWM(void);
void Motor_Disable_PWM(void);
void Motor_SetPWM(uint16_t Tcmp_U,uint16_t Tcmp_V,uint16_t Tcmp_W);
void Motor_ClearControl(Pid_Parameter_Typedef *Pid_Para, Vf_Speed_Control_TypeDef *Vf_Para);
uint16_t MT6701_ReadData(void);

#endif
