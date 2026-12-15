#ifndef state_machine_H
#define state_machine_H


#include "Foc_Algorithm.h"
#include "Encoder.h"
#include "TdTracker.h"
#include "myadc.h"
#include "Pid.h"



typedef struct 
{
  Encoder_Mode_Typedef Encoder_Mode;
  FOC_Parameter_TypeDef FOC;
  Vf_Speed_Control_TypeDef Vf_Speed_Control;
  Encoder_Typedef Encoder_Control;
  TdTracker_Typedef TdTracker_Uq;
  myadc_Typedef myadc_control;
  Pid_Parameter_Typedef Pid_control;
  uint8_t Speed_Loop_Active;
  VBUS_Parameter_Typedef VBUS_Control;
  volatile uint8_t Motor_Enable;  /* 就绪时写 1 请求启动，写 0 失能 */
  volatile uint8_t Motor_Fault_Reset;  /* 故障时写 1 请求复位，处理后自动清零 */
}Motor_Typedef;

void Motor_StateMachine_Init(Motor_Typedef *MotorState);
void Motor_StateMachine_Run(Motor_Typedef *MotorState);


extern Motor_Typedef MotorSystem;


#endif
