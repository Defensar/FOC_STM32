#ifndef _PID_H
#define _PID_H

#include "FOC_Algorithm.h"
#include "Encoder.h"
#include "stdint.h"

#define SPEED_FILTER_SAMPLE_COUNT 4

typedef struct 
{
    float Current_Kp_Id;
    float Current_Ki_Id;

    float Current_Kp_Iq;
    float Current_Ki_Iq;

    float Current_Actual_Id;
    float Current_Actual_Iq;
    float Current_Target_Id;
    float Current_Target_Iq;
    float Current_Error_Id;
    float Current_Error_Iq;
    float Current_Integral_Id;
    float Current_Integral_Iq;

    float Speed_Target;  /* 原始机械角速度给定，rad/s */
    float Speed_Actual;
    float Speed_Kp;
    float Speed_Ki;
    float Speed_Integral;
    float Speed_Prev_Theta;
    float Speed_Error;
    uint8_t Theta_Change_Flag;//记录之前的角度
    uint8_t Speed_Div_Count;
    float Speed_Delta_History[SPEED_FILTER_SAMPLE_COUNT];
    uint8_t Speed_Delta_Index;
    uint8_t Speed_Delta_Count;


    float Position_Target;
    float Position_Actual;
    float Position_Error;
    float Position_Kp;
    float Position_Kd;

    
}Pid_Parameter_Typedef;

void PID_Init(Pid_Parameter_Typedef *Pid_Para);
void Current_PI_Update(Pid_Parameter_Typedef *Pid_Para,FOC_Parameter_TypeDef *FOC);
void Current_PID_RUN(Pid_Parameter_Typedef *Pid_Para, FOC_Parameter_TypeDef *FOC, float id_ref, float iq_ref);
uint8_t Speed_Feedback_Update(Pid_Parameter_Typedef *Pid_Para, const Encoder_Typedef *Encoder_Control);
void Speed_PID_RUN(Pid_Parameter_Typedef *Pid_Para, float speed_ref);
void Position_PID_RUN(Pid_Parameter_Typedef *Pid_Para,Encoder_Typedef *Encoder_Control);

#endif
