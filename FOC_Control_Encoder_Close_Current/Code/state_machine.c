#include "state_machine.h"
#include "HardWare_Driver.h"
#include "Motor_Configuration.h"


Motor_Typedef MotorSystem;


void Motor_StateMachine_Init(Motor_Typedef *MotorState)
{
  ADC_Init(&MotorState->myadc_control);
  Motor_Udc_TPWM(&MotorState->FOC);
  SpeedControl_Param_Init(&MotorState->Vf_Speed_Control,50,0,0.001f,Timer_Ts);
  Encoder_Para_Init(&MotorState->Encoder_Control,Encoder_Line,0,Motor_pn,3263);
  TdTracker_Init(&MotorState->TdTracker_Uq,0,10,Timer_Ts);
  PID_Init(&MotorState->Pid_control);
  MotorState->Speed_Loop_Active = 0;
  VBUS_Init(&MotorState->VBUS_Control);
  Motor_HardWare_Init();
  //Motor_Udc_TPWM(MotorState->FOC);
}

/* 由 ADC 注入序列完成中断调用。保护只看实测 VBUS，原有 FOC.Udc 保持 24 V。 */
static uint8_t Bus_AllowControl(Motor_Typedef *MotorState)
{
  const float BUS_Now = MotorState->myadc_control.VBUS;
  Pid_Parameter_Typedef *pid = &MotorState->Pid_control;

  /*如果运行过程中超过或低于母线电压阈值，暂停PWM输出*/
  if (MotorState->VBUS_Control.BusState == VBUS_RUNNING)
  {
    if (BUS_Now > VBUS_UV_TRIP_V && BUS_Now < VBUS_OV_TRIP_V) return 1;
    Motor_Disable_PWM();
  }

  /* 等待、校准和故障时均丢弃提前写入的给定，禁止 PI 在无母线时累积。 */
  pid->Current_Target_Id = pid->Current_Target_Iq = 0.0f;
  pid->Current_Integral_Id = pid->Current_Integral_Iq = 0.0f;
  pid->Current_Error_Id = pid->Current_Error_Iq = 0.0f;
  MotorState->Vf_Speed_Control.Target_Speed = 0.0f;
  MotorState->FOC.Vd = MotorState->FOC.Vq = 0.0f;

  /* 故障保持到 MCU 复位，母线回到正常范围也不会自动重启。 */
  if (MotorState->VBUS_Control.BusState == VBUS_UNDERVOLTAGE ||
      MotorState->VBUS_Control.BusState == VBUS_OVERVOLTAGE ||
      MotorState->VBUS_Control.BusState == VBUS_INVALID) return 0;

  if (!(BUS_Now >= 0.0f)) /* 母线电压不满足大于0 */
  {
    MotorState->VBUS_Control.BusState = VBUS_INVALID;
  }
  else if (BUS_Now >= VBUS_OV_TRIP_V)
  {
    MotorState->VBUS_Control.BusState = VBUS_OVERVOLTAGE;
  }
  else if (MotorState->VBUS_Control.BusState == VBUS_WAIT)
  {
    /* 允许电源从 0 V 建立，启动窗口比运行范围窄。 */
    if (BUS_Now < VBUS_START_MIN_V || BUS_Now > VBUS_START_MAX_V)
    {
      MotorState->VBUS_Control.BusStableTicks = 0;
    }
    else if (++MotorState->VBUS_Control.BusStableTicks >= VBUS_STABLE_TICKS)
    {
      MotorState->VBUS_Control.BusState = VBUS_CALIBRATING;
    }
    return 0;
  }
  else if (BUS_Now <= VBUS_UV_TRIP_V)
  {
    MotorState->VBUS_Control.BusState = VBUS_UNDERVOLTAGE;
  }
  else if (MotorState->VBUS_Control.BusState == VBUS_CALIBRATING)
  {
    ADC_CalibrateOffset(&MotorState->myadc_control);
    if (MotorState->myadc_control.OffsetReady)
    {
      Motor_Enable_PWM();
      MotorState->VBUS_Control.BusState = VBUS_RUNNING;
    }
    return 0;
  }
  else
  {
    Motor_Disable_PWM();
    MotorState->VBUS_Control.BusState = VBUS_INVALID;
  }

  MotorState->VBUS_Control.BusTripVoltage = BUS_Now;
  return 0;
}

void Motor_StateMachine_Run(Motor_Typedef *MotorState)
{
  uint32_t Pulse_Data;
  if (!Bus_AllowControl(MotorState)) return;
  Pulse_Data = MT6701_ReadData();
	Encoder_Para_Run(&MotorState->Encoder_Control,Pulse_Data);
  const Encoder_Mode_Typedef encoder_mode = MotorState->Encoder_Mode;
  const uint8_t speed_loop_active = (encoder_mode == Theta_Mode_Encoder);

  /* 进出编码器模式时清除上一轮速度环状态。 */
  if (speed_loop_active != MotorState->Speed_Loop_Active)
  {
    Pid_Parameter_Typedef *pid = &MotorState->Pid_control;
    pid->Current_Kp_Id = 0.079f;
    pid->Current_Ki_Id = 188.0f;
    pid->Current_Kp_Iq = 0.079f;
    pid->Current_Ki_Iq = 188.0f;
    pid->Current_Target_Iq = 0.0f;
    pid->Current_Integral_Id = 0.0f;
    pid->Current_Integral_Iq = 0.0f;
    pid->Speed_Actual = 0.0f;
    pid->Speed_Integral = 0.0f;
    pid->Speed_Error = 0.0f;
    pid->Theta_Change_Flag = 0;
    pid->Speed_Div_Count = 0;
    MotorState->Speed_Loop_Active = speed_loop_active;
  }

  //角度模式选择
  switch (encoder_mode)
  {
  case Theta_Mode_Zero:
    MotorState->FOC.Theta = 0;
    break;
  case Theta_Mode_Vf:
    Vf_SpeedControl_Update(&MotorState->Vf_Speed_Control,&MotorState->FOC.Theta);
    break;
  case Theta_Mode_Encoder:
    MotorState->FOC.Theta = MotorState->Encoder_Control.Theta_e;
    MotorState->Pid_control.Speed_Div_Count++;
    if(MotorState->Pid_control.Speed_Div_Count >= 20)
    {
      MotorState->Pid_control.Speed_Div_Count = 0;
      //Position_PID_RUN(&MotorState->Pid_control,&MotorState->Encoder_Control);
      //Speed_PID_RUN(&MotorState->Pid_control,&MotorState->Encoder_Control);
    }
    break;
  default:
    break;
  }
  ADC_Transform_Value(&MotorState->myadc_control, &MotorState->FOC);
  Clarke_Transform(&MotorState->FOC);
  Park_Transform(&MotorState->FOC);
  Current_PI_Update(&MotorState->Pid_control,&MotorState->FOC);
  Current_PID_RUN(&MotorState->Pid_control,&MotorState->FOC);

  //Vf_SpeedControl_Update(&MotorState->Vf_Speed_Control,&MotorState->FOC.Theta);
//  MotorState->FOC.Vd = 0.0f;
//  MotorState->FOC.Vq = 0.0f;
  //MotorState->FOC.Theta = MotorState->Encoder_Control.Theta_e;
  //MotorState->FOC.Vq = TdTracker_UpDate(&MotorState->TdTracker_Uq,MotorState->TdTracker_Uq.Input);
	Motor_Voltage_Update(&MotorState->FOC);
  Motor_SetPWM(MotorState->FOC.Tcmp_U,MotorState->FOC.Tcmp_V,MotorState->FOC.Tcmp_W);
}
