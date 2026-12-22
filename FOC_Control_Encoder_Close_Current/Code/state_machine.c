#include "state_machine.h"
#include "HardWare_Driver.h"
#include "Motor_Configuration.h"


Motor_Typedef MotorSystem;


void Motor_StateMachine_Init(Motor_Typedef *MotorState)
{
  MotorState->HardWare_State.Motor_Enable = 0;
  MotorState->HardWare_State.Motor_Fault_Reset = 0;
  MotorState->HardWare_State.Zero_Mode_Current_Loop_Enable = 1;
  MotorState->HardWare_State.Encoder_Mode_Speed_Loop_Enable = 1;
  MotorState->HardWare_State.Id_TD_Enable = 1;
  MotorState->HardWare_State.Iq_TD_Enable = 1;
  MotorState->HardWare_State.Speed_TD_Enable = 1;
  ADC_Init(&MotorState->myadc_control);
  Motor_Udc_TPWM(&MotorState->FOC);
  SpeedControl_Param_Init(&MotorState->Vf_Speed_Control,50,0,0.001f,Timer_Ts);
  Encoder_Para_Init(&MotorState->Encoder_Control,Encoder_Line,0,Motor_pn,3263);
  TdTracker_Init(&MotorState->TdTracker_Uq,0,VQ_TD_OMEGA_N,Timer_Ts);
  TdTracker_Init(&MotorState->TdTracker_Id, 0.0f, ID_TD_OMEGA_N, Current_Pid_dt);
  TdTracker_Init(&MotorState->TdTracker_Iq, 0.0f, IQ_TD_OMEGA_N, Current_Pid_dt);
  TdTracker_Init(&MotorState->TdTracker_Speed, 0.0f, SPEED_TD_OMEGA_N, Speed_Pid_dt);
  PID_Init(&MotorState->Pid_control);
  MotorState->Encoder_Mode = Theta_Mode_Zero;
  MotorState->FOC.Theta = 0.0f;
  MotorState->HardWare_State.Speed_Loop_Active = 0;
  MotorState->HardWare_State.Vf_Active = 0;
  VBUS_Init(&MotorState->VBUS_Control);
  Motor_HardWare_Init();
  //Motor_Udc_TPWM(MotorState->FOC);
}

/* 故障复位、上电等待和手动使能共用同一个启动电压范围。 */
static uint8_t Bus_InStartRange(float BUS_Now)
{
  return BUS_Now >= VBUS_START_MIN_V && BUS_Now <= VBUS_START_MAX_V;
}

/* 由 ADC 注入序列完成中断调用。保护只看实测 VBUS，FOC.Udc 取配置值。 */
static uint8_t Bus_AllowControl(Motor_Typedef *MotorState)
{
  const float BUS_Now = MotorState->myadc_control.VBUS;
  const uint8_t reset_request = MotorState->HardWare_State.Motor_Fault_Reset;

  /* 请求只在本次中断有效。就绪时同时收到复位和使能，保持失能。 */
  if (reset_request != 0)
  {
    MotorState->HardWare_State.Motor_Fault_Reset = 0;
    if (MotorState->VBUS_Control.BusState == VBUS_READY)
    {
      MotorState->HardWare_State.Motor_Enable = 0;
    }
  }

  /* 就绪或运行时母线越限，先关断三相输出。 */
  if (MotorState->VBUS_Control.BusState == VBUS_RUNNING || MotorState->VBUS_Control.BusState == VBUS_READY)
  {
    if (BUS_Now > VBUS_UV_TRIP_V && BUS_Now < VBUS_OV_TRIP_V)
    {
      return 1;
    }
    Motor_Disable_PWM();
  }
  /* 清零前保留使能请求，避免同一拍同时复位和使能。 */
  const uint8_t enable_request = MotorState->HardWare_State.Motor_Enable;
  MotorState->HardWare_State.Motor_Enable = 0;
  /* 等待、校准和故障时均丢弃提前写入的给定，禁止 PI 在无母线时累积。 */
  Motor_ResetControl(MotorState);

  /* 仅允许手动清除已锁定的故障。复位后重新等待母线稳定并校准零偏。 */
  if (MotorState->VBUS_Control.BusState == VBUS_UNDERVOLTAGE ||
      MotorState->VBUS_Control.BusState == VBUS_OVERVOLTAGE ||
      MotorState->VBUS_Control.BusState == VBUS_INVALID)
  {
    if (reset_request == 1 && enable_request == 0 && Bus_InStartRange(BUS_Now))
    {
      Motor_Disable_PWM();
      ADC_ResetOffset(&MotorState->myadc_control);
      VBUS_Init(&MotorState->VBUS_Control);
    }
    return 0;
  }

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
    if (!Bus_InStartRange(BUS_Now))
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
      MotorState->VBUS_Control.BusState = VBUS_READY;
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

/* READY 和 RUNNING 共用反馈计算，Current_PI_Update 只更新实测 Id、Iq。 */
static void Motor_UpdateCurrentFeedback(Motor_Typedef *MotorState)
{
  ADC_Transform_Value(&MotorState->myadc_control, &MotorState->FOC);
  Clarke_Transform(&MotorState->FOC);
  Park_Transform(&MotorState->FOC);
  Current_PI_Update(&MotorState->Pid_control, &MotorState->FOC);
}

void Motor_StateMachine_Run(Motor_Typedef *MotorState)
{
  /* 模式 0 和模式 2 都可以只运行电流环，需单独记录角度来源。 */
  static uint8_t previous_zero_align_active = 0;
  static uint8_t previous_encoder_active = 0;
  uint32_t Pulse_Data;
  /* 本拍若提前返回，不能沿用上次的限幅标志。 */
  MotorState->FOC.Voltage_Limit_Flag = 0;
  if (!Bus_AllowControl(MotorState)) return;

  /* 手动失能：关闭三相输出并清除控制量，保留已完成的零偏校准。 */
  if (MotorState->VBUS_Control.BusState == VBUS_RUNNING &&
      MotorState->HardWare_State.Motor_Enable != 1)
  {
    Motor_Disable_PWM();
    MotorState->HardWare_State.Motor_Enable = 0;
    Motor_ResetControl(MotorState);
    MotorState->VBUS_Control.BusState = VBUS_READY;
    return;
  }

  Pulse_Data = MT6701_ReadData();
  Encoder_Para_Run(&MotorState->Encoder_Control,Pulse_Data);
  const Encoder_Mode_Typedef encoder_mode = MotorState->Encoder_Mode;
  const uint8_t encoder_active = (encoder_mode == Theta_Mode_Encoder);
  const uint8_t speed_loop_active = (encoder_active &&
                                    MotorState->HardWare_State.Encoder_Mode_Speed_Loop_Enable != 0);
  const uint8_t vf_active = (encoder_mode == Theta_Mode_Vf);
  const uint8_t zero_align_active = (encoder_mode == Theta_Mode_Zero &&
                                    MotorState->HardWare_State.Zero_Mode_Current_Loop_Enable == 0);

  /* 就绪时继续采样，不推进 VF 角度、速度环或电流 PI。 */
  if (MotorState->VBUS_Control.BusState == VBUS_READY)
  {
    const float BUS_Now = MotorState->myadc_control.VBUS;
    if (encoder_active)
    {
      MotorState->FOC.Theta = MotorState->Encoder_Control.Theta_e;
    }
    else
    {
      MotorState->FOC.Theta = 0.0f;
    }
    Motor_UpdateCurrentFeedback(MotorState);

    /* 先检查原始给定，再清零，避免把非零给定误判为允许启动。 */
    const uint8_t can_enable =
        MotorState->HardWare_State.Motor_Enable == 1 &&
        MotorState->myadc_control.OffsetReady == 1 &&
        Bus_InStartRange(BUS_Now) &&
        (encoder_mode == Theta_Mode_Zero || encoder_mode == Theta_Mode_Vf ||
         encoder_mode == Theta_Mode_Encoder) &&
        MotorState->Pid_control.Current_Target_Id == 0.0f &&
        MotorState->Pid_control.Current_Target_Iq == 0.0f &&
        MotorState->Pid_control.Speed_Target == 0.0f &&
        MotorState->TdTracker_Uq.Input == 0.0f &&
        MotorState->Vf_Speed_Control.Target_Speed == 0.0f;

    Motor_ResetControl(MotorState);

    if (can_enable)
    {
      MotorState->HardWare_State.Vf_Active = vf_active;
      MotorState->HardWare_State.Speed_Loop_Active = speed_loop_active;
      previous_encoder_active = encoder_active;
      previous_zero_align_active = zero_align_active;
      Motor_Enable_PWM();
      MotorState->VBUS_Control.BusState = VBUS_RUNNING;
    }
    else
    {
      MotorState->HardWare_State.Motor_Enable = 0;
    }
    /* 使能当拍保留三相中点占空比，下一拍再执行控制。 */
    return;
  }

  /* 角度来源或控制环切换时清除旧给定和积分，避免手动 Iq 与速度环输出互相沿用。 */
  if (vf_active != MotorState->HardWare_State.Vf_Active ||
      encoder_active != previous_encoder_active ||
      speed_loop_active != MotorState->HardWare_State.Speed_Loop_Active ||
      zero_align_active != previous_zero_align_active)
  {
    Motor_ResetControl(MotorState);
    MotorState->HardWare_State.Vf_Active = vf_active;
    MotorState->HardWare_State.Speed_Loop_Active = speed_loop_active;
    previous_encoder_active = encoder_active;
    previous_zero_align_active = zero_align_active;
  }

  //角度模式选择
  switch (encoder_mode)
  {
  case Theta_Mode_Zero:
    MotorState->FOC.Theta = 0.0f;
    if (zero_align_active)
    {
      /* 编码器调零：运行后手动写入 FOC.Vd，固定电角度 0，禁止 q 轴输出。 */
      MotorState->FOC.Vq = 0.0f;
    }
    break;
  case Theta_Mode_Vf:
    /* 开环强拖：电角速度和 Vq 独立给定，零速时仍跟踪电压。 */
    Vf_SpeedControl_Update(&MotorState->Vf_Speed_Control,&MotorState->FOC.Theta);
    MotorState->FOC.Vq = TdTracker_UpDate(&MotorState->TdTracker_Uq, MotorState->TdTracker_Uq.Input);
    break;
  case Theta_Mode_Encoder:
    MotorState->FOC.Theta = MotorState->Encoder_Control.Theta_e;
    /* 单闭环保留手动 Iq，双闭环按速度环周期平滑速度给定，速度 PI 直接输出 Iq。 */
    if (speed_loop_active)
    {
      MotorState->Pid_control.Speed_Div_Count++;
      if (MotorState->Pid_control.Speed_Div_Count >= SPEED_LOOP_DIVIDER)
      {
        MotorState->Pid_control.Speed_Div_Count = 0;
        //Position_PID_RUN(&MotorState->Pid_control,&MotorState->Encoder_Control);
        if (Speed_Feedback_Update(&MotorState->Pid_control, &MotorState->Encoder_Control))
        {
          const float speed_ref = TdTracker_Speed(&MotorState->TdTracker_Speed,
                                                  MotorState->Pid_control.Speed_Target,
                                                  MotorState->HardWare_State.Speed_TD_Enable);
          Speed_PID_RUN(&MotorState->Pid_control, speed_ref);
        }
      }
    }
    break;
  default:
    break;
  }
  Motor_UpdateCurrentFeedback(MotorState);
  /* VF 和调零模式仅观测电流，保留各自的开环电压。 */
  if (!vf_active && !zero_align_active)
  {
    /* 仅在编码器电流单闭环平滑 Id、Iq，保留两轴原始给定。 */
    float Id_TdInput = MotorState->Pid_control.Current_Target_Id;
    float Iq_TdInput = MotorState->Pid_control.Current_Target_Iq;
    if (encoder_active && !speed_loop_active)
    {
      Id_TdInput = TdTracker_Id(&MotorState->TdTracker_Id, Id_TdInput, MotorState->HardWare_State.Id_TD_Enable);
      Iq_TdInput = TdTracker_Iq(&MotorState->TdTracker_Iq, Iq_TdInput, MotorState->HardWare_State.Iq_TD_Enable);
    }
    Current_PID_RUN(&MotorState->Pid_control, &MotorState->FOC, Id_TdInput, Iq_TdInput);
  }
  Motor_Voltage_Update(&MotorState->FOC);
  Motor_SetPWM(MotorState->FOC.Tcmp_U,MotorState->FOC.Tcmp_V,MotorState->FOC.Tcmp_W);
}
