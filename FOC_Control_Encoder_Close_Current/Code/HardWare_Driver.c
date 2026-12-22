#include "tim.h"
#include "spi.h"
#include "HardWare_Driver.h"
#include "state_machine.h"

/* CH4 单独由 HAL 启动，保持计数和 ADC 触发。CH1~3 及互补输出一起开关。 */
#define PHASE_CHANNELS (TIM_CCER_CC1E | TIM_CCER_CC1NE | TIM_CCER_CC2E | \
                        TIM_CCER_CC2NE | TIM_CCER_CC3E | TIM_CCER_CC3NE)

void Motor_HardWare_Init(void)
{
  Motor_Disable_PWM();
  if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
}

void Motor_Enable_PWM(void)
{
  SET_BIT(htim1.Instance->CCER, PHASE_CHANNELS);
}

void Motor_Disable_PWM(void)
{
  uint16_t neutral = (uint16_t)(__HAL_TIM_GET_AUTORELOAD(&htim1) / 2U);
  CLEAR_BIT(htim1.Instance->CCER, PHASE_CHANNELS);
  /* 关断后预装相同的比较值，下一次使能不沿用上次的占空比。 */
  Motor_SetPWM(neutral, neutral, neutral);
}

void Motor_SetPWM(uint16_t Tcmp_U,uint16_t Tcmp_V,uint16_t Tcmp_W)
{
  __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_1,Tcmp_U);
  __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_2,Tcmp_V);
  __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_3,Tcmp_W);
  //TIM1->CCR1 = FOC_Parameter->Tcmp_U;
  //TIM1->CCR2 = FOC_Parameter->Tcmp_V;
  //TIM1->CCR3 = FOC_Parameter->Tcmp_W;
}

/* 清除控制给定和运行状态，保留 PI 增益、跟踪器参数、编码器和 ADC 校准值。 */
void Motor_ResetControl(Motor_Typedef *MotorState)
{
  Pid_Parameter_Typedef *Pid_Para = &MotorState->Pid_control;
  Vf_Speed_Control_TypeDef *Vf_Para = &MotorState->Vf_Speed_Control;

  /* 电流环 */
  Pid_Para->Current_Target_Id = Pid_Para->Current_Target_Iq = 0.0f;
  Pid_Para->Current_Integral_Id = Pid_Para->Current_Integral_Iq = 0.0f;
  Pid_Para->Current_Error_Id = Pid_Para->Current_Error_Iq = 0.0f;

  /* 速度环 */
  Pid_Para->Speed_Target = 0.0f;
  Pid_Para->Speed_Integral = 0.0f;
  Pid_Para->Speed_Error = 0.0f;
  Pid_Para->Speed_Actual = 0.0f;
  Pid_Para->Theta_Change_Flag = 0;
  Pid_Para->Speed_Div_Count = 0;

  /* VF 开环 */
  Vf_Para->Target_Speed = 0.0f;
  Vf_Para->Speed_Integrator = 0.0f;
  Vf_Para->Theta_Integrator = 0.0f;
  Vf_Para->Speed = 0.0f;
  Vf_Para->Theta = 0.0f;

  /* TD 跟踪器 */
  TdTracker_Reset(&MotorState->TdTracker_Uq, 0.0f);
  TdTracker_Reset(&MotorState->TdTracker_Id, 0.0f);
  TdTracker_Reset(&MotorState->TdTracker_Iq, 0.0f);
  TdTracker_Reset(&MotorState->TdTracker_Speed, 0.0f);

  /* 输出电压 */
  MotorState->FOC.Vd = 0.0f;
  MotorState->FOC.Vq = 0.0f;
}

uint16_t MT6701_ReadData(void)
{
    uint8_t rx[3] = {0};
    uint8_t tx[3] = {0};
    
    HAL_GPIO_WritePin(GPIOD, GPIO_PIN_2, GPIO_PIN_RESET);
    HAL_SPI_TransmitReceive(&hspi1, tx, rx, 3, 0xffffff);    	
    HAL_GPIO_WritePin(GPIOD, GPIO_PIN_2, GPIO_PIN_SET);  
    return ((rx[0] << 6) | (rx[1] >> 2)) & 0x3FFF;
}
