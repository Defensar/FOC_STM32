#ifndef Motor_Configuration_H
#define Motor_Configuration_H


#define _2PI 6.28318530719f
#define _sqrt_3 1.7320578f

#define UDC 12.0f
#define TPWM 4249.0f

#define Timer_frequency 20000
#define Timer_Ts (1/(float)Timer_frequency)

/* ADC 电流零偏校准参数 */
#define ADC_OFFSET_SETTLE_SAMPLES   32   // 等待采样稳定的次数
#define ADC_OFFSET_AVERAGE_SAMPLES  256  // 零偏取平均的采样次数

/* R005 驱动板三相电流相对增益，C 相为参考。重新拟合前将三项都设为 1.0f。 */
#define ADC_CURRENT_GAIN_A  0.97857156f
#define ADC_CURRENT_GAIN_B  1.00509184f
#define ADC_CURRENT_GAIN_C  1.00000000f

/* 12 V 直流母线的台架初值，需按驱动板和电源允许范围复核。 */
#define VBUS_UV_TRIP_V        10.0f //欠压保护
#define VBUS_OV_TRIP_V        14.0f //过压保护
#define VBUS_START_MIN_V      10.5f //运行时候的下阈值
#define VBUS_START_MAX_V      13.5f //运行时候的上阈值
#define VBUS_STABLE_TICKS     (Timer_frequency / 10)  /* 启动范围内连续 100 ms */

#define Encoder_Line 16384

#define Motor_pn 10 //电机极对数

#define CURRENT_LOOP_BW_HZ 175.0f  /* d、q 轴 PI 设计带宽 */
#define ID_TD_OMEGA_N      24.0f   /* 编码器电流单闭环，Id 给定约 0.2 s 达到阶跃的 95% */
#define IQ_TD_OMEGA_N      24.0f   /* 编码器电流单闭环，Iq 给定约 0.2 s 达到阶跃的 95% */
#define SPEED_TD_OMEGA_N   10.0f   /* 编码器双闭环，速度给定约 0.48 s 达到阶跃的 95% */
#define VQ_TD_OMEGA_N      10.0f

#define Current_Pid_dt Timer_Ts
#define SPEED_LOOP_DIVIDER 20U
#define Speed_Pid_dt (SPEED_LOOP_DIVIDER / (float)Timer_frequency)  /* 测速、速度 TD 和速度 PI 共用周期 */
#endif
