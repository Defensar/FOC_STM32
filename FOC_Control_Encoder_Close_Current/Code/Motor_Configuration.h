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
#define Current_Pid_dt Timer_Ts
#define Speed_Pid_dt 0.001f//速度环和位置环运行时间
#endif
