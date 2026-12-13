#ifndef Motor_Configuration_H
#define Motor_Configuration_H


#define _2PI 6.28318530719f
#define _sqrt_3 1.7320578f

#define UDC 24.0f
#define TPWM 4249.0f

#define Timer_frequency 20000
#define Timer_Ts (1/(float)Timer_frequency)

/* 24 V 直流母线的台架初值，需按驱动板和电源允许范围复核。 */
#define VBUS_UV_TRIP_V        22.0f //欠压保护
#define VBUS_OV_TRIP_V        26.0f //过压保护
#define VBUS_START_MIN_V      22.5f //运行时候的下阈值
#define VBUS_START_MAX_V      25.5f //运行时候的上阈值
#define VBUS_STABLE_TICKS     (Timer_frequency / 10)  /* 22.5V到25.5V连续 100 ms */

#define Encoder_Line 16384

#define Motor_pn 10 //电机极对数

#define Current_Pid_dt 0.00005f
#define Speed_Pid_dt 0.001f//速度环和位置环运行时间
#endif
