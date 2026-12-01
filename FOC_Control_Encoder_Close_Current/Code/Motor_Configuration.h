#ifndef Motor_Configuration_H
#define Motor_Configuration_H


#define _2PI 6.28318530719f
#define _sqrt_3 1.7320578f

#define UDC 24.0f
#define TPWM 4249.0f

#define Timer_frequency 20000
#define Timer_Ts (1/(float)Timer_frequency)

#define Encoder_Line 16384

#define Motor_pn 10 //电机极对数

#define Current_Pid_dt 0.00005f
#define Speed_Pid_dt 0.001f//速度环和位置环运行时间
#endif
