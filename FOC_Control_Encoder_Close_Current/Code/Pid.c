#include "Pid.h"
#include "FOC_Algorithm.h"
#include "Motor_Configuration.h"
#include "math.h"
#include "Encoder.h"

void PID_Init(Pid_Parameter_Typedef *Pid_Para)
{
    Pid_Para->Current_Kp_Id = 0;
    Pid_Para->Current_Ki_Id = 0;
    Pid_Para->Current_Kp_Iq = 0;
    Pid_Para->Current_Ki_Iq = 0;
    Pid_Para->Speed_Div_Count = 0;
    Pid_Para->Theta_Change_Flag = 0;
    Pid_Para->Speed_Ki = 0;
    Pid_Para->Speed_Kp = 0;
    Pid_Para->Position_Kd = 0;


}

void PID_Set_Para(Pid_Parameter_Typedef *Pid_Para)
{
    Pid_Para->Current_Kp_Id = 0.046f;
    Pid_Para->Current_Ki_Id = 109.0f;
    Pid_Para->Current_Kp_Iq = 0.046f;
    Pid_Para->Current_Ki_Iq = 109.0f;
    //0.62 1
    Pid_Para->Speed_Div_Count = 0;
    Pid_Para->Theta_Change_Flag = 0;
    Pid_Para->Speed_Ki = 0;
    Pid_Para->Speed_Kp = 0;
    Pid_Para->Position_Kd = 0;


}

void Current_PI_Update(Pid_Parameter_Typedef *Pid_Para,FOC_Parameter_TypeDef *FOC)
{
    Pid_Para->Current_Actual_Id = FOC->Id;
    Pid_Para->Current_Actual_Iq = FOC->Iq;
}

void Current_PID_RUN(Pid_Parameter_Typedef *Pid_Para,FOC_Parameter_TypeDef *FOC)
{
    Pid_Para->Current_Error_Id = Pid_Para->Current_Target_Id - Pid_Para->Current_Actual_Id;//比例 A
    Pid_Para->Current_Integral_Id += Pid_Para->Current_Ki_Id * Pid_Para->Current_Error_Id * Current_Pid_dt;//积分 V
    FOC->Vd = Pid_Para->Current_Kp_Id * Pid_Para->Current_Error_Id + Pid_Para->Current_Integral_Id;

    Pid_Para->Current_Error_Iq = Pid_Para->Current_Target_Iq - Pid_Para->Current_Actual_Iq;//比例 A
    Pid_Para->Current_Integral_Iq += Pid_Para->Current_Ki_Iq * Pid_Para->Current_Error_Iq * Current_Pid_dt;//积分 V
    FOC->Vq = Pid_Para->Current_Kp_Iq * Pid_Para->Current_Error_Iq + Pid_Para->Current_Integral_Iq;

    /* 记住 PI 请求的电压，再计算母线允许的最大幅值。 */
    const float vd_request = FOC->Vd;
    const float vq_request = FOC->Vq;
    const float voltage_limit = 0.95f * FOC->Udc / sqrtf(3.0f);
    const float magnitude_sq = vd_request * vd_request + vq_request * vq_request;

    if (magnitude_sq > voltage_limit * voltage_limit)//电压输出限幅
    {
        const float scale = voltage_limit / sqrtf(magnitude_sq);
        const float tracking_time = 0.001f;  /* 示例反算时间常数，单位 s */
        const float correction = Current_Pid_dt / tracking_time;

        FOC->Vd = vd_request * scale;
        FOC->Vq = vq_request * scale;

        if (Pid_Para->Current_Ki_Id > 0.0f)
        {
            Pid_Para->Current_Integral_Id += correction * (FOC->Vd - vd_request);
        }
        if (Pid_Para->Current_Ki_Iq > 0.0f)
        {
            Pid_Para->Current_Integral_Iq += correction * (FOC->Vq - vq_request);
        }
    }

}

void Speed_PID_RUN(Pid_Parameter_Typedef *Pid_Para,Encoder_Typedef *Encoder_Control)
{
    /*编码器计算角度变化*/
    if(Pid_Para->Theta_Change_Flag == 0)
    {
        Pid_Para->Speed_Prev_Theta = Encoder_Control->Theta;
        Pid_Para->Speed_Delta_Index = 0;
        Pid_Para->Speed_Delta_Count = 0;
        Pid_Para->Theta_Change_Flag = 1;
        return;
    }
    float Theta_Change = Encoder_Control->Theta - Pid_Para->Speed_Prev_Theta;
    Pid_Para->Speed_Prev_Theta = Encoder_Control->Theta;
    if(Theta_Change > 0.5f * _2PI)
    {
        Theta_Change -= _2PI;
    }
    else if(Theta_Change < -0.5f * _2PI)
    {
        Theta_Change += _2PI;
    }
    /* 用最近 4 拍的角度增量估算速度，启动时按有效样本数计算。 */
    Pid_Para->Speed_Delta_History[Pid_Para->Speed_Delta_Index] = Theta_Change;
    Pid_Para->Speed_Delta_Index = (Pid_Para->Speed_Delta_Index + 1) % SPEED_FILTER_SAMPLE_COUNT;
    if (Pid_Para->Speed_Delta_Count < SPEED_FILTER_SAMPLE_COUNT)
    {
        Pid_Para->Speed_Delta_Count++;
    }

    float theta_sum = 0.0f;
    for (uint8_t i = 0; i < Pid_Para->Speed_Delta_Count; i++)
    {
        theta_sum += Pid_Para->Speed_Delta_History[i];
    }
    Pid_Para->Speed_Actual = theta_sum / (Pid_Para->Speed_Delta_Count * Speed_Pid_dt);

    /*PI控制*/
    Pid_Para->Speed_Error = Pid_Para->Speed_Target - Pid_Para->Speed_Actual;
    //Pid_Para->Speed_Integral += Pid_Para->Speed_Ki * Pid_Para->Speed_Error * dt;

    const float Iq_Max = 3.0f;
    const float Integral_Max = Iq_Max;//单独限制积分
    float Integral_Next = Pid_Para->Speed_Integral + Pid_Para->Speed_Ki * Pid_Para->Speed_Error * Speed_Pid_dt;

    if(Integral_Next > Integral_Max)
    {
        Integral_Next = Integral_Max;
    }
    else if(Integral_Next < -Integral_Max)
    {
        Integral_Next = -Integral_Max;
    }

    float Iq_Request = Pid_Para->Speed_Kp * Pid_Para->Speed_Error + Integral_Next;

    const float Integral_Change = Integral_Next - Pid_Para->Speed_Integral;
    
    /*积分饱和判断*/
    if (!((Iq_Request > Iq_Max && Integral_Change > 0.0f) ||
          (Iq_Request < -Iq_Max && Integral_Change < 0.0f)))
    {
        Pid_Para->Speed_Integral = Integral_Next;
    }

    /*总限幅*/
    if(Iq_Request > Iq_Max)
    {
        Iq_Request = Iq_Max;
    }
    else if(Iq_Request < -Iq_Max)
    {
        Iq_Request = -Iq_Max;
    }

    Pid_Para->Current_Target_Iq = Iq_Request;


}
//Iq_Max和Speed_Max放到外面
void Position_PID_RUN(Pid_Parameter_Typedef *Pid_Para,Encoder_Typedef *Encoder_Control)
{
    /* 将目标角度归一化到 [0, 2π)，单位为 rad。 */
    float target = Pid_Para->Position_Target;
    if (target < 0.0f || target >= _2PI)
    {
        target = fmodf(target, _2PI);
        if (target < 0.0f)
        {
            target += _2PI;
        }
    }

    /* 误差沿最短路径计算。 */
    Pid_Para->Position_Error = target - Encoder_Control->Theta;
    if (Pid_Para->Position_Error > 0.5f * _2PI)
    {
        Pid_Para->Position_Error -= _2PI;
    }
    else if (Pid_Para->Position_Error < -0.5f * _2PI)
    {
        Pid_Para->Position_Error += _2PI;
    }
    Pid_Para->Speed_Target = Pid_Para->Position_Error * Pid_Para->Position_Kp;

    const float Speed_Max = 1.5f;
    if(Pid_Para->Speed_Target > Speed_Max)
    {
        Pid_Para->Speed_Target = Speed_Max;
    }
    else if(Pid_Para->Speed_Target < -Speed_Max)
    {
        Pid_Para->Speed_Target = -Speed_Max;
    }

}
