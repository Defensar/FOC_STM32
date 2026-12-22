#include "TdTracker.h"

/* 同步输入和输出，清除变化率，保留 Omega_n 和 Ts。 */
void TdTracker_Reset(TdTracker_Typedef *TdTracker_para, float Input)
{
    TdTracker_para->Input = Input;
    TdTracker_para->y = Input;
    TdTracker_para->y_dot = 0.0f;
    TdTracker_para->y_ddot = 0.0f;
}

/**
 * @brief 微分跟踪器参数初始化
 * 
 * @param TdTracker_para ：跟踪器结构体指针参数
 * @param Input     ：初始化输入
 * @param Omega_n    ：初始化收敛因子
 * @param Ts    ：步长 
 */
void TdTracker_Init(TdTracker_Typedef *TdTracker_para,float Input,float Omega_n,float Ts)
{
    TdTracker_para->Input = Input;
    TdTracker_para->Omega_n = Omega_n;
    TdTracker_para->Ts = Ts;
    
    TdTracker_para->y = 0.0f;
    TdTracker_para->y_dot = 0.0f;
    TdTracker_para->y_ddot = 0.0f;
}

/**
 * @brief 微分跟踪器周期函数
 * 
 * @param TdTracker_para ：跟踪器结构体指针参数
 * @param u ：阶跃输入u
 * @return 过渡信号y
 */
float TdTracker_UpDate(TdTracker_Typedef *TdTracker_para,float u)
{
    float Factor_1 = u * TdTracker_para->Omega_n * TdTracker_para->Omega_n;
    float Factor_2 = -2 * TdTracker_para->Omega_n * TdTracker_para->y_dot;
    float Factor_3 = -1 * TdTracker_para->Omega_n * TdTracker_para->Omega_n * TdTracker_para->y;

    TdTracker_para->y_ddot = Factor_1 + Factor_2 + Factor_3;

    TdTracker_para->y_dot += TdTracker_para->y_ddot * TdTracker_para->Ts;
    TdTracker_para->y += TdTracker_para->y_dot * TdTracker_para->Ts;

    return TdTracker_para->y;
}

/* Id、Iq 和机械速度共用跟踪算法，各自保存状态和采样周期。 */
static float TdTracker_Reference(TdTracker_Typedef *tracker, float target, uint8_t enabled)
{
    if (enabled == 0)
    {
        /* 直通时同步状态，重新开启 TD 后从当前给定继续跟踪。 */
        TdTracker_Reset(tracker, target);
        return target;
    }

    tracker->Input = target;
    return TdTracker_UpDate(tracker, target);
}

float TdTracker_Id(TdTracker_Typedef *tracker, float id_target, uint8_t enabled)
{
    return TdTracker_Reference(tracker, id_target, enabled);
}

float TdTracker_Iq(TdTracker_Typedef *tracker, float iq_target, uint8_t enabled)
{
    return TdTracker_Reference(tracker, iq_target, enabled);
}

float TdTracker_Speed(TdTracker_Typedef *tracker, float speed_target, uint8_t enabled)
{
    return TdTracker_Reference(tracker, speed_target, enabled);
}
