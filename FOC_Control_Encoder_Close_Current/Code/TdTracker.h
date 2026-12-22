#ifndef TdTracker_H
#define TdTracker_H

#include <stdint.h>

typedef struct TdTracker
{
    float Input;
    float Omega_n;
    float Ts;

    float y;
    float y_dot;
    float y_ddot;


}TdTracker_Typedef;

void TdTracker_Init(TdTracker_Typedef *TdTracker_para,float Input,float Omega_n,float Ts);
void TdTracker_Reset(TdTracker_Typedef *tracker, float value);
float TdTracker_UpDate(TdTracker_Typedef *TdTracker_para,float u);
float TdTracker_Id(TdTracker_Typedef *tracker, float id_target, uint8_t enabled);
float TdTracker_Iq(TdTracker_Typedef *tracker, float iq_target, uint8_t enabled);
float TdTracker_Speed(TdTracker_Typedef *tracker, float speed_target, uint8_t enabled);

#endif
