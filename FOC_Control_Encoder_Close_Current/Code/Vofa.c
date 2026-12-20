/*==============================================================================
 * Vofa+配置文件
 *============================================================================*/
#include "headfile.h"

extern USBD_HandleTypeDef hUsbDeviceFS;

/* Vofa发送结构体实例 */
VofaSend_TypeDef VofaSend;

/* 固定 0° 手动 Iq 上升阶跃。所有时间均按 ADC 控制周期计算，与 USB 帧率无关。 */
#define IQ_PRE_COUNT    (Timer_frequency / 1000U)  /* 给定变化前 1 ms */
#define IQ_END_TICK     (Timer_frequency / 100U)   /* 从第 0 拍记录至 10 ms */
#define IQ_TAIL_COUNT   (Timer_frequency / 500U)   /* 末尾 2 ms 估计终值 */

typedef enum
{
    IQ_BAD_RESPONSE = -2,  /* 幅度不足、未稳定或没有找到交点 */
    IQ_ABORTED = -1,       /* 前置条件不满足、限幅或采集中断 */
    IQ_WAIT = 0,
    IQ_RECORDING = 1,
    IQ_VALID = 2,
    IQ_TIME_ONLY = 3       /* 波形不宜按一阶系统换算带宽 */
} IqRiseStatus;

static struct
{
    float before[IQ_PRE_COUNT];
    float sample[IQ_END_TICK + 1U];
    uint16_t cursor, pre_count, count;
    float last_target, step;
    uint32_t start_position;
    uint8_t moved;
    float rise_ms, bandwidth_hz;
    IqRiseStatus status;
    volatile uint8_t pending;  /* 1 时主循环独占整段记录，ISR 不再改写 */
} iq_rise;

/* 中断只记录样本，绝不修改给定。结果保持到下一次上升阶跃。 */
static void IqRise_Capture(float target, float actual)
{
    const float previous = iq_rise.last_target;
    const uint32_t position = MotorSystem.Encoder_Control.Pulse_Data;
    const uint8_t running = MotorSystem.VBUS_Control.BusState == VBUS_RUNNING &&
                            MotorSystem.Encoder_Mode == Theta_Mode_Zero &&
                            MotorSystem.HardWare_State.Zero_Mode_Current_Loop_Enable != 0;
    const uint8_t eligible = running && MotorSystem.Pid_control.Current_Target_Id == 0.0f &&
                             !MotorSystem.FOC.Voltage_Limit_Flag;
    iq_rise.last_target = target;
    if (iq_rise.pending)
    {
        return;
    }
    __DMB();

    if (iq_rise.status == IQ_RECORDING && (!eligible || target != previous))
    {
        iq_rise.status = IQ_ABORTED;
    }
    else if (running && target > previous)
    {
        iq_rise.status = (eligible && iq_rise.pre_count == IQ_PRE_COUNT) ? IQ_RECORDING : IQ_ABORTED;
        iq_rise.step = target - previous;
        iq_rise.start_position = position;
        iq_rise.moved = 0U;
        iq_rise.count = 0U;
    }
    if (!eligible || target != previous)
    {
        iq_rise.pre_count = 0U;
    }

    if (iq_rise.status == IQ_RECORDING)
    {
        /* 处理编码器 0/16383 回绕。超过 4 个计数，仅报告上升时间。 */
        uint32_t delta = (position + Encoder_Line - iq_rise.start_position) % Encoder_Line;
        if (delta > 4U && delta < Encoder_Line - 4U)
        {
            iq_rise.moved = 1U;
        }
        iq_rise.sample[iq_rise.count++] = actual;
        if (iq_rise.count > IQ_END_TICK)
        {
            __DMB();
            iq_rise.pending = 1U;
        }
    }
    else if (eligible && target == previous)
    {
        iq_rise.before[iq_rise.cursor] = actual;
        iq_rise.cursor = (iq_rise.cursor + 1U) % IQ_PRE_COUNT;
        if (iq_rise.pre_count < IQ_PRE_COUNT)
        {
            iq_rise.pre_count++;
        }
    }
}

static float IqRise_Mean(const float *samples, uint16_t count)
{
    float sum = 0.0f;
    for (uint16_t i = 0; i < count; i++)
    {
        sum += samples[i];
    }
    return sum / count;
}

/* 交点之后再确认一拍，排除单点毛刺。两个实际采样点之间做线性插值。 */
static float IqRise_Crossing(float level)
{
    const float *s = iq_rise.sample;
    for (uint16_t i = 1; i < IQ_END_TICK; i++)
    {
        if (s[i - 1] < level && s[i] >= level && s[i + 1] >= level)
        {
            return (i - 1U) + (level - s[i - 1]) / (s[i] - s[i - 1]);
        }
    }
    return -1.0f;
}

static IqRiseStatus IqRise_Analyze(void)
{
    const float *tail = &iq_rise.sample[IQ_END_TICK + 1U - IQ_TAIL_COUNT];
    const float start = IqRise_Mean(iq_rise.before, IQ_PRE_COUNT);
    const float end = IqRise_Mean(tail, IQ_TAIL_COUNT);
    const float span = end - start;
    const float half_end = IqRise_Mean(tail, IQ_TAIL_COUNT / 2U);

    /* 不把微小噪声、仍在爬升的尾段或严重跟踪误差当作稳态阶跃。 */
    if (!(span >= 0.2f) || fabsf(span - iq_rise.step) > 0.2f * iq_rise.step ||
        fabsf(half_end - end) > 0.025f * span)
    {
        return IQ_BAD_RESPONSE;
    }

    const float t10 = IqRise_Crossing(start + 0.1f * span);
    const float t90 = IqRise_Crossing(start + 0.9f * span);
    if (t10 < 0.0f || t90 <= t10)
    {
        return IQ_BAD_RESPONSE;
    }
    iq_rise.rise_ms = (t90 - t10) * (1000.0f / Timer_frequency);

    /* 转子移动、时间分辨率不足、基线不稳、明显超调或回落时不估算带宽。 */
    if (iq_rise.moved || t90 - t10 < 4.0f)
    {
        return IQ_TIME_ONLY;
    }
    for (uint16_t i = 0; i < IQ_PRE_COUNT; i++)
    {
        if (fabsf(iq_rise.before[i] - start) > 0.1f * span)
        {
            return IQ_TIME_ONLY;
        }
    }
    const float low = end - 0.15f * span;
    for (uint16_t i = (uint16_t)t90 + 1U; i <= IQ_END_TICK; i++)
    {
        if (iq_rise.sample[i] > end + 0.1f * span ||
            (iq_rise.sample[i - 1U] < low && iq_rise.sample[i] < low))
        {
            return IQ_TIME_ONLY;
        }
    }

    /* 一阶近似：ln(9) / (2π) / tr，tr 单位换算为 ms。 */
    iq_rise.bandwidth_hz = 349.69915f / iq_rise.rise_ms;
    return IQ_VALID;
}

static void IqRise_Process(void)
{
    if (iq_rise.pending)
    {
        __DMB();
        iq_rise.status = IqRise_Analyze();
        __DMB();
        iq_rise.pending = 0U;
    }
}

/* ADC1 中断末尾只采集一拍数据，不在中断内发送 USB。 */
void Vofa_Capture(void)
{
    const uint32_t tick = VofaSend.Control_Tick + 1U;

    VofaSend.Send_Data_Array[0] = MotorSystem.Pid_control.Current_Target_Iq;
    VofaSend.Send_Data_Array[1] = MotorSystem.Pid_control.Current_Actual_Iq;
    /* 单精度可精确表示低 24 位，I2 从 16777215 回到 0。 */
    VofaSend.Send_Data_Array[2] = (float)(tick & 0x00FFFFFFU);
    VofaSend.Send_Data_Array[3] = MotorSystem.Pid_control.Current_Actual_Id;
    VofaSend.Send_Data_Array[4] = MotorSystem.FOC.Vd;  /* d 轴输出电压，单位 V */
    VofaSend.Send_Data_Array[5] = MotorSystem.FOC.Vq;
    VofaSend.Send_Data_Array[6] = MotorSystem.myadc_control.VBUS;
    VofaSend.Send_Data_Array[7] = MotorSystem.myadc_control.Ia;
    VofaSend.Send_Data_Array[8] = MotorSystem.myadc_control.Ib;
    VofaSend.Send_Data_Array[9] = MotorSystem.myadc_control.Ic;
    VofaSend.Send_Data_Array[10] = (float)MotorSystem.Encoder_Control.Pulse_Data;

    /* I11：-1 未运行，0 运行未限幅，1 运行且电压限幅。 */
    if (MotorSystem.VBUS_Control.BusState == VBUS_RUNNING)
    {
        VofaSend.Send_Data_Array[11] = (float)MotorSystem.FOC.Voltage_Limit_Flag;
    }
    else
    {
        VofaSend.Send_Data_Array[11] = -1.0f;
    }

    IqRise_Capture(VofaSend.Send_Data_Array[0], VofaSend.Send_Data_Array[1]);
    const IqRiseStatus status = iq_rise.pending ? IQ_RECORDING : iq_rise.status;
    VofaSend.Send_Data_Array[12] = (status == IQ_VALID || status == IQ_TIME_ONLY) ? iq_rise.rise_ms : 0.0f;
    VofaSend.Send_Data_Array[13] = (status == IQ_VALID) ? iq_rise.bandwidth_hz : 0.0f;
    VofaSend.Send_Data_Array[14] = (float)status;

    /* 其他可选观测量 */
//    VofaSend.Send_Data_Array[0] = MotorSystem.FOC.Theta;
//	  VofaSend.Send_Data_Array[1] = MotorSystem.Encoder_Control.Theta;
    //VofaSend.Send_Data_Array[1] = MotorSystem.Encoder_Control.Pulse_Data;
//	  VofaSend.Send_Data_Array[0] = MotorSystem.FOC.Vq;
//    VofaSend.Send_Data_Array[1] = MotorSystem.TdTracker_Uq.Input;
//    VofaSend.Send_Data_Array[2] = MotorSystem.Vf_Speed_Control.Speed;
//  	VofaSend.Send_Data_Array[3] = MotorSystem.Vf_Speed_Control.Theta;
	  
	  
//    VofaSend.Send_Data_Array[3] = MotorSystem.FOC.Vu;
//    VofaSend.Send_Data_Array[4] = MotorSystem.FOC.Vv;
//    VofaSend.Send_Data_Array[5] = MotorSystem.FOC.Vw;
//    VofaSend.Send_Data_Array[6] = MotorSystem.FOC.Vu_mode;
//    VofaSend.Send_Data_Array[7] = MotorSystem.FOC.Vv_mode;
//    VofaSend.Send_Data_Array[8] = MotorSystem.FOC.Vw_mode;

//    VofaSend.Send_Data_Array[0] = MotorSystem.myadc_control.Ia_Raw;
//	  VofaSend.Send_Data_Array[1] = MotorSystem.myadc_control.Ib_Raw;
//    VofaSend.Send_Data_Array[2] = MotorSystem.myadc_control.Ic_Raw;
//  	VofaSend.Send_Data_Array[3] = MotorSystem.myadc_control.Va_Raw;
//    VofaSend.Send_Data_Array[4] = MotorSystem.myadc_control.Vb_Raw;
//    VofaSend.Send_Data_Array[5] = MotorSystem.myadc_control.Vc_Raw;
//    VofaSend.Send_Data_Array[2] =MotorSystem.myadc_control.Ic;
//		VofaSend.Send_Data_Array[3] = MotorSystem.FOC.IBeta;
//  	VofaSend.Send_Data_Array[3] = MotorSystem.myadc_control.Va;
//    VofaSend.Send_Data_Array[4] = MotorSystem.myadc_control.Vb;
//    VofaSend.Send_Data_Array[5] = MotorSystem.myadc_control.Vc;
//	VofaSend.Send_Data_Array[7] = MotorSystem.Pid_control.Speed_Actual;
//	VofaSend.Send_Data_Array[8] = MotorSystem.Pid_control.Speed_Target;
//    VofaSend.Send_Data_Array[9] = MotorSystem.Pid_control.Position_Error;

    /* 发布完整样本后，主循环才能看到新的周期号。 */
    __DMB();
    VofaSend.Control_Tick = tick;
}

/* 主循环只发送最新完整的一帧，USB 忙时不覆盖在途缓冲区。 */
void Vofa_Send_Task(void)
{
    static uint32_t last_sent_tick;
    /* 即使 USB 未连接或忙，也要处理完成的阶跃并释放缓冲区。 */
    IqRise_Process();
    const uint32_t tick = VofaSend.Control_Tick;
    USBD_CDC_HandleTypeDef *cdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;

    if (tick == last_sent_tick || hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED ||
        cdc == NULL || cdc->TxState != 0U)
    {
        return;
    }

    __DMB();
    Vofa_Data_Process();
    __DMB();
    /* 复制期间若被 ADC 中断更新，丢弃这份副本，下次再取。 */
    if (tick != VofaSend.Control_Tick)
    {
        return;
    }

    if (CDC_Transmit_FS(VofaSend.Byte_Data_Array, data_len) == USBD_OK)
    {
        last_sent_tick = tick;
    }
}

/**
 * @brief Vofa+数据处理函数
 * @param  无
 * @return 无
 */
void Vofa_Data_Process(void)
{
    /* 通过拷贝将浮点数据转换成单字节数据 */
    memcpy(VofaSend.Byte_Data_Array,VofaSend.Send_Data_Array,sizeof(VofaSend.Send_Data_Array));
    /* 填补通信协议的帧尾 */
    VofaSend.Byte_Data_Array[data_len - 4] = 0x00;
    VofaSend.Byte_Data_Array[data_len - 3] = 0x00;
    VofaSend.Byte_Data_Array[data_len - 2] = 0x80;
    VofaSend.Byte_Data_Array[data_len - 1] = 0x7f;
}
