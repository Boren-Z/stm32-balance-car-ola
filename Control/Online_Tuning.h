#ifndef	__ONLINE_TUNING_H
#define	__ONLINE_TUNING_H

#include "stm32f10x.h"

/* 遥测通道数（VOFA+ JustFloat，每通道一个float）
 * 上位机tuner.py里的CHANNELS列表必须与此一致 */
#define TUNING_CHANNEL_NUM   19

// 解析串口收到的命令，主循环每次都调用（非阻塞）
void Online_Tuning_Poll(void);

// 发送一帧遥测（DMA非阻塞），调度层按固定周期调用
void Online_Tuning_SendTelemetry(void);

#endif
