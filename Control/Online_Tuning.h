#ifndef	__ONLINE_TUNING_H
#define	__ONLINE_TUNING_H

#include "stm32f10x.h"

/* Must match CHANNELS in tuner.py */
#define TUNING_CHANNEL_NUM   19

void Online_Tuning_Poll(void);

void Online_Tuning_SendTelemetry(void);

#endif
