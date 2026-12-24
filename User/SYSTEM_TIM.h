#ifndef __SYSTEM_TIM_H
#define __SYSTEM_TIM_H
#include "stm32f10x.h"

void     System_Init(void);
uint32_t System_GetTick(void);     
uint64_t System_GetUs(void);       

#endif  //!__SYSTEM_TIM_H

