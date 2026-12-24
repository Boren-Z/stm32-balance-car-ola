#ifndef	__TASK_MANAGER_H
#define	__TASK_MANAGER_H
#include "stm32f10x.h"

/* System states */
typedef	enum{
    SYS_IDLE,
    SYS_CHECK,
    SYS_STARTUP,
    SYS_BALANCE,
    SYS_SLEEP,
} SYS_Event; 


void Task_Manager_Run(void);

void Task_Manager_SetEvent(SYS_Event event);


#endif	//!__TASK_MANAGER_H

