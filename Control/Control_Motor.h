#ifndef	__CONTROL_MOTOR_H
#define	__CONTROL_MOTOR_H
#include "stm32f10x.h"
#include "PID.h"






void Control_Motor_Init(void);

void Control_Motor_Update(void);

void Control_Motor_SetRef(float omega_l, float omega_r);

void Control_Motor_Stop(void);

void Control_Motor_PID_Reset(void);

uint8_t Control_Motor_SetPara(Control_Field_t field, float value);


#endif
