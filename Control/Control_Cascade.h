#ifndef __CONTROL_CASCADE_H
#define __CONTROL_CASCADE_H

#include "stm32f10x.h"
#include "PID.h"

typedef enum
{
    CASCADE_VEL,
    CASCADE_THETA,
    CASCADE_THETADOT,
} Cascade_Loop_t;

typedef struct
{
    float theta_ref;
    float theta_dot_ref;
    float x_dot_ref;
} Cascade_Debug_t;

void    Control_Cascade_Init(void);
float   Control_Cascade_Update(float theta, float theta_dot, float x_dot);
void    Control_Cascade_Reset(void);
void    Control_Cascade_SetSpeed(float speed);
uint8_t Control_Cascade_SetPara(Cascade_Loop_t loop, Control_Field_t field, float value);
void    Control_Cascade_GetDebug(Cascade_Debug_t* out);

#endif
