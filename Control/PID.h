#ifndef	__PID_H
#define	__PID_H
#include "stm32f10x.h"

typedef struct
{
    float KP;
    float KI;
    float KD;
    float DT;
    float Integral_UpperLimit;  // Integral limits
    float Integral_LowerLimit;
} PID_Para_t;

typedef struct 
{
    // VAR
    float SP;             // VAR_INPUT, via PID_SetSP()

    float Error_Previous;
    float Error_Integral;
    float Error;
    
    float Output;

    uint8_t is_first;
} PID_State_t;

typedef enum
{
    PARA_KP,
    PARA_KI,
    PARA_KD,
    PARA_ILIM,          // Integral limit (+-value)
} Control_Field_t;


void  PID_Init(PID_Para_t* para, float kp, float ki, float kd, float upper, float lower, float dt);

void  PID_SetSP(PID_State_t* state, float sp);

void  PID_Update(PID_State_t* state, PID_Para_t* para, float FB);

float PID_GetOutput(PID_State_t* state);

void  PID_Reset(PID_State_t* state);

uint8_t PID_SetField(PID_Para_t* para, Control_Field_t field, float value);


#endif

