#ifndef	__PID_H
#define	__PID_H
#include "stm32f10x.h"

typedef struct
{
    float KP;
    float KI;
    float KD;
    float DT;
    float Integral_UpperLimit;  // 积分限幅
    float Integral_LowerLimit;
} PID_Para_t;

typedef struct 
{
    // VAR：运行状态，每个周期更新
    float SP;             // VAR_INPUT：由外环通过PID_SetSP()写入

    float Error_Previous;
    float Error_Integral;
    float Error;
    
    float Output;

    uint8_t is_first;  // 第一次调用标志
} PID_State_t;

typedef enum
{
    PARA_KP,
    PARA_KI,
    PARA_KD,
    PARA_ILIM,          // 积分限幅
} Control_Field_t;


void  PID_Init(PID_Para_t* para, float kp, float ki, float kd, float upper, float lower, float dt);

void  PID_SetSP(PID_State_t* state, float sp);

void  PID_Update(PID_State_t* state, PID_Para_t* para, float FB);

float PID_GetOutput(PID_State_t* state);

void  PID_Reset(PID_State_t* state);

uint8_t PID_SetField(PID_Para_t* para, Control_Field_t field, float value);


#endif

