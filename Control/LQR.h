#ifndef	__LQR_H
#define	__LQR_H

#include "stm32f10x.h"


typedef struct 
{
    float K[4];         // [x, v, theta, theta_dot]
    float U_limit;      // m/s^2
} LQR_Para_t;

typedef struct 
{
    float u;            // Target linear acceleration (m/s^2)
} LQR_State_t;



void LQR_Init(LQR_Para_t* para, float u_limit, float K1, float K2, float K3, float K4);

void LQR_Update(LQR_State_t* state, LQR_Para_t* para, float x, float v, float theta, float theta_dot);


float LQR_GetOutput(LQR_State_t* state);

void LQR_Reset(LQR_State_t* state);

#endif
