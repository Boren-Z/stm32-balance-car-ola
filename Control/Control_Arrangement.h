#ifndef	__CONTROL_ARRANGEMENT_H
#define	__CONTROL_ARRANGEMENT_H

#include "stm32f10x.h"
#include "PID.h"

void Control_Init(void);

void Control_Update(void);

void Control_SetMoveSpeed(float speed);


void Control_Reset(void);

/* Online tuning interface */
typedef enum
{
    LOOP_VELOCITY,      
    LOOP_THETA,         
    LOOP_THETADOT,      
    LOOP_MOTOR,         
    LOOP_TURN,          
} Control_Loop_t;


typedef struct
{
    float theta_ref;        
    float theta_dot_ref;    
    float x_dot;            
    float x_dot_ref;        
    float omega_ref;        
    uint8_t enabled;        // 0 off, 1 running, 2 armed
    float x;
    float v;
    float acc_ref;
    uint8_t mode;
    float yaw;
    float omega_diff;
} Control_Debug_t;



uint8_t Control_SetMode(uint8_t mode);

uint8_t Control_SetPara(Control_Loop_t loop, Control_Field_t field, float value);

uint8_t Control_SetOmegaLimit(float limit);


uint8_t Control_SetPitchZero(float zero_deg);

void Control_SetEnable(uint8_t enable);

void Control_GetDebug(Control_Debug_t* out);

#endif


