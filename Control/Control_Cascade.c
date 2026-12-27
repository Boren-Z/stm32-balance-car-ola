#include "stm32f10x.h"
#include "Control_Cascade.h"
#include "PID.h"
#include "SYSTEM_TIM.h"
#include <math.h>

#define THETA_REF_LIMIT     (10.0f * 3.1415926f / 180.0f)   // rad

static PID_Para_t  Para_Velocity;
static PID_State_t State_Velocity;

static PID_Para_t  Para_Theta;
static PID_State_t State_Theta;

static PID_Para_t  Para_ThetaDot;
static PID_State_t State_ThetaDot;

/**
  * @brief  [Control] Initialize the velocity, pitch and pitch-rate loops.
  * @param  None
  * @retval None
  */
void Control_Cascade_Init(void)
{
    PID_Init(&Para_Velocity,    6.0f,  3.0f,  0.0f, 0.5f,   -0.5f,   0.005f);

    PID_Init(&Para_Theta,       4.0f,  1.0f,  0.0f, 0.2f,   -0.2f,   0.005f);

    PID_Init(&Para_ThetaDot,    20.0f, 0.0f,  0.0f, 125.7f, -125.7f, 0.005f);
}

/**
  * @brief  [Control] Cascade PID step: velocity -> pitch -> pitch rate.
  * @param  theta: pitch (rad)
  * @param  theta_dot: pitch rate (rad/s)
  * @param  x_dot: centre-of-mass speed (m/s)
  * @retval Target linear acceleration (m/s^2)
  */
float Control_Cascade_Update(float theta, float theta_dot, float x_dot)
{
    static const float g  = 9.8f;
    static const float lp = 0.062f;     // m

    // Velocity loop to target pitch
    static uint32_t Last_Velocity_Tick = 0;
    uint32_t now = System_GetTick();
    if(now - Last_Velocity_Tick >= 5)
    {
        Last_Velocity_Tick = now;

        PID_Update(&State_Velocity, &Para_Velocity, x_dot);

        float theta_ref = atanf(PID_GetOutput(&State_Velocity) / g);

        // Pitfall: wind-up pushed the target pitch out of reach and the car fell
        if(theta_ref >  THETA_REF_LIMIT) theta_ref =  THETA_REF_LIMIT;
        if(theta_ref < -THETA_REF_LIMIT) theta_ref = -THETA_REF_LIMIT;

        PID_SetSP(&State_Theta, theta_ref);
    }

    // Pitch loop to target pitch rate
    PID_Update(&State_Theta, &Para_Theta, theta);
    float theta_dot_ref = PID_GetOutput(&State_Theta);
    PID_SetSP(&State_ThetaDot, theta_dot_ref);

    // Pitch-rate loop to target pitch acceleration
    PID_Update(&State_ThetaDot, &Para_ThetaDot, theta_dot);
    float theta_dot_dot_ref = PID_GetOutput(&State_ThetaDot);

    // Inverted pendulum: x_dot_dot = (g*sin(theta) - theta_dot_dot*lp) / cos(theta)
    return (g * sinf(theta) - theta_dot_dot_ref * lp) / cosf(theta);
}

/**
  * @brief  [Control] Reset the three loop states.
  * @param  None
  * @retval None
  */
void Control_Cascade_Reset(void)
{
    PID_Reset(&State_Velocity);
    PID_Reset(&State_Theta);
    PID_Reset(&State_ThetaDot);
}

/**
  * @brief  [Control] Target linear speed.
  * @param  speed: m/s
  * @retval None
  */
void Control_Cascade_SetSpeed(float speed)
{
    PID_SetSP(&State_Velocity, speed);
}










/**
  * @brief  [Control] Change a cascade PID parameter.
  * @param  loop: target loop
  * @param  field: KP / KI / KD / ILIM
  * @param  value: new value
  * @retval 1 = done, 0 = invalid
  */
uint8_t Control_Cascade_SetPara(Cascade_Loop_t loop, Control_Field_t field, float value)
{
    switch(loop)
    {
        case CASCADE_VEL:      return PID_SetField(&Para_Velocity, field, value);
        case CASCADE_THETA:    return PID_SetField(&Para_Theta,    field, value);
        case CASCADE_THETADOT: return PID_SetField(&Para_ThetaDot, field, value);
        default:               return 0;
    }
}

/**
  * @brief  [Control] Set points of the three loops for telemetry.
  * @param  out: output
  * @retval None
  */
void Control_Cascade_GetDebug(Cascade_Debug_t* out)
{
    if(out == 0) return;
    out->theta_ref     = State_Theta.SP;
    out->theta_dot_ref = State_ThetaDot.SP;
    out->x_dot_ref     = State_Velocity.SP;
}
