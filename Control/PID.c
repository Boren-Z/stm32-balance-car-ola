#include "stm32f10x.h"
#include "PID.h"
#include <math.h>


/**
  * @brief  [Control] Load the PID parameters.
  * @param  para: PID parameters
  * @param  kp: proportional gain
  * @param  ki: integral gain
  * @param  kd: derivative gain
  * @param  upper: integral upper limit
  * @param  lower: integral lower limit
  * @param  dt: sample time (s)
  * @retval None
  */
void PID_Init(PID_Para_t* para, float kp, float ki, float kd,
              float upper, float lower, float dt)
{
    para->KP = kp;
    para->KI = ki;
    para->KD = kd;
    para->Integral_UpperLimit = upper;
    para->Integral_LowerLimit = lower;
    para->DT = dt;
}

/**
  * @brief  [Control] Set the set point.
  * @param  state: PID state
  * @param  sp: set point
  * @retval None
  */
void PID_SetSP(PID_State_t* state, float sp)
{
    state->SP = sp;
}


/**
  * @brief  [Control] Run one PID step.
  * @param  state: PID state
  * @param  para: PID parameters
  * @param  FB: feedback
  * @retval None
  */
void PID_Update(PID_State_t* state, PID_Para_t* para, float FB)
{
    state->Error = state->SP - FB;

    /* First call: no derivative spike */
    if(state->is_first)
    {
        state->is_first = 0;
        state->Error_Previous = state->Error;
        return;
    }

    float Error_Derivative;

    /* Trapezoidal integration */
    state->Error_Integral += (state->Error + state->Error_Previous) * para->DT * 0.5f;

    Error_Derivative = (state->Error - state->Error_Previous) / para->DT;

    state->Output = para->KP * state->Error
                  + para->KI * state->Error_Integral
                  + para->KD * Error_Derivative;

    /* Integral clamp */
    if(state->Error_Integral > para->Integral_UpperLimit)
        state->Error_Integral = para->Integral_UpperLimit;
    if(state->Error_Integral < para->Integral_LowerLimit)
        state->Error_Integral = para->Integral_LowerLimit;

    state->Error_Previous = state->Error;
}

/**
  * @brief  [Control] PID output.
  * @param  state: PID state
  * @retval Controller output
  */
float PID_GetOutput(PID_State_t* state)
{
    return state->Output;
}


/**
  * @brief  [Control] Reset the state, keep the parameters (like a CODESYS FB reset: VAR only).
  * @param  state: PID state
  * @retval None
  */
void PID_Reset(PID_State_t* state)
{
    state->SP             = 0;
    state->Error          = 0;
    state->Error_Integral = 0;
    state->Error_Previous = 0;
    state->Output         = 0;
    state->is_first       = 1;
}

/**
  * @brief  [Control] Set one PID parameter. ILIM sets +-|value|.
  * @param  para: PID parameters
  * @param  field: KP / KI / KD / ILIM
  * @param  value: new value
  * @retval 1 = done, 0 = invalid
  */
uint8_t PID_SetField(PID_Para_t* para, Control_Field_t field, float value)
{
    switch(field)
    {
        case PARA_KP:   para->KP = value; break;
        case PARA_KI:   para->KI = value; break;
        case PARA_KD:   para->KD = value; break;
        case PARA_ILIM: para->Integral_UpperLimit =  fabsf(value);
                        para->Integral_LowerLimit = -fabsf(value); break;
        default: return 0;
    }
    return 1;
}


