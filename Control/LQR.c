#include "stm32f10x.h"
#include "LQR.h"
#include <math.h>

/**
  * @brief  [Control] Load the output limit and gains.
  * @param  para: LQR parameters
  * @param  u_limit: output limit (m/s^2)
  * @param  K1 to K4: gains for [x, v, theta, theta_dot]
  * @retval None
  */
void LQR_Init(LQR_Para_t* para, float u_limit, float K1, float K2, float K3, float K4)
{
    para->U_limit = u_limit;
    para->K[0] = K1;
    para->K[1] = K2;
    para->K[2] = K3;
    para->K[3] = K4;
}

/**
  * @brief  [Control] u = -K * [x, v, theta, theta_dot], clamped.
  * @param  state: LQR state
  * @param  para: LQR parameters
  * @param  x: position (m)
  * @param  v: wheel-axle speed (m/s)
  * @param  theta: pitch (rad)
  * @param  theta_dot: pitch rate (rad/s)
  * @retval None
  */
void LQR_Update(LQR_State_t* state, LQR_Para_t* para, float x, float v, float theta, float theta_dot)
{

    state->u = -(para->K[0]*x + para->K[1]*v + para->K[2]*theta + para->K[3]*theta_dot);

    if(fabsf(state->u) > para->U_limit)
    {
        if(state->u<0)  state->u = -para->U_limit;
        else            state->u = para->U_limit;
    }
}

/**
  * @brief  [Control] LQR output.
  * @param  state: LQR state
  * @retval Target linear acceleration (m/s^2)
  */
float LQR_GetOutput(LQR_State_t* state)
{
    return state->u;
}

/**
  * @brief  [Control] Clear the LQR output.
  * @param  state: LQR state
  * @retval None
  */
void LQR_Reset(LQR_State_t* state)
{
    state->u = 0.0f;
}

