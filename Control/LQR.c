#include "stm32f10x.h"
#include "LQR.h"
#include <math.h>

/**
 * @brief LQR初始化，输入u的幅值和K1~K4到结构体当中。
 * @param para LQR参数结构体
 * @param u_limit 输入幅值
 * @param K* 四阶系统K值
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
 * @brief LQR更新，输入控制律以及受到的反馈参数，进行更新，输出前检测系统输入幅值。
 * @param state LQR状态结构体
 * @param para LQR参数结构体
 * @param x 位移 (m)
 * @param v 速度 (m/s)
 * @param theta 角度 (deg)
 * @param theta_dot 角速度 (deg/s)
 * @retval None
 */
void LQR_Update(LQR_State_t* state, LQR_Para_t* para, float x, float v, float theta, float theta_dot)
{

    state->u = -(para->K[0]*x + para->K[1]*v + para->K[2]*theta + para->K[3]*theta_dot);

    if(fabsf(state->u) > para->U_limit)
    {
        /* code */
        if(state->u<0)  state->u = -para->U_limit;
        else            state->u = para->U_limit;
    }
}

/**
 * @brief LQR输出获取。
 * @param state LQR状态结构体
 * @retval 系统输入u
 */
float LQR_GetOutput(LQR_State_t* state)
{
    return state->u;
}

/**
 * @brief LQR重置，做安全防护。
 * @param state LQR状态结构体。
 * @retval None
 */
void LQR_Reset(LQR_State_t* state)
{
    state->u = 0.0f;
}

