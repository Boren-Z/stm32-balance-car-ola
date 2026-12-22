#include "stm32f10x.h"
#include "PID.h"
#include <math.h>


/**
* @brief   PID初始化，将参数装载到结构体当中
* @param   para PID控制算法参数结构体，P,I,D 的参数，离散时间与积分上下限
* @param   kp 比例，控制当下
* @param   ki 积分，控制过去
* @param   kd 微分，控制将来
* @param   upper 上限，防止windup
* @param   lower 下限
* @param   dt 离散时间步长
* @retval  void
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
* @brief   设置目标值，将参考值装在到PID控制算法状态当中
* @param   state PID控制算法状态结构体，参考值，误差和输出
* @param   sp    set point 参考值，提供给PID算法，配合feedback计算误差。
* @retval  void
*/
void PID_SetSP(PID_State_t* state, float sp)
{
    state->SP = sp;
}


/**
 * @brief   PID计算更新，开始控制算法迭代
 * @param   state PID控制算法状态结构体，参考值，误差和输出
 * @param   para  PID控制算法参数结构体，P,I,D 的参数，离散时间与积分上下限
 * @param   FB    通过反馈层或外环传入的feedback反馈值。
 * @retval  void
 */
void PID_Update(PID_State_t* state, PID_Para_t* para, float FB)
{
    /* 1. 计算当前误差 */
    state->Error = state->SP - FB;

    /* 第一次调用保护：只记录误差，不计算输出 */
    if(state->is_first)
    {
        state->is_first = 0;
        state->Error_Previous = state->Error;  // 记录当前误差
        return;
    }

    float Error_Derivative;

    /* 2. 积分累加（梯形积分，对齐标准代码）*/
    // state->Error_Integral += state->Error * para->DT;  //旧矩形积分
    state->Error_Integral += (state->Error + state->Error_Previous) * para->DT * 0.5f;

    /* 3. 微分计算 */
    Error_Derivative = (state->Error - state->Error_Previous) / para->DT;

    /* 4. 计算输出 */
    state->Output = para->KP * state->Error
                  + para->KI * state->Error_Integral
                  + para->KD * Error_Derivative;

    /* 5. 积分限幅 */
    if(state->Error_Integral > para->Integral_UpperLimit)
        state->Error_Integral = para->Integral_UpperLimit;
    if(state->Error_Integral < para->Integral_LowerLimit)
        state->Error_Integral = para->Integral_LowerLimit;

    /* 6. 更新上次误差 */
    state->Error_Previous = state->Error;
}

/**
 * @brief   读取PID输出，对外Get接口
 * @param   state PID控制算法状态结构体，参考值，误差和输出
 * @retval  void
 */
float PID_GetOutput(PID_State_t* state)
{
    return state->Output;
}


/**
 * @brief   复位PID状态，清零所有运行状态，不影响已配置的参数。类比CODESYS：FB复位只清VAR，不碰VAR_CONSTANT
 * @param   state PID控制算法状态结构体，参考值，误差和输出
 * @retval  void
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


