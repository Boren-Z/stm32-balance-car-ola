#include "stm32f10x.h"
#include "Control_Cascade.h"
#include "PID.h"
#include "SYSTEM_TIM.h"
#include <math.h>

#define THETA_REF_LIMIT     (10.0f * 3.1415926f / 180.0f)   // 速度环的目标倾角限幅（rad）

static PID_Para_t  Para_Velocity;
static PID_State_t State_Velocity;

static PID_Para_t  Para_Theta;
static PID_State_t State_Theta;

static PID_Para_t  Para_ThetaDot;
static PID_State_t State_ThetaDot;

void Control_Cascade_Init(void)
{
    // 速度环（最外环，5ms）
    PID_Init(&Para_Velocity,    6.0f,  3.0f,  0.0f, 0.5f,   -0.5f,   0.005f);

    // 角度环（中环，5ms）
    PID_Init(&Para_Theta,       4.0f,  1.0f,  0.0f, 0.2f,   -0.2f,   0.005f);

    // 角速度环（最内环，5ms）
    PID_Init(&Para_ThetaDot,    20.0f, 0.0f,  0.0f, 125.7f, -125.7f, 0.005f);
}

float Control_Cascade_Update(float theta, float theta_dot, float x_dot)
{
    static const float g  = 9.8f;
    static const float lp = 0.062f;

    /**
     * @note 第1步：最外速度环（5ms执行一次）
     */
    static uint32_t Last_Velocity_Tick = 0;
    uint32_t now = System_GetTick();
    if(now - Last_Velocity_Tick >= 5)   // Update本身每5ms调用一次
    {
        Last_Velocity_Tick = now;

        PID_Update(&State_Velocity, &Para_Velocity, x_dot);

        // PID输出参考线加速度，配合g和反三角函数计算出参考角度
        float theta_ref = atanf(PID_GetOutput(&State_Velocity) / g);

        // 溜车积分就把目标倾角推到根本做不到的角度，最后摔倒
        if(theta_ref >  THETA_REF_LIMIT) theta_ref =  THETA_REF_LIMIT;
        if(theta_ref < -THETA_REF_LIMIT) theta_ref = -THETA_REF_LIMIT;

        // 参考角度作为新的目标值，传入到角度环的状态当中
        PID_SetSP(&State_Theta, theta_ref);
    }

    /**
     * @note 第2步：角度环（5ms），输出参考角速度传入到角速度环当中。
     */
    PID_Update(&State_Theta, &Para_Theta, theta);
    float theta_dot_ref = PID_GetOutput(&State_Theta);
    PID_SetSP(&State_ThetaDot, theta_dot_ref);

    /**
     * @note 第3步：角速度环（5ms），输出参考角加速度。
     */
    PID_Update(&State_ThetaDot, &Para_ThetaDot, theta_dot);
    float theta_dot_dot_ref = PID_GetOutput(&State_ThetaDot);

    /**
     * @note 第4步：在第四步最外速度环中，线加速度，配合g和反三角函数计算出参考角度，
     *              现在通过逆解算，将关于角度的量回归到线相关。
     *              通过角加速度，反求得到参考线加速度
     * @note 倒立摆运动方程：x_dot_dot = (g×sin(theta) - theta_dot_dot×lp) / cos(theta)
     * @note 线加速度积分得轮速：omega_ref += (1/rw) × x_dot_dot × dt
     */
    return (g * sinf(theta) - theta_dot_dot_ref * lp) / cosf(theta);
}

void Control_Cascade_Reset(void)
{
    PID_Reset(&State_Velocity);
    PID_Reset(&State_Theta);
    PID_Reset(&State_ThetaDot);
}

void Control_Cascade_SetSpeed(float speed)
{
    PID_SetSP(&State_Velocity, speed);
}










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

void Control_Cascade_GetDebug(Cascade_Debug_t* out)
{
    if(out == 0) return;
    out->theta_ref     = State_Theta.SP;
    out->theta_dot_ref = State_ThetaDot.SP;
    out->x_dot_ref     = State_Velocity.SP;
}
