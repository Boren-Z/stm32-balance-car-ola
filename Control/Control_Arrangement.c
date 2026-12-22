/**
 * @file    Control_Arrangement.c
 * @author  Boren Zheng
 * @brief   This file contains all the functions prototypes for the ADC firmware
 *          library.
 * @attention
 *
 * VAR_INPUT：
 *   Speed_FB.Left_Speed  左轮速度，来自EncoderFeedback
 *   Speed_FB.Right_Speed 右
 *   Imu_FB.Pitch         实际倾角，来自ComplementaryFilter
 *   Imu_FB.PitchDot      实际角速度
 *
 * VAR：
 *   Para_Velocity/State_Velocity       速度环实例
 *   Para_Theta/State_Theta             角度环实例
 *   Para_ThetaDot/State_ThetaDot       角速度环实例
 *
 *   Last_Velocity_Tick                 速度环计时器
 *
 * VAR_OUTPUT：
 *   输出直接通过Motor_Speed_Set()写入驱动层
*/

#include "stm32f10x.h"
#include "Control_Arrangement.h"
#include "PID.h"
#include "ComplementaryFilter.h"
#include "EncoderFeedback.h"
#include "SYSTEM_TIM.h"
#include <math.h>
#include "Control_Motor.h"
#include "Control_Cascade.h"
#include "LQR.h"

#define TILT_LIMIT_DEG      45.0f   // 倾角超过此值自动关电机（°）
#define START_WINDOW_DEG    3.0f    // 待命启动窗口，使能后倾角进入平衡点±START_WINDOW_DEG
#define START_MAX_RATE      0.15f   // rad/s。路过平衡点触发控制
#define START_HOLD_CYCLES   20      
#define START_MAX_WHEEL     1.0f    // rad/s，启动时轮速上限

/* PID专属 */
static PID_Para_t  Para_Turn;   
static PID_State_t State_Turn;  


static uint8_t Control_Mode = 1;    // 0是串级PID，1是LQR

/* LQR专属 */
static float x = 0.0f;      //LQR专属，车身位置
static float yaw = 0.0f;
// static float yaw_dv = 0.0f;//轮速差

static LQR_Para_t  Para_LQR_Pitch;
static LQR_State_t State_LQR_Pitch;

// static LQR_Para_t  Para_LQR_YAW;
// static LQR_State_t State_LQR_YAW;



static float omega_ref = 0.0f;          // 加在函数开头,角速度，而不是角度
static uint8_t motor_enabled = 0;
static float Omega_Limit = 25.0f;   
// static float Omega_Diff_Limit = 10;
static float Dbg_x_dot = 0.0f;      // 遥测快照
static float Dbg_v = 0.0f;
static float Dbg_acc = 0.0f;
static float Dbg_omega_diff = 0.0f;
static uint8_t Start_Pending = 0;
static uint8_t Upright_Count = 0;
static float Pitch_Zero_Deg = 1.0f;         // 机械零点
static uint32_t Last_Integrate_Time = 0;    // omega_ref积分用的上次时间戳

/**
 * @brief   横向五层当中的Get类型函数，用于得到参考轮速以供遥测等上层使用
 * @param   void
 * @retval  float omega_ref 参考轮速
 */
float Control_GetOmegaRef(void)
{
    return omega_ref;
}

/**
 * @brief   串级控制初始化，对所有需要调用PID的对象实例化，将调试的参数进行赋值
 * @param   void
 * @retval  void
 */
void Control_Init(void)
{
    Control_Cascade_Init();

    LQR_Init(&Para_LQR_Pitch,   10.0f, -5.7735f, -6.5699f, -21.2637f, -2.3519f);

    // LQR_Init(&Para_LQR_YAW,     5.0f, 1.15470f, 0.87061f, 0.0f, 0.0f);//1.15470f, 0.87061f

    // 电机转向环控制
    PID_Init(&Para_Turn,        1.0f,  0.0f,  0.0f, 15.0f,  -15.0f,  0.005f);

    Control_Motor_Init();
}

/**
 * @brief   串级PID控制更新，主要任务，提供给调度层调用
 * @param   void
 * @retval  void
 */
void Control_Update(void)
{
    // 手指离开车身后电机启动，消抖算法
    static uint8_t btn_stable = 1;      // 已经确认过的按键状态
    static uint8_t btn_count  = 0;      // 当下的按键状态和已经确认过的，有几次不一致。

    // 读取GPIO电平，检测当下按钮是否为上拉
    uint8_t btn_now = (GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_11) == Bit_SET);

    if(btn_now != btn_stable)                   
    {
        if(++btn_count >= 4)                    // 如果连续四次不一致（变化触发）
        {
            btn_stable = btn_now;               // 当下的状态变为确认状态
            btn_count  = 0;                     
            if(btn_stable == 1)                
            {
                motor_enabled = !motor_enabled; 
                Start_Pending = motor_enabled;  // 当确认电机开启先待命，扶正后启动
                Upright_Count = 0;
                Control_Reset();                // 控制算法重置
            }
        }
    }
    else btn_count = 0;

    // 电机关闭时允许陀螺仪在后台刷新零偏，平衡中禁止
    ComplementaryFilter_SetRecalibAllowed(motor_enabled == 0); //|| Start_Pending

    if(motor_enabled == 0)      // 在电机尚未使能的时候设置速度归0
    {
        Control_Motor_Stop();
        return;
    }

    /**
     * @note 第一步：从反馈层读取所有反馈量。
     */
    SpeedFeedback  Speed_FB;
    IMU_Feedback_t Imu_FB;

    // 使用在算法层当中，使用反馈层的Get函数得到反馈量。
    EncoderFeedback_GetSpeed(&Speed_FB);
    ComplementaryFilter_GetFeedBack(&Imu_FB);

    // 待命→启动：使能后先不出力，等车被扶到平衡点附近且基本不转，才真正开始控制
    if(Start_Pending)
    {
        // 轮子基本不转：车在地上被推着走时启动，速度环第一下就会猛拉
        if(fabsf(Imu_FB.Pitch - Pitch_Zero_Deg) < START_WINDOW_DEG &&
           fabsf(Imu_FB.PitchDot) < START_MAX_RATE &&
           fabsf(0.5f * (Speed_FB.Left_Speed + Speed_FB.Right_Speed)) < START_MAX_WHEEL)
        {
            if(++Upright_Count >= START_HOLD_CYCLES)
            {
                Start_Pending = 0;
                Control_Reset();        
            }
        }
        else Upright_Count = 0;

        if(Start_Pending) 
        {
            Control_Motor_Stop();
            return;
        }
    }

    // 倾角保护，超过TILT_LIMIT_DEG自动关机
    if(fabsf(Imu_FB.Pitch) > TILT_LIMIT_DEG)// 如果俯仰角绝对值超过了限度
    {
        motor_enabled = 0;                  // 电机失能
        Control_Reset();                    // 控制率重置
        Control_Motor_Stop();              // 电机速度归零
        return;
    }

    /**
     * @note 第二步：单位换算——度→弧度
     */
    float theta     = (Imu_FB.Pitch - Pitch_Zero_Deg) * (3.1415926f / 180.0f);//倾角减去机械零点
    float theta_dot = Imu_FB.PitchDot;

    /**
     * @note 第三步：速度补正，剔除倾斜产生的"虚假轮速"
     */
    static const float lp = 0.062f;
    static const float rw = 0.032f;
    // 定义轮速为左右电机速度平均
    float omega  = 0.5f * (Speed_FB.Left_Speed + Speed_FB.Right_Speed);
    // 虚假轮速：-[倾角角速度 * (摆长+轮半径)] / 轮半径
    // 假设质心不动、只是车身以theta_dot转动时，编码器也会读到的轮速
    float omega2 = -theta_dot * (lp + rw) / rw;
    // 真实轮速
    float omega1 = omega - omega2;
    // 编码器反馈的角速度 真实轮速×轮半径 = 质心水平速度（m/s）
    float x_dot  = omega1 * rw;
    Dbg_x_dot = x_dot;

    /*计算质心运行速度，为LQR算法做准备而不是串级PID*/
    float v = x_dot - lp* theta_dot;                        // LQR专用车身速度
    Dbg_v = v;

        uint32_t now = System_GetTick();

    float dt = (now - Last_Integrate_Time) * 0.001f;        // 时间切片
    uint8_t dt_ok = (Last_Integrate_Time != 0 && dt > 0.0f && dt <= 0.02f);
    Last_Integrate_Time = now;

    if(dt_ok)
    {
        x += v * dt;// LQR专用车身位置
        
        yaw += Imu_FB.YawDot * dt;
    }

    float x_dot_dot_ref;
    // 第四步，控制执行逻辑
    if (Control_Mode == 0)
    {
        x_dot_dot_ref = Control_Cascade_Update(theta, theta_dot, x_dot);
    }
    else 
    {
        LQR_Update(&State_LQR_Pitch, &Para_LQR_Pitch,x, v, theta, theta_dot);
        x_dot_dot_ref = LQR_GetOutput(&State_LQR_Pitch);
    }
    Dbg_acc = x_dot_dot_ref;

    /**
     * @note 通过逆解得到的参考线加速度积分得到参考轮速，完成从车身移速相关解算到车身角度相关，
     *       在从车身角度相关逆解为轮子线相关。
     */
    if(dt_ok)
    {
        omega_ref += (1.0f / rw) * x_dot_dot_ref * dt;
    }

    // 轮速限幅
    if(omega_ref >  Omega_Limit) omega_ref =  Omega_Limit;
    if(omega_ref < -Omega_Limit) omega_ref = -Omega_Limit;

    /**
     * @note 第五步：转向环，读取偏航角速度，计算差速修正量
     */
    float omega_diff;
    PID_Update(&State_Turn, &Para_Turn, Imu_FB.YawDot);
    omega_diff = PID_GetOutput(&State_Turn);          // pid输出为左右轮差速（rad/s）

    // 偏航LQR（已停用，两种模式都用转向PID）
    // if (Control_Mode == 0)
    // {
    //     PID_Update(&State_Turn, &Para_Turn, Imu_FB.YawDot);
    //     omega_diff = PID_GetOutput(&State_Turn);          // pid输出为左右轮差速（rad/s）
    // }
    // else
    // {
    //     LQR_Update(&State_LQR_YAW, &Para_LQR_YAW, yaw, Imu_FB.YawDot, 0.0f, 0.0f);
    //
    //     float u2 = LQR_GetOutput(&State_LQR_YAW);
    //
    //     if(dt_ok)
    //     {
    //         yaw_dv += u2 * dt;
    //     }
    //
    //     omega_diff = yaw_dv/(2 * rw);
    //
    //     if(omega_diff >  Omega_Diff_Limit) omega_diff =  Omega_Diff_Limit;
    //     if(omega_diff < -Omega_Diff_Limit) omega_diff = -Omega_Diff_Limit;
    //     yaw_dv = omega_diff * (2 * rw);
    // }

    Dbg_omega_diff = omega_diff;

    // 左右轮目标轮速交给电机模块（转向环修正）
    Control_Motor_SetRef(omega_ref + omega_diff, omega_ref - omega_diff);
}




/**
 * @brief   设置目标速度，为蓝牙模块做准备
 * @param   speed 移动线速度
 * @retval  void
 */
void Control_SetMoveSpeed(float speed)
{
    Control_Cascade_SetSpeed(speed);
}

/**
 * @brief   复位所有PID状态，在模式切换、异常恢复、重新启动平衡时，清零所有环的运行状态。
 * @param   void
 * @retval  void
 */
void Control_Reset(void)
{
    omega_ref = 0.0f;
    Control_Cascade_Reset();
    LQR_Reset(&State_LQR_Pitch);
    Control_Motor_PID_Reset();

    PID_Reset(&State_Turn);
    
    // LQR_Reset(&State_LQR_YAW);
    Dbg_x_dot = 0.0f;
    Dbg_v = 0.0f;
    Dbg_acc = 0.0f;
    Dbg_omega_diff = 0.0f;
    Last_Integrate_Time = 0;
    x = 0;
    yaw = 0;
    // yaw_dv = 0.0f;
}

/******************************** 本地路由 **********************************/


uint8_t Control_SetMode(uint8_t mode)
{
    if (mode != 1 && mode !=0) return 0;

    if (motor_enabled == 1 && Start_Pending == 0) return 0;

    if (mode != Control_Mode)
    {
        /* code */
        Control_Mode = mode;
        Control_Reset();
    }
    
    return 1;
}



/**
 * @brief   在线修改PID参数，对上位机调参调用，只改PID参数不碰控制算法内部状态。
 * @param   loop 状态机枚举，在不同的控制环当中，读取当下PID参数。
 * @param   field 状态机枚举，装载当下工作的PID具体参数。
 * @param   value 正在工作的PID参数供上位机调用。
 * @retval  1：设置成功   0：环或字段非法
 */
uint8_t Control_SetPara(Control_Loop_t loop, Control_Field_t field, float value)
{
    switch(loop)
    {
        case LOOP_VELOCITY: return Control_Cascade_SetPara(CASCADE_VEL,      field, value);
        case LOOP_THETA:    return Control_Cascade_SetPara(CASCADE_THETA,    field, value);
        case LOOP_THETADOT: return Control_Cascade_SetPara(CASCADE_THETADOT, field, value);
        case LOOP_MOTOR:    return Control_Motor_SetPara(field, value);
        case LOOP_TURN:     return PID_SetField(&Para_Turn, field, value);
        default:            return 0;
    }
}

/**
 * @brief   在线设置机械零点
 * @param   zero_deg 设置机械零点，边界为15 deg
 * @retval  1：设置成功   0：设置参数越界
 */
uint8_t Control_SetPitchZero(float zero_deg)
{
    if(zero_deg < -15.0f || zero_deg > 15.0f) return 0;
    Pitch_Zero_Deg = zero_deg;
    return 1;
}

/**
 * @brief   在线修改目标轮速限幅
 * @param   limit 设置轮速幅值，下边界为1，上边界为40
 * @retval  1：设置成功   0：设置参数越界
 */
uint8_t Control_SetOmegaLimit(float limit)
{
    if(limit < 1.0f || limit > 40.0f) return 0;
    Omega_Limit = limit;
    return 1;
}

/**
* @brief   上位机使能/急停电机
* @param   enable 如果输入与当下电机工作状态不符，则进入待命，且重置控制状态
* @retval  void
*/
void Control_SetEnable(uint8_t enable)
{
    enable = enable ? 1 : 0;
    if(enable != motor_enabled)
    {
        motor_enabled = enable;
        Start_Pending = enable;         // 与按键一致：先待命，扶正后自动启动
        Upright_Count = 0;
        Control_Reset();
        Control_Motor_Stop(); 
    }
}

/**
* @brief   导出串级中间量
* @param   out 串级各环的中间量快照，供遥测使用。
* @retval  void
*/
void Control_GetDebug(Control_Debug_t* out)
{
    if(out == 0) return;

    Cascade_Debug_t cascade;
    Control_Cascade_GetDebug(&cascade);

    out->theta_ref     = cascade.theta_ref;
    out->theta_dot_ref = cascade.theta_dot_ref;
    out->x_dot         = Dbg_x_dot;
    out->x_dot_ref     = cascade.x_dot_ref;
    out->omega_ref     = omega_ref;
    out->enabled       = motor_enabled ? (Start_Pending ? 2 : 1) : 0;   // 0关 1运行 2待命
    out->x             = x;
    out->v             = Dbg_v;
    out->acc_ref       = Dbg_acc;
    out->mode          = Control_Mode;
    out->yaw           = yaw;
    out->omega_diff    = Dbg_omega_diff;
}


