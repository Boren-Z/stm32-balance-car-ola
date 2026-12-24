/**
 * @file    Control_Arrangement.c
 * @author  Boren Zheng
 * @brief   Start/stop, safety, state estimation, PID/LQR selection and turn loop.
 *
 * VAR_INPUT:
 *   Speed_FB.Left_Speed / Right_Speed   EncoderFeedback (rad/s)
 *   Imu_FB.Pitch / PitchDot / YawDot    ComplementaryFilter (deg, rad/s, rad/s)
 *   PA11                                Start/stop button
 *
 * VAR:
 *   Para/State_LQR_Pitch                Balance LQR
 *   Para/State_Turn                     Turn PID
 *   x, yaw, omega_ref                   Integrated states
 *
 * VAR_OUTPUT:
 *   Target wheel speeds via Control_Motor_SetRef()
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

#define TILT_LIMIT_DEG      45.0f   // deg, motors off limit
#define START_WINDOW_DEG    3.0f    // deg, start window around the zero
#define START_MAX_RATE      0.15f   // rad/s, max pitch rate to start
#define START_HOLD_CYCLES   20      // 5 ms cycles
#define START_MAX_WHEEL     1.0f    

static PID_Para_t  Para_Turn;   
static PID_State_t State_Turn;  


static uint8_t Control_Mode = 1;    // 0 = cascade PID, 1 = LQR

static float x = 0.0f;      
static float yaw = 0.0f;    

static LQR_Para_t  Para_LQR_Pitch;
static LQR_State_t State_LQR_Pitch;



static float omega_ref = 0.0f;          // rad/s
static uint8_t motor_enabled = 0;
static float Omega_Limit = 25.0f;       // rad/s
static float Dbg_x_dot = 0.0f;          
static float Dbg_v = 0.0f;
static float Dbg_acc = 0.0f;
static float Dbg_omega_diff = 0.0f;
static uint8_t Start_Pending = 0;
static uint8_t Upright_Count = 0;
static float Pitch_Zero_Deg = 1.0f;         // deg, pitch reading when balanced
static uint32_t Last_Integrate_Time = 0;

/**
  * @brief  [Control] Target wheel speed.
  * @param  None
  * @retval Target wheel speed (rad/s)
  */
float Control_GetOmegaRef(void)
{
    return omega_ref;
}

/**
  * @brief  [Control] Initialize all control loops with the tuned parameters.
  * @param  None
  * @retval None
  */
void Control_Init(void)
{
    Control_Cascade_Init();

    LQR_Init(&Para_LQR_Pitch,   10.0f, -5.7735f, -6.5699f, -21.2637f, -2.3519f);

    PID_Init(&Para_Turn,        1.0f,  0.0f,  0.0f, 15.0f,  -15.0f,  0.005f);

    Control_Motor_Init();
}

/**
  * @brief  [Control] Control step, every 5 ms.
  * @param  None
  * @retval None
  */
void Control_Update(void)
{
    // Button debounce
    static uint8_t btn_stable = 1;
    static uint8_t btn_count  = 0;

    uint8_t btn_now = (GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_11) == Bit_SET);

    if(btn_now != btn_stable)                   
    {
        if(++btn_count >= 4)
        {
            btn_stable = btn_now;
            btn_count  = 0;                     
            if(btn_stable == 1)                
            {
                motor_enabled = !motor_enabled; 
                Start_Pending = motor_enabled;  
                Upright_Count = 0;
                Control_Reset();
            }
        }
    }
    else btn_count = 0;

    ComplementaryFilter_SetRecalibAllowed(motor_enabled == 0);

    if(motor_enabled == 0)
    {
        Control_Motor_Stop();
        return;
    }

    SpeedFeedback  Speed_FB;
    IMU_Feedback_t Imu_FB;

    EncoderFeedback_GetSpeed(&Speed_FB);
    ComplementaryFilter_GetFeedBack(&Imu_FB);

    // Armed: wait until held upright and still
    if(Start_Pending)
    {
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

    // Tilt protection
    if(fabsf(Imu_FB.Pitch) > TILT_LIMIT_DEG)
    {
        motor_enabled = 0;
        Control_Reset();
        Control_Motor_Stop();
        return;
    }

    float theta     = (Imu_FB.Pitch - Pitch_Zero_Deg) * (3.1415926f / 180.0f);
    float theta_dot = Imu_FB.PitchDot;

    // Remove the wheel speed caused by body rotation alone
    static const float lp = 0.062f;     // Pendulum length (m)
    static const float rw = 0.032f;     // Wheel radius (m)
    float omega  = 0.5f * (Speed_FB.Left_Speed + Speed_FB.Right_Speed);
    float omega2 = -theta_dot * (lp + rw) / rw;
    float omega1 = omega - omega2;
    float x_dot  = omega1 * rw;
    Dbg_x_dot = x_dot;

    // Wheel-axle speed for the LQR
    float v = x_dot - lp* theta_dot;
    Dbg_v = v;

        uint32_t now = System_GetTick();

    float dt = (now - Last_Integrate_Time) * 0.001f;
    uint8_t dt_ok = (Last_Integrate_Time != 0 && dt > 0.0f && dt <= 0.02f);
    Last_Integrate_Time = now;

    if(dt_ok)
    {
        x += v * dt;
        
        yaw += Imu_FB.YawDot * dt;
    }

    float x_dot_dot_ref;

    // Target linear acceleration (m/s^2)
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

    if(dt_ok)
    {
        omega_ref += (1.0f / rw) * x_dot_dot_ref * dt;
    }

    if(omega_ref >  Omega_Limit) omega_ref =  Omega_Limit;
    if(omega_ref < -Omega_Limit) omega_ref = -Omega_Limit;

    // Turn loop, used in both modes
    float omega_diff;
    PID_Update(&State_Turn, &Para_Turn, Imu_FB.YawDot);
    omega_diff = PID_GetOutput(&State_Turn);

    Dbg_omega_diff = omega_diff;

    Control_Motor_SetRef(omega_ref + omega_diff, omega_ref - omega_diff);
}




/**
  * @brief  [Control] Target linear speed, cascade mode only.
  * @param  speed: m/s
  * @retval None
  */
void Control_SetMoveSpeed(float speed)
{
    Control_Cascade_SetSpeed(speed);
}




/**
  * @brief  [Control] Reset all loop states and integrators.
  * @param  None
  * @retval None
  */
void Control_Reset(void)
{
    omega_ref = 0.0f;
    Control_Cascade_Reset();
    LQR_Reset(&State_LQR_Pitch);
    Control_Motor_PID_Reset();

    PID_Reset(&State_Turn);
    
    Dbg_x_dot = 0.0f;
    Dbg_v = 0.0f;
    Dbg_acc = 0.0f;
    Dbg_omega_diff = 0.0f;
    Last_Integrate_Time = 0;
    x = 0;
    yaw = 0;
}


/******************************** Online tuning interface **********************************/


/**
  * @brief  [Control] Switch the control law, only while off or armed.
  * @param  mode: 0 = cascade PID, 1 = LQR
  * @retval 1 = done, 0 = rejected
  */
uint8_t Control_SetMode(uint8_t mode)
{
    if (mode != 1 && mode !=0) return 0;

    if (motor_enabled == 1 && Start_Pending == 0) return 0;

    if (mode != Control_Mode)
    {
        Control_Mode = mode;
        Control_Reset();
    }
    
    return 1;
}



/**
  * @brief  [Control] Change a PID parameter online.
  * @param  loop: target loop
  * @param  field: KP / KI / KD / ILIM
  * @param  value: new value
  * @retval 1 = done, 0 = invalid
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
  * @brief  [Control] Set the mechanical zero.
  * @param  zero_deg: -15..15 deg
  * @retval 1 = done, 0 = out of range
  */
uint8_t Control_SetPitchZero(float zero_deg)
{
    if(zero_deg < -15.0f || zero_deg > 15.0f) return 0;
    Pitch_Zero_Deg = zero_deg;
    return 1;
}

/**
  * @brief  [Control] Set the target wheel speed limit.
  * @param  limit: 1..40 rad/s
  * @retval 1 = done, 0 = out of range
  */
uint8_t Control_SetOmegaLimit(float limit)
{
    if(limit < 1.0f || limit > 40.0f) return 0;
    Omega_Limit = limit;
    return 1;
}

/**
  * @brief  [Control] Enable or emergency-stop the motors.
  * @param  enable: 1 = enable (armed), 0 = stop
  * @retval None
  */
void Control_SetEnable(uint8_t enable)
{
    enable = enable ? 1 : 0;
    if(enable != motor_enabled)
    {
        motor_enabled = enable;
        Start_Pending = enable;
        Upright_Count = 0;
        Control_Reset();
        Control_Motor_Stop(); 
    }
}

/**
  * @brief  [Control] Snapshot of intermediate values for telemetry.
  * @param  out: output
  * @retval None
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
    out->enabled       = motor_enabled ? (Start_Pending ? 2 : 1) : 0;   // 0 off, 1 running, 2 armed
    out->x             = x;
    out->v             = Dbg_v;
    out->acc_ref       = Dbg_acc;
    out->mode          = Control_Mode;
    out->yaw           = yaw;
    out->omega_diff    = Dbg_omega_diff;
}

