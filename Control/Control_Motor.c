#include "stm32f10x.h"
#include "Control_Motor.h"
#include "PID.h"
#include "EncoderFeedback.h"
#include "ADC_Battery.h"
#include "Motor_PWM.h"


static PID_Para_t  Para_MotorOmega_L;
static PID_State_t State_MotorOmega_L;

static PID_Para_t  Para_MotorOmega_R;
static PID_State_t State_MotorOmega_R;

static uint8_t Motor_Running = 0;


/**
  * @brief  [Control] Initialize the left and right wheel-speed loops.
  * @param  None
  * @retval None
  */
void Control_Motor_Init(void)
{
    PID_Init(&Para_MotorOmega_L, 0.5f,  3.0f,  0.0f, 8.4f, -8.4f, 0.001f);
    PID_Init(&Para_MotorOmega_R, 0.5f,  3.0f,  0.0f, 8.4f, -8.4f, 0.001f);
}

/**
  * @brief  [Control] Set the target wheel speeds and start the motor loop.
  * @param  omega_l: left (rad/s)
  * @param  omega_r: right (rad/s)
  * @retval None
  */
void Control_Motor_SetRef(float omega_l, float omega_r)
{
    PID_SetSP(&State_MotorOmega_L, omega_l);
    PID_SetSP(&State_MotorOmega_R, omega_r);
    Motor_Running = 1;
}



/**
  * @brief  [Control] Wheel-speed loop, every 1 ms. PID voltage / battery voltage = duty.
  * @param  None
  * @retval None
  */
void Control_Motor_Update(void)
{
    /* Stopped: clear the integrators */
    if(Motor_Running == 0)
    {
    
        Control_Motor_PID_Reset();
        Motor_Speed_Set(0, 0);
        return;
    }

    SpeedFeedback Speed_FB;
    EncoderFeedback_GetSpeed(&Speed_FB);

    // Output: motor voltage (V)
    PID_Update(&State_MotorOmega_L, &Para_MotorOmega_L, Speed_FB.Left_Speed);
    PID_Update(&State_MotorOmega_R, &Para_MotorOmega_R, Speed_FB.Right_Speed);

    float ua_l = PID_GetOutput(&State_MotorOmega_L);
    float ua_r = PID_GetOutput(&State_MotorOmega_R);

    // Battery voltage compensation
    float vbat = Battery_GetVoltage();
    if(vbat < 6.0f) vbat = 6.0f;  // Guard against a bad reading

    int16_t duty_l = (int16_t)(ua_l / vbat * 100.0f);
    int16_t duty_r = (int16_t)(ua_r / vbat * 100.0f);

    Motor_Speed_Set(duty_l, duty_r);
}


/**
  * @brief  [Control] Stop the motors and reset the loops.
  * @param  None
  * @retval None
  */
void Control_Motor_Stop(void)
{
    Motor_Running = 0;
    Control_Motor_PID_Reset();
    Motor_Speed_Set(0, 0);
}

/**
  * @brief  [Control] Reset both wheel-speed loop states.
  * @param  None
  * @retval None
  */
void Control_Motor_PID_Reset(void)
{
    PID_Reset(&State_MotorOmega_L);
    PID_Reset(&State_MotorOmega_R);
}

/**
  * @brief  [Control] Change a parameter on both wheel-speed loops.
  * @param  field: KP / KI / KD / ILIM
  * @param  value: new value
  * @retval 1 = done, 0 = invalid
  */
uint8_t Control_Motor_SetPara(Control_Field_t field, float value)
{
    if(!PID_SetField(&Para_MotorOmega_L, field, value)) return 0;
    return PID_SetField(&Para_MotorOmega_R, field, value);
}
