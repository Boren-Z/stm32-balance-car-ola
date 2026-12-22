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

static uint8_t Motor_Running = 0;   // 运行标志


/**
 * @brief   电机速度控制初始化。
 * @param   void
 * @retval  void
 */
void Control_Motor_Init(void)
{
    // 电机速度环（第四环，1ms）
    PID_Init(&Para_MotorOmega_L, 0.5f,  3.0f,  0.0f, 8.4f, -8.4f, 0.001f);
    PID_Init(&Para_MotorOmega_R, 0.5f,  3.0f,  0.0f, 8.4f, -8.4f, 0.001f);
}

/**
 * @brief   设定参考轮速
 * @param   omega_l 左轮参考轮速（rad/s）
 * @param   omega_r 右轮参考轮速（rad/s）
 */
void Control_Motor_SetRef(float omega_l, float omega_r)
{
    PID_SetSP(&State_MotorOmega_L, omega_l);
    PID_SetSP(&State_MotorOmega_R, omega_r);
    Motor_Running = 1;      // 开始运行
}



/**
 * @brief   电机速度环（1ms）：让左右轮实际轮速跟踪目标轮速，PID输出电压，再除以电池电压得到占空比。
 * @param   void
 * @retval  void
 */
void Control_Motor_Update(void)
{
    /*关闭或待命时：电机停转并清空电机环状态，防止积分累积。*/
    if(Motor_Running == 0)
    {
    
        Control_Motor_PID_Reset();
        Motor_Speed_Set(0, 0);
        return;
    }

    // 从反馈层获取实际轮速
    SpeedFeedback Speed_FB;
    EncoderFeedback_GetSpeed(&Speed_FB);

    // PID迭代，输出参考电压值
    PID_Update(&State_MotorOmega_L, &Para_MotorOmega_L, Speed_FB.Left_Speed);
    PID_Update(&State_MotorOmega_R, &Para_MotorOmega_R, Speed_FB.Right_Speed);

    float ua_l = PID_GetOutput(&State_MotorOmega_L);
    float ua_r = PID_GetOutput(&State_MotorOmega_R);

    // 读取真实电池电压，补偿电压变化
    float vbat = Battery_GetVoltage();
    if(vbat < 6.0f) vbat = 6.0f;  // 除0保护

    // 换算成PWM占空比输出
    int16_t duty_l = (int16_t)(ua_l / vbat * 100.0f);
    int16_t duty_r = (int16_t)(ua_r / vbat * 100.0f);

    Motor_Speed_Set(duty_l, duty_r);
}


void Control_Motor_Stop(void)
{
    Motor_Running = 0;
    Control_Motor_PID_Reset();
    Motor_Speed_Set(0, 0);
}

void Control_Motor_PID_Reset(void)
{
    PID_Reset(&State_MotorOmega_L);
    PID_Reset(&State_MotorOmega_R);
}

uint8_t Control_Motor_SetPara(Control_Field_t field, float value)
{
    if(!PID_SetField(&Para_MotorOmega_L, field, value)) return 0;
    return PID_SetField(&Para_MotorOmega_R, field, value);
}
