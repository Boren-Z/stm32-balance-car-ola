#include "stm32f10x.h"

/**
  * @brief  [Driver] TB6612 direction pins and STBY.
  * @param  None
  * @retval None
  */
static void Motor_GPIO_Init(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    GPIO_InitTypeDef GPIO_InitStructure;

    /* PA1 STBY, PA9 L_IN1, PA10 L_IN2 */
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_1 | GPIO_Pin_9 | GPIO_Pin_10;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* PB5 R_IN1, PB7 R_IN2 */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_5 | GPIO_Pin_7;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    GPIO_WriteBit(GPIOA, GPIO_Pin_1, Bit_SET);
}

/**
  * @brief  [Driver] Left motor PWM, TIM1_CH1 (PA8), 10 kHz.
  * @param  None
  * @retval None
  */
static void Motor_Left_PWM_Init(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM1, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_8;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
    TIM_TimeBaseInitStructure.TIM_ClockDivision     = TIM_CKD_DIV1;
    TIM_TimeBaseInitStructure.TIM_CounterMode        = TIM_CounterMode_Up;
    TIM_TimeBaseInitStructure.TIM_Period             = 100 - 1;
    TIM_TimeBaseInitStructure.TIM_Prescaler          = 72 - 1;
    TIM_TimeBaseInitStructure.TIM_RepetitionCounter  = 0;
    TIM_TimeBaseInit(TIM1, &TIM_TimeBaseInitStructure);

    TIM_OCInitTypeDef TIM_OutputCompareInitStructure;
    TIM_OutputCompareInitStructure.TIM_OCMode       = TIM_OCMode_PWM1;
    TIM_OutputCompareInitStructure.TIM_Pulse        = 0;
    TIM_OutputCompareInitStructure.TIM_OCPolarity   = TIM_OCPolarity_High;
    TIM_OutputCompareInitStructure.TIM_OutputState  = TIM_OutputState_Enable;
    TIM_OutputCompareInitStructure.TIM_OCIdleState  = TIM_OCIdleState_Reset;
    TIM_OutputCompareInitStructure.TIM_OCNPolarity  = TIM_OCNPolarity_High;
    TIM_OutputCompareInitStructure.TIM_OutputNState = TIM_OutputNState_Disable;
    TIM_OutputCompareInitStructure.TIM_OCNIdleState = TIM_OCNIdleState_Reset;
    TIM_OC1Init(TIM1, &TIM_OutputCompareInitStructure);
    /* Pitfall: without preload, mid-period duty changes caused glitch pulses */
    TIM_OC1PreloadConfig(TIM1, TIM_OCPreload_Enable);
    /* Required on advanced timer TIM1 */
    TIM_CtrlPWMOutputs(TIM1, ENABLE);
    TIM_Cmd(TIM1, ENABLE);
}

/**
  * @brief  [Driver] Right motor PWM, TIM4_CH1 (PB6), 10 kHz.
  * @param  None
  * @retval None
  */
static void Motor_Right_PWM_Init(void)
{
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_6;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
    TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInitStructure.TIM_CounterMode   = TIM_CounterMode_Up;
    TIM_TimeBaseInitStructure.TIM_Period        = 100 - 1;
    TIM_TimeBaseInitStructure.TIM_Prescaler     = 72 - 1;
    TIM_TimeBaseInit(TIM4, &TIM_TimeBaseInitStructure);

    TIM_OCInitTypeDef TIM_OutputCompareInitStructure;
    TIM_OutputCompareInitStructure.TIM_OCMode      = TIM_OCMode_PWM1;
    TIM_OutputCompareInitStructure.TIM_Pulse       = 0;
    TIM_OutputCompareInitStructure.TIM_OCPolarity  = TIM_OCPolarity_High;
    TIM_OutputCompareInitStructure.TIM_OutputState = TIM_OutputState_Enable;
    TIM_OutputCompareInitStructure.TIM_OCIdleState = TIM_OCIdleState_Reset;
    TIM_OC1Init(TIM4, &TIM_OutputCompareInitStructure);
    TIM_OC1PreloadConfig(TIM4, TIM_OCPreload_Enable);
    TIM_Cmd(TIM4, ENABLE);
}

/**
  * @brief  [Driver] Initialize both motors.
  * @param  None
  * @retval None
  */
void Double_Motors_Init(void)
{
    Motor_GPIO_Init();
    Motor_Left_PWM_Init();
    Motor_Right_PWM_Init();
}

/**
  * @brief  [Driver] Set both motor duties. 0 = short brake.
  * @param  Left_Speed: duty, -100..100
  * @param  Right_Speed: duty, -100..100
  * @retval None
  */
void Motor_Speed_Set(int16_t Left_Speed, int16_t Right_Speed)
{
    if (Left_Speed  >  100) Left_Speed  =  100;
    if (Left_Speed  < -100) Left_Speed  = -100;
    if (Right_Speed >  100) Right_Speed =  100;
    if (Right_Speed < -100) Right_Speed = -100;
    if(Left_Speed == 0)
    {
        GPIO_WriteBit(GPIOA, GPIO_Pin_9,  Bit_SET);
        GPIO_WriteBit(GPIOA, GPIO_Pin_10, Bit_SET);
    }
    else
    {
        GPIO_WriteBit(GPIOA, GPIO_Pin_9,  Left_Speed > 0 ? Bit_RESET : Bit_SET);
        GPIO_WriteBit(GPIOA, GPIO_Pin_10, Left_Speed > 0 ? Bit_SET   : Bit_RESET);
    }
    
    if(Right_Speed == 0)
    {
        GPIO_WriteBit(GPIOB, GPIO_Pin_5, Bit_SET);
        GPIO_WriteBit(GPIOB, GPIO_Pin_7, Bit_SET);
    }
    else
    {
        GPIO_WriteBit(GPIOB, GPIO_Pin_5, Right_Speed > 0 ? Bit_SET   : Bit_RESET);
        GPIO_WriteBit(GPIOB, GPIO_Pin_7, Right_Speed > 0 ? Bit_RESET : Bit_SET);
    }

    uint16_t Left_PWM  = (uint16_t)(Left_Speed  < 0 ? -Left_Speed  : Left_Speed)  * 99 / 100;
    TIM_SetCompare1(TIM1, Left_PWM);

    uint16_t Right_PWM = (uint16_t)(Right_Speed < 0 ? -Right_Speed : Right_Speed) * 99 / 100;
    TIM_SetCompare1(TIM4, Right_PWM);
}



