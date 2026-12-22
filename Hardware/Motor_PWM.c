#include "stm32f10x.h"
/**
 * ================================================================
 * [驱动层-内部] 电机方向控制GPIO初始化（static，外部不可见）
 * ================================================================
 *
 */
static void Motor_GPIO_Init(void)
{
    /* GPIOA和GPIOB均挂载APB2总线 */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    GPIO_InitTypeDef GPIO_InitStructure;  // 只声明一次，后续直接复用

    /* PA1(STBY) + PA9(L_IN1) + PA10(L_IN2) 合并一次Init
     * 三个引脚模式相同，可以用|合并 */
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_1 | GPIO_Pin_9 | GPIO_Pin_10;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* PB5(R_IN1) + PB7(R_IN2) */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_5 | GPIO_Pin_7;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    /* 使能TB6612，STBY拉高，否则电机不工作 */
    GPIO_WriteBit(GPIOA, GPIO_Pin_1, Bit_SET);
}

/**
 * ================================================================
 * [驱动层-内部] 左电机PWM初始化（TIM1_CH1，PA8）（static）
 * ================================================================
 *
 */
static void Motor_Left_PWM_Init(void)
{
    /* TIM1挂载APB2总线（高速），PA8也在APB2 */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM1, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

    /* PA8配置为复用推挽输出
     * TIM1外设控制PA8输出PWM波形，CPU不参与 */
    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_8;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* 时基配置：72MHz/72/100 = 10kHz PWM频率 */
    TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
    TIM_TimeBaseInitStructure.TIM_ClockDivision     = TIM_CKD_DIV1;
    TIM_TimeBaseInitStructure.TIM_CounterMode        = TIM_CounterMode_Up;
    TIM_TimeBaseInitStructure.TIM_Period             = 100 - 1;   // ARR=99
    TIM_TimeBaseInitStructure.TIM_Prescaler          = 72 - 1;    // 72MHz→1MHz
    TIM_TimeBaseInitStructure.TIM_RepetitionCounter  = 0;         // TIM1专属，普通PWM填0
    TIM_TimeBaseInit(TIM1, &TIM_TimeBaseInitStructure);

    /* 输出比较配置：PWM1模式，初始占空比0 */
    TIM_OCInitTypeDef TIM_OutputCompareInitStructure;
    TIM_OutputCompareInitStructure.TIM_OCMode       = TIM_OCMode_PWM1;
    TIM_OutputCompareInitStructure.TIM_Pulse        = 0;                        // CCR初始值，运行时由Motor_Speed_Set更新
    TIM_OutputCompareInitStructure.TIM_OCPolarity   = TIM_OCPolarity_High;
    TIM_OutputCompareInitStructure.TIM_OutputState  = TIM_OutputState_Enable;
    TIM_OutputCompareInitStructure.TIM_OCIdleState  = TIM_OCIdleState_Reset;
    /* 互补通道：不使用，全部禁用 */
    TIM_OutputCompareInitStructure.TIM_OCNPolarity  = TIM_OCNPolarity_High;
    TIM_OutputCompareInitStructure.TIM_OutputNState = TIM_OutputNState_Disable;
    TIM_OutputCompareInitStructure.TIM_OCNIdleState = TIM_OCNIdleState_Reset;
    TIM_OC1Init(TIM1, &TIM_OutputCompareInitStructure);
    /*  两个 PWM 初始化函数都没有启用 OC 预装载寄存器。不启用时，TIM_SetCompare1 的更新立即生效（可能在 PWM
  周期中途），导致当前脉冲被截断或延长，产生毛刺电流。*/
    TIM_OC1PreloadConfig(TIM1, TIM_OCPreload_Enable);
    /* TIM1高级定时器必须调用，否则PWM无输出 */
    TIM_CtrlPWMOutputs(TIM1, ENABLE);
    TIM_Cmd(TIM1, ENABLE);
}

/**
 * ================================================================
 * [驱动层-内部] 右电机PWM初始化（TIM4_CH1，PB6）（static）
 * ================================================================
 *
 */
static void Motor_Right_PWM_Init(void)
{
    /* TIM4挂载APB1总线（低速），PB6在APB2 */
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
    /* 注意：TIM4是通用定时器，没有TIM_RepetitionCounter */
    TIM_TimeBaseInit(TIM4, &TIM_TimeBaseInitStructure);

    TIM_OCInitTypeDef TIM_OutputCompareInitStructure;
    TIM_OutputCompareInitStructure.TIM_OCMode      = TIM_OCMode_PWM1;
    TIM_OutputCompareInitStructure.TIM_Pulse       = 0;
    TIM_OutputCompareInitStructure.TIM_OCPolarity  = TIM_OCPolarity_High;
    TIM_OutputCompareInitStructure.TIM_OutputState = TIM_OutputState_Enable;
    TIM_OutputCompareInitStructure.TIM_OCIdleState = TIM_OCIdleState_Reset;
    /* 注意：TIM4没有互补输出，不需要OCN相关参数 */
    TIM_OC1Init(TIM4, &TIM_OutputCompareInitStructure);
    /*  两个 PWM 初始化函数都没有启用 OC 预装载寄存器。不启用时，TIM_SetCompare1 的更新立即生效（可能在 PWM
  周期中途），导致当前脉冲被截断或延长，产生毛刺电流。*/
    TIM_OC1PreloadConfig(TIM4, TIM_OCPreload_Enable);
    /* 注意：TIM4不需要TIM_CtrlPWMOutputs() */
    TIM_Cmd(TIM4, ENABLE);
}

/**
 * ================================================================
 * [驱动层] 双电机初始化（对外Action接口）
 * ================================================================
 *
 */
void Double_Motors_Init(void)
{
    Motor_GPIO_Init();
    Motor_Left_PWM_Init();
    Motor_Right_PWM_Init();
}

/**
 * ================================================================
 * [驱动层] 设置双电机速度（对外Set接口，算法层唯一调用点）
 * ================================================================
 *
 */
void Motor_Speed_Set(int16_t Left_Speed, int16_t Right_Speed)
{
    /* 防御性编程：限幅，防止超出PWM范围 */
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

    /* 左电机PWM更新：取绝对值转换为CCR */
    uint16_t Left_PWM  = (uint16_t)(Left_Speed  < 0 ? -Left_Speed  : Left_Speed)  * 99 / 100;
    TIM_SetCompare1(TIM1, Left_PWM);

    /* 右电机PWM更新 */
    uint16_t Right_PWM = (uint16_t)(Right_Speed < 0 ? -Right_Speed : Right_Speed) * 99 / 100;
    TIM_SetCompare1(TIM4, Right_PWM);
}



