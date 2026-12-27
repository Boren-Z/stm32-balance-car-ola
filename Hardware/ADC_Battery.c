#include "stm32f10x.h"

static volatile uint16_t Voltage_Anal;   // Raw ADC value, 0..4095
static volatile uint8_t  JEOC_Status;    // 1 = new sample


static volatile float Vbat = 0.0f;       // Battery voltage (V)

/**
  * @brief  [Feedback] Raw ADC value of the battery channel.
  * @param  None
  * @retval Raw ADC value
  */
uint16_t Battery_GetVoltageAnal(void)
{
    return Voltage_Anal;
}

/**
  * @brief  [Feedback] Battery voltage.
  * @param  None
  * @retval Battery voltage (V)
  */
float Battery_GetVoltage(void)
{
    return Vbat;
}

/**
  * @brief  [Scheduler] Check whether a new ADC sample has arrived.
  *         The flag is cleared on read, so the main loop consumes each sample once.
  * @param  None
  * @retval 1 = new sample, 0 = none
  */
uint8_t Battery_GetFlag(void)
{
    uint8_t temp = JEOC_Status;
    JEOC_Status = 0;
    return temp;
}

/**
  * @brief  [Driver] TIM2 triggers an ADC conversion every 10 ms through TRGO.
  * @param  None
  * @retval None
  */
void ADC_Battery_TIM_Init(void)
{
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);

    TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;

    TIM_TimeBaseInitStructure.TIM_Prescaler     = 72 - 1;               // 1 MHz
    TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInitStructure.TIM_CounterMode   = TIM_CounterMode_Up;
    TIM_TimeBaseInitStructure.TIM_Period        = 10000 - 1;            // 10 ms

    TIM_TimeBaseInit(TIM2, &TIM_TimeBaseInitStructure);

    TIM_SelectOutputTrigger(TIM2, TIM_TRGOSource_Update);// every overflow

    TIM_Cmd(TIM2, ENABLE);
}

/**
  * @brief  [Driver] ADC1 injected channel 8 (PB0), triggered by TIM2_TRGO.
  * @param  None
  * @retval None
  */
void ADC_Battery_Init(void)
{
    /* Pitfall: the reset default PCLK2/2 = 36 MHz overclocked the ADC, readings were off */
    RCC_ADCCLKConfig(RCC_PCLK2_Div6); // ADC max is 14, 72/6=12
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_ADC1,  ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AIN;
    GPIO_InitStructure.GPIO_Pin  = GPIO_Pin_0;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    /* Pitfall: short sample times with the ~2 kOhm divider read low */
    ADC_InjectedChannelConfig(ADC1, ADC_Channel_8, 1, ADC_SampleTime_239Cycles5);

    ADC_ExternalTrigInjectedConvConfig(ADC1, ADC_ExternalTrigInjecConv_T2_TRGO);

    ADC_InitTypeDef ADC_InitStructure;
    ADC_InitStructure.ADC_ContinuousConvMode = DISABLE;
    ADC_InitStructure.ADC_DataAlign          = ADC_DataAlign_Right;
    ADC_InitStructure.ADC_ExternalTrigConv   = ADC_ExternalTrigConv_None;
    ADC_InitStructure.ADC_Mode               = ADC_Mode_Independent;
    ADC_InitStructure.ADC_NbrOfChannel       = 1;
    ADC_InitStructure.ADC_ScanConvMode       = DISABLE;
    ADC_Init(ADC1, &ADC_InitStructure);

    ADC_Cmd(ADC1, ENABLE);

    /* Calibrate after enabling */
    ADC_ResetCalibration(ADC1);
    while(ADC_GetResetCalibrationStatus(ADC1) == SET);
    ADC_StartCalibration(ADC1);
    while(ADC_GetCalibrationStatus(ADC1) == SET);

    ADC_ExternalTrigInjectedConvCmd(ADC1, ENABLE);

    ADC_ITConfig(ADC1, ADC_IT_JEOC, ENABLE);
}

/**
  * @brief  [Driver] NVIC for the ADC interrupt.
  * @param  None
  * @retval None
  */
void NVIC_Battery_Init(void)
{
    NVIC_InitTypeDef NVIC_InitStructure;
    NVIC_InitStructure.NVIC_IRQChannel                   = ADC1_2_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 2;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 2;
    NVIC_Init(&NVIC_InitStructure);
}


/**
  * @brief  [Driver] ADC1 injected end-of-conversion interrupt.
  * @param  None
  * @retval None
  */
void ADC1_2_IRQHandler(void)
{
    if(ADC_GetFlagStatus(ADC1, ADC_FLAG_JEOC) == SET)
    {
        Voltage_Anal = ADC_GetInjectedConversionValue(ADC1, ADC_InjectedChannel_1);

        /* Pitfall: motor ripple flickered the LEDs at level boundaries, low-pass tau ~0.2 s */
        float v_now = Voltage_Anal / 4095.0f * 8.4f;
        if(Vbat == 0.0f) Vbat = v_now;
        else             Vbat += 0.05f * (v_now - Vbat);

        JEOC_Status = 1;

        ADC_ClearITPendingBit(ADC1, ADC_IT_JEOC);
    }
}

