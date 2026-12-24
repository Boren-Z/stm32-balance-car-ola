#include "stm32f10x.h"
#include "debugging_USART.h"
#include "ADC_Battery.h"
#include "GPIO_LED.h"
#include "SYSTEM_TIM.h"
#include "Task_Manager.h"
#include "Motor_PWM.h"
#include "Motor_Encoder.h"
#include "I2C_MPU6050.h"
#include "ComplementaryFilter.h"
#include "EncoderFeedback.h"
#include "Control_Arrangement.h"
#include <stdio.h>

/**
  * @brief  [Scheduler] Initialize all modules, then run the task scheduler forever.
  * @param  None
  * @retval Never returns
  */
int main(void)
{
    /* Before any NVIC_Init() */
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    LED_GPIO_Init();
    Debugging_USART_Init();
    Debugging_USART_SendString("step1: USART OK\r\n");
    ADC_Battery_TIM_Init();
    Debugging_USART_SendString("step2: ADC_TIM OK\r\n");
    ADC_Battery_Init();
    Debugging_USART_SendString("step3: ADC OK\r\n");    
    NVIC_Battery_Init();
    Debugging_USART_SendString("step4: NVIC_Battery OK\r\n");
    System_Init();
    Debugging_USART_SendString("step6: System OK\r\n");
    Double_Motors_Init();
    Debugging_USART_SendString("step7: Motors OK\r\n");
    Encoder_Init();
    Debugging_USART_SendString("step8: Encoder OK\r\n");
    I2C_MPU6050_Init();
    Debugging_USART_SendString("step9: MPU6050 OK\r\n");
    ComplementaryFilter_Init();
    Debugging_USART_SendString("step10: Filter OK\r\n");
    Control_Init();
    Debugging_USART_SendString("step11: Control OK\r\n");

    
    /* PA11 start/stop button */
    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_11;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_IPU;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);
    
    while(1)
    {
        Task_Manager_Run();
    }
}

