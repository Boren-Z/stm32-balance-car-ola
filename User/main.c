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

int main(void)
{
    /* [1] NVIC优先级分组（全局配置，必须最先调用）*/
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    /* [2] LED GPIO初始化*/
    LED_GPIO_Init();
    /* [3] 调试串口初始化 */
    Debugging_USART_Init();
    Debugging_USART_SendString("step1: USART OK\r\n");
    /* [4] ADC触发定时器初始化 */
    ADC_Battery_TIM_Init();
    Debugging_USART_SendString("step2: ADC_TIM OK\r\n");
    /* [5] ADC初始化*/
    ADC_Battery_Init();
    Debugging_USART_SendString("step3: ADC OK\r\n");    
    /* [6] ADC中断控制器初始化（抢占优先级2）*/
    NVIC_Battery_Init();
    Debugging_USART_SendString("step4: NVIC_Battery OK\r\n");
    /* [7] 系统时基初始化*/
    System_Init();
    Debugging_USART_SendString("step6: System OK\r\n");
    /* [9] 电机驱动初始化 */
    Double_Motors_Init();
    Debugging_USART_SendString("step7: Motors OK\r\n");
    /* [10] 编码器初始化 */
    Encoder_Init();
    Debugging_USART_SendString("step8: Encoder OK\r\n");
    /* [11] MPU6050初始化 */
    I2C_MPU6050_Init();
    Debugging_USART_SendString("step9: MPU6050 OK\r\n");
    /* [12] 互补滤波初始化 */
    ComplementaryFilter_Init();
    Debugging_USART_SendString("step10: Filter OK\r\n");
    /* [13] 控制层初始化 */
    Control_Init();
    Debugging_USART_SendString("step11: Control OK\r\n");

    
    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_11;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_IPU;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);
    
    while(1)
    {
        Task_Manager_Run();  // 调度层唯一入口，所有任务在此统一调度
    }
}

