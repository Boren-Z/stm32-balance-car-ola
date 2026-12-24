#include "stm32f10x.h"
#include "Task_Manager.h"
#include "SYSTEM_TIM.h"
#include "ADC_Battery.h"
#include "GPIO_LED.h"
#include "ComplementaryFilter.h"
#include "EncoderFeedback.h"
#include "Control_Arrangement.h"
#include "debugging_USART.h"
#include "I2C_MPU6050.h"
#include "Online_Tuning.h"
#include <stdio.h>
#include "Control_Motor.h"


/**
  * @brief  [Scheduler] Battery level on the LEDs every 10 ms, blink below 6.5 V.
  * @param  None
  * @retval None
  */
static void Task_Battery(void)
{
    static uint32_t last_battery = 0; 
    uint32_t now = System_GetTick();

    if(now - last_battery >= 10)
    {
        last_battery = now;

        float vbat = Battery_GetVoltage();

        if      (vbat > 7.9f) { LED_GPIO_SetBits(1, 1, 1); }
        else if (vbat > 7.4f) { LED_GPIO_SetBits(0, 1, 1); }
        else if (vbat > 7.0f) { LED_GPIO_SetBits(0, 0, 1); }
        else if (vbat > 6.5f) { LED_GPIO_SetBits(0, 0, 0); }
        else
        {
            static uint8_t blink_count = 0;
            blink_count++;
            if(blink_count <= 5) LED_GPIO_SetBits(1, 1, 1);
            else                 LED_GPIO_SetBits(0, 0, 0);
            if(blink_count >= 10) blink_count = 0;
        }

    }
}

/**
  * @brief  [Scheduler] IMU filter and wheel speeds every 5 ms.
  * @param  None
  * @retval None
  */
static void Task_IMU(void)
{
    static uint32_t last_imu = 0;
    uint32_t now = System_GetTick();
    if(now - last_imu >= 5)
    {
        last_imu = now;
        ComplementaryFilter_Update();
        EncoderFeedback_Update();
    }
}

/**
  * @brief  [Scheduler] Balance control every 5 ms.
  * @param  None
  * @retval None
  */
static void Task_Control(void)
{
    static uint32_t last_control = 0;
    uint32_t now = System_GetTick();
    if(now - last_control >= 5)
    {
        last_control = now;
        Control_Update();
    }
}

/**
  * @brief  [Scheduler] Command parsing every pass, telemetry every 10 ms.
  * @param  None
  * @retval None
  */
static void Task_Debug(void)
{
    Online_Tuning_Poll();

    static uint32_t last_telemetry = 0;
    uint32_t now = System_GetTick();
    if(now - last_telemetry >= 10)
    {
        last_telemetry = now;
        Online_Tuning_SendTelemetry();
    }
}

/**
  * @brief  [Scheduler] Motor speed loop every 1 ms.
  * @param  None
  * @retval None
  */
static void Task_Motor(void)
{
    static uint32_t last_motor = 0;
    uint32_t now = System_GetTick();
    if(now - last_motor >= 1)
    {
        last_motor = now;
        Control_Motor_Update();
    }
}



/**
  * @brief  [Scheduler] Run every task once; called from the main loop.
  * @param  None
  * @retval None
  */
void Task_Manager_Run(void)
{
    Task_Motor();
    Task_Battery();
    Task_IMU();
    Task_Control();
    Task_Debug();
}

