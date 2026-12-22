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

static void Task_Debug(void)
{
    // 命令解析：每次主循环都扫一遍接收缓冲（非阻塞）
    Online_Tuning_Poll();

    // 遥测：10ms一帧（100Hz），76+4字节在115200下约7.0ms，DMA发送不占CPU
    static uint32_t last_telemetry = 0;
    uint32_t now = System_GetTick();
    if(now - last_telemetry >= 10)
    {
        last_telemetry = now;
        Online_Tuning_SendTelemetry();
    }
}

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



void Task_Manager_Run(void)
{
    Task_Motor();
    Task_Battery();
    Task_IMU();
    Task_Control();
    Task_Debug();
}

