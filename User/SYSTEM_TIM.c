#include "stm32f10x.h"


/* VAR */
static volatile uint64_t System_Tick_Ms = 0;   // ms since start
static float us_per_mini_tick = 0.0f;          // us per SysTick count


/**
  * @brief  [Scheduler] Milliseconds since start.
  * @param  None
  * @retval Time (ms)
  */
uint32_t System_GetTick(void)
{
    return (uint32_t)System_Tick_Ms;
}

/**
  * @brief  [Scheduler] SysTick 1 ms interrupt at the highest priority.
  * @param  None
  * @retval None
  */
void System_Init(void)
{
    RCC_ClocksTypeDef clockinfo = {0};
    RCC_GetClocksFreq(&clockinfo);

    uint32_t load = clockinfo.HCLK_Frequency / 1000 - 1;
    SysTick->LOAD = load;
    SysTick->VAL  = 0;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk    // HCLK
                  | SysTick_CTRL_TICKINT_Msk
                  | SysTick_CTRL_ENABLE_Msk;

    SCB->SHP[7] = 0;  // Highest priority

    us_per_mini_tick = 1000.0f / (load + 1);
}

/**
  * @brief  [Scheduler] Called from SysTick_Handler() every 1 ms.
  * @param  None
  * @retval None
  */
void System_Tick_Update(void)  
{
    System_Tick_Ms++;
}



/**
  * @brief  [Scheduler] Microsecond timestamp.
  * @param  None
  * @retval Time (us)
  */
uint64_t System_GetUs(void)
{
    uint64_t tick;
    uint32_t mini_tick;
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    tick      = System_Tick_Ms;
    mini_tick = SysTick->VAL;
    if(SCB->ICSR & SCB_ICSR_PENDSTSET_Msk)
    {
        // Wrapped but the tick IRQ is still pending: re-read and add 1 ms
        mini_tick = SysTick->VAL;
        tick++;
    }
    __set_PRIMASK(primask);

    tick *= 1000;
    tick += (uint32_t)((SysTick->LOAD - mini_tick) * us_per_mini_tick);
    return tick;
}


