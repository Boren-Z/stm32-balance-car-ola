#include "stm32f10x.h"

/* ============================================================
 * 新方案：SysTick微秒级时基
 * SysTick是ARM Cortex-M3内核自带定时器，不占用任何片上外设
 * TIM1/2/3/4全部释放给业务使用
 * ============================================================ */

/* VAR：内部状态 */
static volatile uint64_t System_Tick_Ms = 0;   // 毫秒计数
static float us_per_mini_tick = 0.0f;          // 每个SysTick计数对应多少微秒


uint32_t System_GetTick(void)
{
    return (uint32_t)System_Tick_Ms;
}

/**
 * ================================================================
 * [调度层] SysTick初始化（替代TIM_System_Schedule+NVIC_System_Init）
 * ================================================================
 */
void System_Init(void)
{
    RCC_ClocksTypeDef clockinfo = {0};
    RCC_GetClocksFreq(&clockinfo);

    uint32_t load = clockinfo.HCLK_Frequency / 1000 - 1;  // 1ms周期
    SysTick->LOAD = load;
    SysTick->VAL  = 0;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk    // AHB时钟源
                  | SysTick_CTRL_TICKINT_Msk      // 使能中断
                  | SysTick_CTRL_ENABLE_Msk;      // 使能计数

    SCB->SHP[7] = 0;  // SysTick优先级最高

    us_per_mini_tick = 1000.0f / (load + 1);
}

/**
 * ================================================================
 * [调度层] SysTick中断处理函数
 * ================================================================
 */
void System_Tick_Update(void)  
{
    System_Tick_Ms++;
}



/**
 * ================================================================
 * [调度层] 获取微秒时间戳（新增）
 * ================================================================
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
        // 溢出已发生但中断被挂起：重新读VAL确保是新周期的值，毫秒在局部补1
        mini_tick = SysTick->VAL;
        tick++;
    }
    __set_PRIMASK(primask);

    tick *= 1000;
    tick += (uint32_t)((SysTick->LOAD - mini_tick) * us_per_mini_tick);
    return tick;
}


