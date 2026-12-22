#include "stm32f10x.h"

void LED_GPIO_Init(void)
{
    /* 开启GPIOA时钟，PA4/PA5/PA6均属于GPIOA，挂载APB2总线 */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

    GPIO_InitTypeDef GPIO_InitStructure;

    /* 三个引脚模式相同，用|合并，一次Init即可
     * 推挽输出：主动驱动高低电平，适合控制LED */
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_4 | GPIO_Pin_5 | GPIO_Pin_6;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;

    GPIO_Init(GPIOA, &GPIO_InitStructure);
}

/**
 * ================================================================
 * [监控层接口] 设置三个LED的亮灭状态
 * ================================================================
 *
 * 参数：
 *   led1 → PA4，非零=亮，零=灭
 *   led2 → PA5，非零=亮，零=灭
 *   led3 → PA6，非零=亮，零=灭
 *
 * 调用示例：
 *   LED_GPIO_SetBits(1,1,1);  // 三灯全亮
 *   LED_GPIO_SetBits(0,1,1);  // 两灯亮
 *   LED_GPIO_SetBits(0,0,1);  // 一灯亮
 *   LED_GPIO_SetBits(0,0,0);  // 全灭
 *
 */
void LED_GPIO_SetBits(uint8_t led1, uint8_t led2, uint8_t led3)
{
    GPIO_WriteBit(GPIOA, GPIO_Pin_4, led1 ? Bit_SET : Bit_RESET);
    GPIO_WriteBit(GPIOA, GPIO_Pin_5, led2 ? Bit_SET : Bit_RESET);
    GPIO_WriteBit(GPIOA, GPIO_Pin_6, led3 ? Bit_SET : Bit_RESET);
}
