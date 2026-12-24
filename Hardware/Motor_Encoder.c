#include "stm32f10x.h"
#include "SYSTEM_TIM.h"

static volatile int64_t encoder_l = 0;
static volatile int64_t encoder_r = 0;
static volatile int8_t  direction_l = 1;     // +-1 = direction, +-2 = just reversed
static volatile int8_t  direction_r = 1;
static volatile uint64_t t0_l = 0, t1_l = 0; // Last and previous edge time (us)
static volatile uint64_t t0_r = 0, t1_r = 0;

/**
  * @brief  [Driver] Encoder pins: A phase on PB3/PB14 to EXTI, B phase on PB4/PB15.
  * @param  None
  * @retval None
  */
static void Encoder_GPIO_Init(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB,ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO,ENABLE);

    GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable, ENABLE); // Free PB3/PB4, keep SWD

    GPIO_InitTypeDef    GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_InitStructure.GPIO_Pin =  GPIO_Pin_3 | GPIO_Pin_4 | GPIO_Pin_14 | GPIO_Pin_15;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;

    GPIO_Init(GPIOB, &GPIO_InitStructure);

    GPIO_EXTILineConfig(GPIO_PortSourceGPIOB, GPIO_PinSource3);
    GPIO_EXTILineConfig(GPIO_PortSourceGPIOB, GPIO_PinSource14);
}

/**
  * @brief  [Driver] EXTI on both edges of phase A.
  * @param  None
  * @retval None
  */
static void Encoder_EXTI_Init(void)
{
    EXTI_InitTypeDef    EXTI_InitStructure;
    EXTI_InitStructure.EXTI_Line    = EXTI_Line3 | EXTI_Line14;
    EXTI_InitStructure.EXTI_LineCmd = ENABLE;
    EXTI_InitStructure.EXTI_Mode    = EXTI_Mode_Interrupt;
    EXTI_InitStructure.EXTI_Trigger = EXTI_Trigger_Rising_Falling;

    EXTI_Init(&EXTI_InitStructure);
}

/**
  * @brief  [Driver] NVIC for EXTI3 and EXTI15_10.
  * @param  None
  * @retval None
  */
static void Encoder_NVIC_Init(void)
{
    NVIC_InitTypeDef NVIC_InitStructure;
    NVIC_InitStructure.NVIC_IRQChannel = EXTI3_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;

    NVIC_Init(&NVIC_InitStructure);

    NVIC_InitStructure.NVIC_IRQChannel = EXTI15_10_IRQn;
    NVIC_Init(&NVIC_InitStructure);
}

/**
  * @brief  [Driver] Initialize both encoders.
  * @param  None
  * @retval None
  */
void Encoder_Init(void)
{
    Encoder_GPIO_Init();
    Encoder_EXTI_Init();
    Encoder_NVIC_Init();
}

/**
  * @brief  [Driver] Left wheel speed by the T method (time between edges).
  *         Uses the longer of the last period and the time since the last edge,
  *         so the speed decays to 0 when the wheel stops.
  * @param  None
  * @retval Wheel speed (rad/s)
  */
float Encoder_Get_L_Speed(void)
{
    __disable_irq();
    int8_t   dir = direction_l;
    uint64_t t0  = t0_l;
    uint64_t t1  = t1_l;
    __enable_irq();

    if(dir == +2 || dir == -2) return 0.0f;

    uint64_t now = System_GetUs();
    float T = (t0 - t1 > now - t0) ?
              (t0 - t1) * 1.0e-6f :
              (now - t0) * 1.0e-6f;

    return (float) dir / T / 22.0f / (30613.0f / 1500.0f) * 6.2831853f;
}

/**
  * @brief  [Driver] Right wheel speed, see Encoder_Get_L_Speed().
  * @param  None
  * @retval Wheel speed (rad/s)
  */
float Encoder_Get_R_Speed(void)
{
    __disable_irq();
    int8_t   dir = direction_r;
    uint64_t t0  = t0_r;
    uint64_t t1  = t1_r;
    __enable_irq();

    if(dir == +2 || dir == -2) return 0.0f;

    uint64_t now = System_GetUs();
    float T = (t0 - t1 > now - t0) ?
              (t0 - t1) * 1.0e-6f :
              (now - t0) * 1.0e-6f;

    return (float) dir / T / 22.0f / (30613.0f / 1500.0f) * 6.2831853f;
}



/**
  * @brief  [Driver] Accumulated edge count.
  * @param  None
  * @retval Edge count
  */
int32_t Encoder_Get_L_Position(void)
{
    return (int32_t)encoder_l;
}

/**
  * @brief  [Driver] Accumulated edge count.
  * @param  None
  * @retval Edge count
  */
int32_t Encoder_Get_R_Position(void)
{
    return (int32_t)encoder_r;
}

/**
  * @brief  [Driver] Right encoder edge: timestamp, direction from A/B, count.
  * @param  None
  * @retval None
  */
void EXTI3_IRQHandler(void)
{
    if(EXTI_GetFlagStatus(EXTI_Line3) == SET)
    {
        EXTI_ClearFlag(EXTI_Line3);
        t1_r = t0_r;
        t0_r = System_GetUs();

        uint8_t a = GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_3);
        uint8_t b = GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_4);

        if((a == Bit_SET && b == Bit_RESET) || (a == Bit_RESET && b == Bit_SET))
        {
            encoder_r++;
            direction_r = (direction_r < 0) ? +2 : 1;
        }
        else
        {
            encoder_r--;
            direction_r = (direction_r > 0) ? -2 : -1;
        }
        EXTI_ClearFlag(EXTI_Line3);
    }
}

/**
  * @brief  [Driver] Left encoder edge. Mounted mirrored, so the sign is inverted.
  * @param  None
  * @retval None
  */
void EXTI15_10_IRQHandler(void)
{
    if(EXTI_GetFlagStatus(EXTI_Line14) == SET)
    {
        EXTI_ClearFlag(EXTI_Line14);

        t1_l = t0_l;
        t0_l = System_GetUs();

        uint8_t a = GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_14);
        uint8_t b = GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_15);

        if((a == Bit_SET && b == Bit_RESET) || (a == Bit_RESET && b == Bit_SET))
        {
            encoder_l--;
            direction_l = (direction_l > 0) ? -2 : -1;
        }
        else
        {
            encoder_l++;
            direction_l = (direction_l < 0) ? +2 : 1;
        }
    }
}

