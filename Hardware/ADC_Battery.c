#include "stm32f10x.h"

static volatile uint16_t Voltage_Anal;   // ADC原始值，0~4095
static volatile uint8_t  JEOC_Status;    // 新数据标志位，1=有新数据


static volatile float Vbat = 0.0f;
/* ----------------------------------------------------------------
 * [反馈处理层接口] 获取原始ADC值
 * ---------------------------------------------------------------- */
uint16_t Battery_GetVoltageAnal(void)
{
    return Voltage_Anal;
}

/* ----------------------------------------------------------------
 * [反馈处理层接口] 获取换算后的实际电压值
 * ---------------------------------------------------------------- */
float Battery_GetVoltage(void)
{
    return Vbat;
}

/* ----------------------------------------------------------------
 * [调度层接口] 查询是否有新的ADC数据
 *
 * 读取后自动清零——防止同一次数据被主循环重复处理。
 * 这是"消费型flag"的标准写法：
 *   中断举旗(JEOC_Status=1) → 主循环消费(读走并清零) → 等待下次中断
 *
 * 【前后台模型的体现】
 *   中断（前台）：只负责采数据、举旗，越快越好
 *   主循环（后台）：看到旗子才执行业务逻辑（比较阈值、控制LED）
 *   中断不直接控制LED，避免中断里执行过多逻辑影响实时性
 * ---------------------------------------------------------------- */
uint8_t Battery_GetFlag(void)
{
    uint8_t temp = JEOC_Status;
    JEOC_Status = 0;          // 读完清零，防止重复消费
    return temp;
}

void ADC_Battery_TIM_Init(void)
{
    /* [1] 开启TIM2时钟
     * TIM2挂载APB1总线（低速，最高36MHz，经倍频后72MHz提供给TIM） */
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);

    /* [2] 配置时基参数 */
    TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;

    TIM_TimeBaseInitStructure.TIM_Prescaler     = 72 - 1;               // 72MHz→1MHz，每计数1μs
    TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;         // 时钟分割，保持默认
    TIM_TimeBaseInitStructure.TIM_CounterMode   = TIM_CounterMode_Up;   // 向上计数，0→ARR溢出
    TIM_TimeBaseInitStructure.TIM_Period        = 10000 - 1;            // 10000μs = 10ms溢出

    TIM_TimeBaseInit(TIM2, &TIM_TimeBaseInitStructure);

    /* [3] 配置TRGO输出源为Update事件
     * 每次计数器溢出（Update事件）时，TRGO向ADC发出触发信号
     * 注意：TIM_TRGOSource_Enable ≠ 使能TRGO，而是"启动时触发一次" */
    TIM_SelectOutputTrigger(TIM2, TIM_TRGOSource_Update);

    /* [4] 使能TIM2，开始计数
     * 使能后计数器从0开始，每10ms产生一次Update事件和TRGO信号 */
    TIM_Cmd(TIM2, ENABLE);
}

void ADC_Battery_Init(void)
{
    /* [1] 开启ADC1和GPIOB时钟（均挂载APB2总线） */
    // ADC时钟 = PCLK2(72MHz)/6 = 12MHz，不超过14MHz上限
    // 原来没配置，复位默认PCLK2/2=36MHz，超频2.5倍导致转换不准
    RCC_ADCCLKConfig(RCC_PCLK2_Div6);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_ADC1,  ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    /* [2] PB0配置为模拟输入
     * 模拟输入不需要配置Speed，GPIO_Mode_AIN下该参数无意义 */
    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AIN;
    GPIO_InitStructure.GPIO_Pin  = GPIO_Pin_0;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    /* [3] 配置注入组通道（注入组专属函数，不在ADC_InitTypeDef里）
     * 通道8对应PB0，注入序列第1位，采样时间7.5个周期
     * 信号源阻抗低（R6+R14并联≈2kΩ），采样时间不需要太长 */
    // 采样时间239.5周期（12MHz下约20us）：分压网络等效内阻≈5.1k//3.3k≈2kΩ，
    // 1.5周期只允许约0.4kΩ信号源，采样电容充不满→读数偏低。10ms才采一次，长采样无代价
    ADC_InjectedChannelConfig(ADC1, ADC_Channel_8, 1, ADC_SampleTime_239Cycles5);

    /* [4] 配置注入组外部触发源为TIM2_TRGO（注入组专属函数）
     * TIM2_TRGO只在注入组触发源列表里，规则组列表里没有它
     * 这是选择注入组而非规则组的根本原因（硬件约束决定） */
    ADC_ExternalTrigInjectedConvConfig(ADC1, ADC_ExternalTrigInjecConv_T2_TRGO);

    /* [5] 配置ADC基本参数（规则组参数，对注入组无影响）
     * ExternalTrigConv设为None，明确表示规则组不使用外部触发 */
    ADC_InitTypeDef ADC_InitStructure;
    ADC_InitStructure.ADC_ContinuousConvMode = DISABLE;              // 单次转换，由TIM触发，不自动连续
    ADC_InitStructure.ADC_DataAlign          = ADC_DataAlign_Right;  // 右对齐，结果在低12位，直接读0~4095
    ADC_InitStructure.ADC_ExternalTrigConv   = ADC_ExternalTrigConv_None; // 规则组不用外部触发
    ADC_InitStructure.ADC_Mode               = ADC_Mode_Independent; // 独立模式，ADC1独立工作
    ADC_InitStructure.ADC_NbrOfChannel       = 1;                    // 规则组转换1个通道
    ADC_InitStructure.ADC_ScanConvMode       = DISABLE;              // 单通道不需要扫描模式
    ADC_Init(ADC1, &ADC_InitStructure);                              // 必须调用Init才能生效！

    /* [6] 使能ADC1
     * 必须先使能，后面的校准和触发配置才有效 */
    ADC_Cmd(ADC1, ENABLE);

    /* [7] ADC自校准
     * 消除内部电容误差，提高转换精度，上电必须执行一次
     * SET=校准进行中（继续等），RESET=校准完成（退出循环）
     * 口诀：等到"好了"才动手 */
    ADC_ResetCalibration(ADC1);                         // 先复位校准寄存器（参考手册推荐流程）
    while(ADC_GetResetCalibrationStatus(ADC1) == SET);
    ADC_StartCalibration(ADC1);
    while(ADC_GetCalibrationStatus(ADC1) == SET);

    /* [8] 使能注入组外部触发
     * 必须在ADC_Cmd(ENABLE)之后调用才有效
     * 使能后TIM2_TRGO信号才能真正触发ADC开始转换 */
    ADC_ExternalTrigInjectedConvCmd(ADC1, ENABLE);

    /* [9] 使能JEOC中断
     * 注入组转换完成时触发中断，在IRQHandler里读取JDR1结果 */
    ADC_ITConfig(ADC1, ADC_IT_JEOC, ENABLE);
}

void NVIC_Battery_Init(void)
{
    NVIC_InitTypeDef NVIC_InitStructure;
    NVIC_InitStructure.NVIC_IRQChannel                   = ADC1_2_IRQn; // ADC1和ADC2共用中断通道
    NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 2;           // 低于TIM3时基(0)
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 2;
    NVIC_Init(&NVIC_InitStructure);
}


/**
 * ================================================================
 * [驱动层] ADC注入组转换完成中断处理函数
 * ================================================================
 *
 * 触发条件：ADC1注入组转换完成（JEOC标志位置位）
**/
void ADC1_2_IRQHandler(void)
{
    if(ADC_GetFlagStatus(ADC1, ADC_FLAG_JEOC) == SET)
    {
        /* 读取原始ADC值 */
        Voltage_Anal = ADC_GetInjectedConversionValue(ADC1, ADC_InjectedChannel_1);

        /* 直接换算成浮点电压（对齐标准代码） */
        // 一阶低通（10ms采样，α=0.05 → 时间常数约0.2s）：滤掉电机电流造成的纹波，
        // 否则电量灯会在档位边界来回闪
        float v_now = Voltage_Anal / 4095.0f * 8.4f;
        if(Vbat == 0.0f) Vbat = v_now;
        else             Vbat += 0.05f * (v_now - Vbat);

        /* 举旗通知 */
        JEOC_Status = 1;

        ADC_ClearITPendingBit(ADC1, ADC_IT_JEOC);
    }
}


