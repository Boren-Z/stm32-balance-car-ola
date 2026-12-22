#include "stm32f10x.h"
#include <stdio.h>
#include <string.h>

static void report_error(const char *msg);
void Debugging_USART_SendByte(uint8_t info);

/* ----------------------------------------------------------------
 * 在线调参新增：接收环形缓冲 + DMA发送缓冲
 *
 * 【为什么接收要用中断+环形缓冲】
 *   上位机随时可能发命令，阻塞式Receivebyte()会卡死主循环
 *   中断只负责把字节塞进缓冲（举旗），主循环再慢慢解析（消费）
 *   RX_Head只在中断里写，RX_Tail只在主循环里写 → 单生产者单消费者，无需关中断
 *
 * 【为什么发送要用DMA】
 *   115200波特率下每字节约87us，一帧80字节遥测（19通道）≈7.0ms
 *   用阻塞SendBytes会把1ms的电机环卡住4ms
 *   DMA搬运期间CPU继续跑控制，发送不占用CPU时间
 * ---------------------------------------------------------------- */

#define RX_BUF_SIZE   128                   // 必须是2的幂，方便用&取模
#define TX_DMA_SIZE   96

static volatile uint8_t  RX_Buf[RX_BUF_SIZE];
static volatile uint16_t RX_Head = 0;       // 中断写
static volatile uint16_t RX_Tail = 0;       // 主循环写
static uint8_t           TX_DMA_Buf[TX_DMA_SIZE];


/**
  * @brief  DMA正在搬运：通道已使能且尚未传输完成
  * @param  None
  * @retval 保证当下通道（通道7已经指向CCR寄存器且成功使能），且标志位已经重置。
  */
static uint8_t DMA_TX_Busy(void)
{
    return (DMA1_Channel7->CCR & DMA_CCR1_EN) && (DMA_GetFlagStatus(DMA1_FLAG_TC7) == RESET);
}


/**
  * @brief  Debugging 串口初始化，开启外设时钟，配置TX/RX引脚，通信参数。
  *         新设计：配置DMA相关参数实现非阻塞式传输，搭配中断函数实现环形缓冲
  * @param  None
  * @retval None
  */
void Debugging_USART_Init(void)
{
    /* [1] 开启外设时钟
     * USART2 → APB1总线（低速，最高36MHz）
     * GPIOA  → APB2总线（高速，PA2/PA3均属于GPIOA）
     * 时钟不开，外设寄存器写入无效 */
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA,  ENABLE);

    GPIO_InitTypeDef GPIO_InitStructure;

    /* [2] PA2配置为复用推挽输出（TX）
     * 必须先Init TX，再Init RX，不能共用一次Init
     * 否则RX的配置会覆盖TX的配置 */
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_2;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;

    GPIO_Init(GPIOA, &GPIO_InitStructure);      // TX单独Init一次

    /* [3] PA3配置为上拉输入（RX）
     * 上拉：空闲时保持高电平，与串口空闲状态一致
     * 不用浮空：浮空在无信号时电平不确定，容易误触发 */
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_IPU;
    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_3;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;

    GPIO_Init(GPIOA, &GPIO_InitStructure);      // RX单独Init一次

    /* [4] 配置USART2通信参数（115200 8N1） */
    USART_InitTypeDef USART_InitStructure;
    USART_InitStructure.USART_BaudRate            = 115200;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    USART_InitStructure.USART_Parity              = USART_Parity_No;
    USART_InitStructure.USART_StopBits            = USART_StopBits_1;
    USART_InitStructure.USART_WordLength          = USART_WordLength_8b;


    USART_Init(USART2, &USART_InitStructure);

    /* [5] DMA发送配置（在线调参遥测用）
     * USART2_TX固定映射到DMA1通道7（参考手册DMA1请求映射表）
     * 普通模式：每次发送前重新设置长度再使能 */
    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1, ENABLE);
    DMA_InitTypeDef DMA_InitStructure;
    DMA_DeInit(DMA1_Channel7);

    DMA_InitStructure.DMA_PeripheralBaseAddr = (uint32_t)&USART2->DR;
    DMA_InitStructure.DMA_MemoryBaseAddr     = (uint32_t)TX_DMA_Buf;
    DMA_InitStructure.DMA_DIR                = DMA_DIR_PeripheralDST;
    DMA_InitStructure.DMA_BufferSize         = 1;
    DMA_InitStructure.DMA_PeripheralInc      = DMA_PeripheralInc_Disable;
    DMA_InitStructure.DMA_MemoryInc          = DMA_MemoryInc_Enable;
    DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;
    DMA_InitStructure.DMA_MemoryDataSize     = DMA_MemoryDataSize_Byte;
    DMA_InitStructure.DMA_Mode               = DMA_Mode_Normal;
    DMA_InitStructure.DMA_Priority           = DMA_Priority_Medium;
    DMA_InitStructure.DMA_M2M                = DMA_M2M_Disable;


    DMA_Init(DMA1_Channel7, &DMA_InitStructure);
    USART_DMACmd(USART2, USART_DMAReq_Tx, ENABLE);

    /* [6] 接收中断配置（抢占优先级3，最低——串口交互实时性要求最低）*/
    USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);
    NVIC_InitTypeDef NVIC_InitStructure;
    NVIC_InitStructure.NVIC_IRQChannel                   = USART2_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 3;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 3;
    
    NVIC_Init(&NVIC_InitStructure);

    /* [7] 使能USART2，硬件开始工作 */
    USART_Cmd(USART2, ENABLE);
}

/**
 * ================================================================
 * [驱动层] USART2中断：只把收到的字节塞进环形缓冲
 * ================================================================
 *
 * 【ORE溢出的坑】
 *   RXNEIE使能后，ORE（溢出错误）也会触发同一个中断
 *   但USART_GetITStatus(RXNE)此时可能为RESET，不读DR就清不掉ORE
 *   → 中断反复进入，主循环被饿死
 *   所以这里RXNE或ORE任一置位都读一次DR（读SR再读DR即清ORE）
 *
 * 缓冲满时直接丢弃新字节——宁可丢一条命令，也不覆盖正在解析的数据
 * ================================================================
 */

 /**
  * @brief  USART2 ISR：只把收到的字节塞进环形缓冲
  * @param  None
  * @retval None
  */
void USART2_IRQHandler(void)
{
    if(USART_GetFlagStatus(USART2, USART_FLAG_RXNE) == SET ||
       USART_GetFlagStatus(USART2, USART_FLAG_ORE)  == SET)
    {
        uint8_t  data = (uint8_t)USART_ReceiveData(USART2);
        uint16_t next = (RX_Head + 1) & (RX_BUF_SIZE - 1);
        if(next != RX_Tail)
        {
            RX_Buf[RX_Head] = data;
            RX_Head = next;
        }
    }
}

/**
 * ================================================================
 * [驱动层] 非阻塞读取一个字节（主循环调用）
 * ================================================================
 * 返回1：读到数据，写入*out
 * 返回0：缓冲为空，立即返回，不等待
 * ================================================================
 */
uint8_t Debugging_USART_ReadByte(uint8_t *out)
{
    if(out == NULL || RX_Tail == RX_Head)
        return 0;

    *out    = RX_Buf[RX_Tail];
    RX_Tail = (RX_Tail + 1) & (RX_BUF_SIZE - 1);
    return 1;
}

/**
 * ================================================================
 * [驱动层] DMA非阻塞发送
 * ================================================================
 * 返回1：已启动DMA发送
 * 返回0：上一帧还没发完（或参数非法），本帧丢弃——遥测丢一帧无所谓
 *
 * 数据先拷进TX_DMA_Buf，调用方的局部数组可以立刻释放
 * ================================================================
 */
uint8_t Debugging_USART_SendBytes_DMA(const uint8_t *array, uint16_t size)
{
    if(array == NULL || size == 0 || size > TX_DMA_SIZE)
        return 0;
    if(DMA_TX_Busy())
        return 0;

    DMA_Cmd(DMA1_Channel7, DISABLE);        // 改长度前必须先关通道
    memcpy(TX_DMA_Buf, array, size);
    DMA_ClearFlag(DMA1_FLAG_TC7);
    DMA_SetCurrDataCounter(DMA1_Channel7, size);
    DMA_Cmd(DMA1_Channel7, ENABLE);
    return 1;
}

static void report_error(const char *msg)
{
    while (*msg != '\0')       // 遇到字符串结束符停止
    {
        Debugging_USART_SendByte(*msg);  // 只依赖最底层函数，避免递归
        msg++;                 // 指针移到下一个字符
    }
}

/**
 * ================================================================
 * [驱动层] 发送一个字节（最底层发送函数）
 * ================================================================
 *
 */
void Debugging_USART_SendByte(uint8_t info)
{
    while(DMA_TX_Busy());   // DMA正在发遥测帧时先等它发完，否则两路数据会在DR里交错
    while(USART_GetFlagStatus(USART2, USART_FLAG_TXE) == RESET);
    USART_SendData(USART2, info);
}

/**
 * ================================================================
 * [驱动层] 发送多个字节
 * ================================================================
 *
 */
void Debugging_USART_SendBytes(uint8_t *array, uint16_t size)
{
    if (array == NULL || size == 0)
    {
        report_error("[ERROR] SendBytes: invalid args\n");
        return;
    }

    for (int i = 0; i < size; i++)
    {
        Debugging_USART_SendByte(array[i]);
    }
}

/**
 * ================================================================
 * [驱动层] 发送字符串
 * ================================================================
 *
 */
void Debugging_USART_SendString(const char *string)
{
    if (string == NULL || strlen(string) == 0)
    {
        report_error("[ERROR] SendString: invalid args\n");
        return;
    }

    Debugging_USART_SendBytes((uint8_t *)string, strlen(string));
}

/**
 * ================================================================
 * [驱动层] 接收一个字节（最底层接收函数）
 * ================================================================
 *
 */
uint8_t Debugging_USART_Receivebyte(void)
{
    while (USART_GetFlagStatus(USART2, USART_FLAG_RXNE) == RESET);
    return (uint8_t)USART_ReceiveData(USART2);
}

/**
 * ================================================================
 * [驱动层] 接收多个字节
 * ================================================================
 *
 */
void Debugging_USART_Receivebytes(uint8_t *array, uint16_t size)
{
    if (array == NULL || size == 0)
    {
        report_error("[ERROR] ReceiveBytes: invalid args\n");
        return;
    }

    for (int i = 0; i < size; i++)
    {
        array[i] = Debugging_USART_Receivebyte();
    }
}

