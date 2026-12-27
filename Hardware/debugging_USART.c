#include "stm32f10x.h"
#include <stdio.h>
#include <string.h>

static void report_error(const char *msg);
void Debugging_USART_SendByte(uint8_t info);

/* RX: ISR fills a ring buffer, main loop parses (single producer/consumer, no lock).
 * TX: DMA.
 * Pitfall: a blocking send of an 80-byte frame (~7 ms) stalled the 1 ms motor loop. */

#define RX_BUF_SIZE   128                   // Power of 2
#define TX_DMA_SIZE   96

static volatile uint8_t  RX_Buf[RX_BUF_SIZE];
static volatile uint16_t RX_Head = 0;       // ISR only
static volatile uint16_t RX_Tail = 0;       // Main loop only
static uint8_t           TX_DMA_Buf[TX_DMA_SIZE];


/**
  * @brief  [Driver] Check whether a DMA transfer is in progress.
  * @param  None
  * @retval 1 = busy, 0 = idle
  */
static uint8_t DMA_TX_Busy(void)
{
    return (DMA1_Channel7->CCR & DMA_CCR1_EN) && (DMA_GetFlagStatus(DMA1_FLAG_TC7) == RESET);
}


/**
  * @brief  [Driver] USART2 (PA2 TX, PA3 RX), 115200 8N1, DMA TX, RX interrupt.
  * @param  None
  * @retval None
  */
void Debugging_USART_Init(void)
{
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA,  ENABLE);

    GPIO_InitTypeDef GPIO_InitStructure;

    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_2;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;

    GPIO_Init(GPIOA, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_IPU;
    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_3;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;

    GPIO_Init(GPIOA, &GPIO_InitStructure);

    USART_InitTypeDef USART_InitStructure;
    USART_InitStructure.USART_BaudRate            = 115200;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    USART_InitStructure.USART_Parity              = USART_Parity_No;
    USART_InitStructure.USART_StopBits            = USART_StopBits_1;
    USART_InitStructure.USART_WordLength          = USART_WordLength_8b;


    USART_Init(USART2, &USART_InitStructure);

    /* USART2_TX is DMA1 channel 7 */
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

    USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);
    // Lowest priority
    NVIC_InitTypeDef NVIC_InitStructure;
    NVIC_InitStructure.NVIC_IRQChannel                   = USART2_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 3;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 3;
    
    NVIC_Init(&NVIC_InitStructure);

    USART_Cmd(USART2, ENABLE);
}

/**
  * @brief  [Driver] USART2 ISR, push the byte into the ring buffer.
  * @param  None
  * @retval None
  */
void USART2_IRQHandler(void)
{
    /* Pitfall: ORE without a DR read never clears, the ISR re-entered forever */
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
  * @brief  [Driver] Non-blocking read of one byte from the ring buffer.
  * @param  out: received byte
  * @retval 1 = byte read, 0 = buffer empty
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
  * @brief  [Driver] Non-blocking DMA send. Data is copied, the caller's buffer can be freed.
  * @param  array: data
  * @param  size: bytes, at most TX_DMA_SIZE
  * @retval 1 = started, 0 = busy or invalid args
  */
uint8_t Debugging_USART_SendBytes_DMA(const uint8_t *array, uint16_t size)
{
    if(array == NULL || size == 0 || size > TX_DMA_SIZE)
        return 0;
    if(DMA_TX_Busy())
        return 0;

    DMA_Cmd(DMA1_Channel7, DISABLE);        // Disable before changing the length
    memcpy(TX_DMA_Buf, array, size);
    DMA_ClearFlag(DMA1_FLAG_TC7);
    DMA_SetCurrDataCounter(DMA1_Channel7, size);
    DMA_Cmd(DMA1_Channel7, ENABLE);
    return 1;
}

/**
  * @brief  [Driver] Print an error using only SendByte, to avoid recursion.
  * @param  msg: string
  * @retval None
  */
static void report_error(const char *msg)
{
    while (*msg != '\0')
    {
        Debugging_USART_SendByte(*msg);
        msg++;
    }
}

/**
  * @brief  [Driver] Blocking send of one byte.
  * @param  info: byte
  * @retval None
  */
void Debugging_USART_SendByte(uint8_t info)
{
    while(DMA_TX_Busy());   // Do not interleave with a DMA frame
    while(USART_GetFlagStatus(USART2, USART_FLAG_TXE) == RESET);
    USART_SendData(USART2, info);
}

/**
  * @brief  [Driver] Blocking send of a byte array.
  * @param  array: data
  * @param  size: bytes
  * @retval None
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
  * @brief  [Driver] Blocking send of a string.
  * @param  string: null-terminated string
  * @retval None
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
  * @brief  [Driver] Blocking receive of one byte. Unused while the RX interrupt is on.
  * @param  None
  * @retval Received byte
  */
uint8_t Debugging_USART_Receivebyte(void)
{
    while (USART_GetFlagStatus(USART2, USART_FLAG_RXNE) == RESET);
    return (uint8_t)USART_ReceiveData(USART2);
}

/**
  * @brief  [Driver] Blocking receive of a byte array.
  * @param  array: output
  * @param  size: bytes
  * @retval None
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

