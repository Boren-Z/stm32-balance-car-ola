#ifndef	__DEBUGGING_USART
#define __DEBUGGING_USART
#include "stm32f10x.h"

void Debugging_USART_Init(void);

void Debugging_USART_SendByte(uint8_t info);
void Debugging_USART_SendBytes(uint8_t *array, uint16_t size);
void Debugging_USART_SendString(const char *string);

uint8_t Debugging_USART_Receivebyte(void);

void Debugging_USART_Receivebytes(uint8_t *array, uint16_t size);

uint8_t Debugging_USART_ReadByte(uint8_t *out);

uint8_t Debugging_USART_SendBytes_DMA(const uint8_t *array, uint16_t size);

static void report_error(const char *msg);



#endif //!__DEBUGGING_USART
