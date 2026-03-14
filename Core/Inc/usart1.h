#ifndef __USART1_H
#define __USART1_H

#include "main.h"
#include <stdint.h>

#define USART1_RX_BUF_SIZE 256
#define USART1_FRAME_LEN 17
#define USART1_FRAME_QUEUE_SIZE 8

#include "cmsis_os.h"

typedef struct
{
    uint8_t frame[USART1_FRAME_LEN];
    uint16_t len;
} Usart1FrameMsg;

extern Usart1FrameMsg usart1FrameBuf[USART1_FRAME_QUEUE_SIZE];
extern volatile uint8_t usart1FrameUsed[USART1_FRAME_QUEUE_SIZE];
extern osMessageQId usart1FrameQueueHandle;

void USART1_Parser_Init(void);
void USART1_ProcessRxData(void);
void USART1_RxCpltCallback(UART_HandleTypeDef *huart);

#endif
