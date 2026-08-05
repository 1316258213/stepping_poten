#ifndef __USART2_H
#define __USART2_H

#include "main.h"
#include "cmsis_os.h"
#include <stdint.h>

#define USART2_RX_BUF_SIZE 256
#define USART2_FRAME_LEN 7
#define USART2_FRAME_QUEUE_SIZE 8

typedef struct
{
    uint8_t frame[USART2_FRAME_LEN];
    uint16_t len;
} Usart2FrameMsg;

extern Usart2FrameMsg usart2FrameBuf[USART2_FRAME_QUEUE_SIZE];
extern volatile uint8_t usart2FrameUsed[USART2_FRAME_QUEUE_SIZE];
extern osMessageQId usart2FrameQueueHandle;

void USART2_SendBlocking(const uint8_t *buf, uint16_t len);
void RS485_TX_ENABLE(void);
void RS485_RX_ENABLE(void);
void USART2_Parser_Init(void);
void USART2_IdleCallback(UART_HandleTypeDef *huart);
void USART2_ProcessRxData(uint8_t *buf, uint16_t len);
void USART2_TaskLoop(void);

#endif