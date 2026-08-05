#ifndef __USART3_H
#define __USART3_H

#include "main.h"
#include <stdint.h>

#define USART3_RX_BUF_SIZE 256
#define USART3_FRAME_LEN 7
#define USART3_FRAME_QUEUE_SIZE 8

/* Protocol address map (expandable). */
#define USART3_PROTO_ADDR_BROADCAST 0x00U
#define USART3_PROTO_ADDR_LOCAL     0x02U

#include "cmsis_os.h"

// Define command structure for easier parsing
typedef struct
{
    uint8_t addr;
    uint8_t cmd1;
    uint8_t cmd2;
    uint8_t data1;
    uint8_t data2;
} PrivateCmd_t;

typedef struct
{
    uint8_t frame[USART3_FRAME_LEN];
    uint16_t len;
} Usart3FrameMsg;

extern Usart3FrameMsg usart3FrameBuf[USART3_FRAME_QUEUE_SIZE];
extern volatile uint8_t usart3FrameUsed[USART3_FRAME_QUEUE_SIZE];
extern osMessageQId usart3FrameQueueHandle;

void USART3_ExecuteCommand(uint8_t *frame_buffer);
void processFrame(uint8_t *buffer, uint16_t totalLen);
void position_report(void);
void USART3_Parser_Init(void);
void USART3_ProcessRxData(void);
void USART3_HandleFrame(uint8_t *frame, uint16_t len);
void USART3_RxCpltCallback(UART_HandleTypeDef *huart);
void USART3_TaskLoop(void);

#endif
