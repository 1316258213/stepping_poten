#include "usart1.h"
#include "usart.h" // For huart1
#include <stdio.h>
#include <string.h>

extern UART_HandleTypeDef huart1;

static uint8_t usart1_rx_buf[USART1_RX_BUF_SIZE];
static volatile uint16_t usart1_rx_head = 0, usart1_rx_tail = 0;

// 静态帧缓冲区和占用标志
Usart1FrameMsg usart1FrameBuf[USART1_FRAME_QUEUE_SIZE];
volatile uint8_t usart1FrameUsed[USART1_FRAME_QUEUE_SIZE] = {0};

// 队列传递索引
osMessageQId usart1FrameQueueHandle;
osMessageQDef(usart1FrameQueue, USART1_FRAME_QUEUE_SIZE, uint8_t);

// 初始化普通中断接收
void USART1_Parser_Init(void)
{
    // 使能接收中断，单字节接收
    HAL_UART_Receive_IT(&huart1, &usart1_rx_buf[usart1_rx_head], 1);
}

// USART1接收处理函数
void USART1_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        usart1_rx_head = (usart1_rx_head + 1) % USART1_RX_BUF_SIZE;
        // 实时解析数据，发现完整帧立即入队
        USART1_ProcessRxData();
        // 继续接收下一个字节
        HAL_UART_Receive_IT(&huart1, &usart1_rx_buf[usart1_rx_head], 1);
    }
}

// 数据帧提取与协议校验（“环形缓冲区”处理）
void USART1_ProcessRxData(void)
{
    // 优化：每次只处理一帧或推进一次tail，减少中断耗时
    uint16_t head = usart1_rx_head;
    uint16_t tail = usart1_rx_tail;
    uint16_t used = (head >= tail) ? (head - tail) : (USART1_RX_BUF_SIZE - tail + head);
    if (used < USART1_FRAME_LEN)
        return;
    uint16_t idx = tail;
    if (usart1_rx_buf[idx] == 0x55 && usart1_rx_buf[(idx + 1) % USART1_RX_BUF_SIZE] == 0xAA &&
        usart1_rx_buf[(idx + 2) % USART1_RX_BUF_SIZE] == 0x03 && usart1_rx_buf[(idx + 16) % USART1_RX_BUF_SIZE] == 0xF0)
    {
        uint8_t cs = 0;
        for (uint16_t j = 2; j < 15; j++)
            cs ^= usart1_rx_buf[(idx + j) % USART1_RX_BUF_SIZE];
        if (usart1_rx_buf[(idx + 15) % USART1_RX_BUF_SIZE] == cs)
        {
            int bufidx = -1;
            for (int i = 0; i < USART1_FRAME_QUEUE_SIZE; i++)
            {
                if (usart1FrameUsed[i] == 0)
                {
                    bufidx = i;
                    break;
                }
            }
            if (bufidx >= 0)
            {
                for (uint16_t k = 0; k < USART1_FRAME_LEN; k++)
                    usart1FrameBuf[bufidx].frame[k] = usart1_rx_buf[(idx + k) % USART1_RX_BUF_SIZE];
                usart1FrameBuf[bufidx].len = USART1_FRAME_LEN;
                usart1FrameUsed[bufidx] = 1;
                osMessagePut(usart1FrameQueueHandle, bufidx, 0);
            }
            usart1_rx_tail = (usart1_rx_tail + USART1_FRAME_LEN) % USART1_RX_BUF_SIZE;
            return;
        }
    }
    usart1_rx_tail = (usart1_rx_tail + 1) % USART1_RX_BUF_SIZE;
}
