#include "usart2.h"

#include "bsp_41949.h"
#include "bsp_delay.h"
#include "flash.h"
#include "lens_ctl.h"
#include "spi.h"
#include "usart.h"
#include "usart3.h"

#include <string.h>

static uint8_t usart2_rx_buf[USART2_RX_BUF_SIZE];
static volatile uint16_t usart2_rx_len = 0;

Usart2FrameMsg usart2FrameBuf[USART2_FRAME_QUEUE_SIZE];
volatile uint8_t usart2FrameUsed[USART2_FRAME_QUEUE_SIZE] = {0};

osMessageQId usart2FrameQueueHandle;
osMessageQDef(usart2FrameQueue, USART2_FRAME_QUEUE_SIZE, uint8_t);

void USART2_SendBlocking(const uint8_t *buf, uint16_t len)
{
    if (buf == NULL || len == 0U)
    {
        return;
    }

    __HAL_UART_CLEAR_FLAG(&huart2, UART_FLAG_TC);

    RS485_TX_ENABLE();
    (void)HAL_UART_Transmit(&huart2, (uint8_t *)buf, len, 100);
    while (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_TC) == RESET)
    {
    }
    RS485_RX_ENABLE();
}

void RS485_TX_ENABLE(void)
{
    HAL_GPIO_WritePin(RS485_CS_GPIO_Port, RS485_CS_Pin, GPIO_PIN_SET);
    delay_us(20);
}

void RS485_RX_ENABLE(void)
{
    HAL_GPIO_WritePin(RS485_CS_GPIO_Port, RS485_CS_Pin, GPIO_PIN_RESET);
    delay_us(20);
}

void USART2_Parser_Init(void)
{
    if (usart2FrameQueueHandle == NULL)
    {
        usart2FrameQueueHandle = osMessageCreate(osMessageQ(usart2FrameQueue), NULL);
    }

    HAL_UART_Receive_DMA(&huart2, usart2_rx_buf, USART2_RX_BUF_SIZE);
    __HAL_DMA_DISABLE_IT(huart2.hdmarx, DMA_IT_HT);
    __HAL_DMA_DISABLE_IT(huart2.hdmarx, DMA_IT_TC);
    __HAL_UART_ENABLE_IT(&huart2, UART_IT_IDLE);
    RS485_RX_ENABLE();
}

void USART2_IdleCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2
        && __HAL_UART_GET_FLAG(huart, UART_FLAG_IDLE) != RESET
        && __HAL_UART_GET_IT_SOURCE(huart, UART_IT_IDLE) != RESET)
    {
        __HAL_UART_CLEAR_IDLEFLAG(huart);
        HAL_UART_DMAStop(huart);
        usart2_rx_len = USART2_RX_BUF_SIZE - __HAL_DMA_GET_COUNTER(huart->hdmarx);
        if (usart2_rx_len > 0U && usart2_rx_len <= USART2_RX_BUF_SIZE)
        {
            USART2_ProcessRxData(usart2_rx_buf, usart2_rx_len);
        }
        HAL_UART_Receive_DMA(huart, usart2_rx_buf, USART2_RX_BUF_SIZE);
        __HAL_DMA_DISABLE_IT(huart->hdmarx, DMA_IT_HT);
        __HAL_DMA_DISABLE_IT(huart->hdmarx, DMA_IT_TC);
        RS485_RX_ENABLE();
    }
}

void USART2_ProcessRxData(uint8_t *buf, uint16_t len)
{
    uint16_t i = 0;

    while ((uint16_t)(i + USART2_FRAME_LEN) <= len)
    {
        uint16_t sum = 0;

        if (buf[i] != 0xFFU)
        {
            i++;
            continue;
        }

        for (uint16_t j = 1; j <= 5; j++)
        {
            sum += buf[i + j];
        }

        if (buf[i + 6] == (uint8_t)(sum & 0xFFU))
        {
            int bufidx = -1;
            for (int k = 0; k < USART2_FRAME_QUEUE_SIZE; k++)
            {
                if (usart2FrameUsed[k] == 0U)
                {
                    bufidx = k;
                    break;
                }
            }

            if (bufidx >= 0 && usart2FrameQueueHandle != NULL)
            {
                memcpy(usart2FrameBuf[bufidx].frame, &buf[i], USART2_FRAME_LEN);
                usart2FrameBuf[bufidx].len = USART2_FRAME_LEN;
                usart2FrameUsed[bufidx] = 1U;
                osMessagePut(usart2FrameQueueHandle, (uint32_t)bufidx, 0);
            }

            i = (uint16_t)(i + USART2_FRAME_LEN);
            continue;
        }

        i++;
    }
}

void USART2_TaskLoop(void)
{
    if (usart2FrameQueueHandle == NULL)
    {
        usart2FrameQueueHandle = osMessageCreate(osMessageQ(usart2FrameQueue), NULL);
        if (usart2FrameQueueHandle == NULL)
        {
            return;
        }
    }

    osEvent evt = osMessageGet(usart2FrameQueueHandle, 0);

    if (evt.status == osEventMessage)
    {
        uint8_t bufidx = (uint8_t)evt.value.v;

        if (bufidx < USART2_FRAME_QUEUE_SIZE && usart2FrameUsed[bufidx] != 0U)
        {
            USART3_ExecuteCommand(usart2FrameBuf[bufidx].frame);
            usart2FrameUsed[bufidx] = 0U;
        }
    }
}