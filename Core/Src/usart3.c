#include "usart3.h"
#include "adc.h"
#include "usart2.h"
#include "bsp_41949.h"
#include "motor_pos_ctrl.h"
#include "flash.h"
#include "lens_ctl.h"
#include "spi.h"
#include <stdio.h>
#include <string.h>
#include "usart.h"

#include <LowLevelIOInterface.h>
int iar9x_putc(int x);
#pragma module_name = "?__write"
 
 
#ifdef __GNUC__
/* With GCC, small printf (option LD Linker->Libraries->Small printf
 set to 'Yes') calls __io_putchar() */
#define PUTCHAR_PROTOTYPE int __io_putchar(int ch)
#else
#define PUTCHAR_PROTOTYPE int iar9x_putc(int ch)
#endif /* __GNUC__ */
 
 
/*
* If the __write implementation uses internal buffering, uncomment
* the following line to ensure that we are called with "buffer" as 0
* (i.e. flush) when the application terminates.
*/
size_t __write(int handle, const unsigned char * buffer, size_t size)
{
    size_t nChars = 0;
    if (buffer == 0)
    {
        /* This means that we should flush internal buffers. Since we don't we just return
        * (Remember, "handle" == -1 means that all handles should be flushed.) */
        return 0;
    }
    /* Only writes to "standard out" and "standard err", return failure for other handles*/
    if (handle != _LLIO_STDOUT && handle != _LLIO_STDERR)
    {
        return _LLIO_ERROR;
    }
    for (/* Empty */; size != 0; --size)
    {
        if (iar9x_putc(*buffer++) < 0)
        {
            return _LLIO_ERROR;
        }
        ++nChars;
    }
    return nChars;
}

extern UART_HandleTypeDef huart3;

/*** @brief Retargets the C library printf function to the USART. ***/
PUTCHAR_PROTOTYPE
{
 /* Place your implementation of fputc here */
 /* e.g. write a character to the USART and Loop until the end of transmission */
 HAL_UART_Transmit(&huart3, (uint8_t *)&ch, 1, 0xFFFF);
 return ch;
}

static uint8_t usart3_rx_buf[USART3_RX_BUF_SIZE];
static volatile uint16_t usart3_rx_head = 0, usart3_rx_tail = 0;

// 静态帧缓冲区和占用标志
Usart3FrameMsg usart3FrameBuf[USART3_FRAME_QUEUE_SIZE];
volatile uint8_t usart3FrameUsed[USART3_FRAME_QUEUE_SIZE] = {0};

// 队列传递索引
osMessageQId usart3FrameQueueHandle;
osMessageQDef(usart3FrameQueue, USART3_FRAME_QUEUE_SIZE, uint8_t);

// 初始化普通中断接收
void USART3_Parser_Init(void)
{
    // 创建消息队列
    if (usart3FrameQueueHandle == NULL)
    {
        usart3FrameQueueHandle = osMessageCreate(osMessageQ(usart3FrameQueue), NULL);
    }
    
    // 使能接收中断，单字节接收
    HAL_UART_Receive_IT(&huart3, &usart3_rx_buf[usart3_rx_head], 1);
}

// -------------------------------------------------------------------------
//  以下函数用于替代旧程序中的 private_cmd_handle 和 ISR 中的执行逻辑
//  请在 FreeRTOS 的任务 (如 StartUsart3FrameTask) 中循环调用此函数
// -------------------------------------------------------------------------
void USART3_TaskLoop(void)
{
    if (usart3FrameQueueHandle == NULL)
    {
        usart3FrameQueueHandle = osMessageCreate(osMessageQ(usart3FrameQueue), NULL);
        if (usart3FrameQueueHandle == NULL)
        {
            return;
        }
    }

    osEvent evt = osMessageGet(usart3FrameQueueHandle, 0);
    
    if (evt.status == osEventMessage)
    {
        uint8_t bufidx = (uint8_t)evt.value.v;
        
        if (bufidx < USART3_FRAME_QUEUE_SIZE && usart3FrameUsed[bufidx])
        {
            // 执行命令 (对应旧代码的 private_cmd_handle)
            USART3_ExecuteCommand(usart3FrameBuf[bufidx].frame);
            
            // 释放缓冲区
            usart3FrameUsed[bufidx] = 0;
        }
    }
}

// USART3接收中断处理（被 main callback 调用）
void USART3_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART3)
    {
        usart3_rx_head = (usart3_rx_head + 1) % USART3_RX_BUF_SIZE;
        // 实时解析数据，发现完整帧立即入队
        USART3_ProcessRxData();
        // 继续接收下一个字节
        HAL_UART_Receive_IT(&huart3, &usart3_rx_buf[usart3_rx_head], 1);
    }
}

// 数据帧提取与协议校验（“环形缓冲区”处理）
void USART3_ProcessRxData(void)
{
    // 每次尽量提取一帧；校验失败时tail推进1字节，持续重同步
    while (1)
    {
        uint16_t head = usart3_rx_head;
        uint16_t tail = usart3_rx_tail;
        uint16_t used = (head >= tail) ? (head - tail) : (USART3_RX_BUF_SIZE - tail + head);
        if (used < USART3_FRAME_LEN)
        {
            return;
        }

        uint16_t idx = tail;
        if (usart3_rx_buf[idx] != 0xFF)
        {
            usart3_rx_tail = (usart3_rx_tail + 1U) % USART3_RX_BUF_SIZE;
            continue;
        }

        // New Protocol: 0xFF addr cmd1 cmd2 data1 data2 check
        // check = (addr + cmd1 + cmd2 + data1 + data2) % 0x100
        {
            uint16_t sum = 0;
            for (uint16_t j = 1; j <= 5; j++)
            {
                sum += usart3_rx_buf[(idx + j) % USART3_RX_BUF_SIZE];
            }

            if (usart3_rx_buf[(idx + 6) % USART3_RX_BUF_SIZE] == (uint8_t)(sum & 0xFFU))
            {
                int bufidx = -1;
                for (int i = 0; i < USART3_FRAME_QUEUE_SIZE; i++)
                {
                    if (usart3FrameUsed[i] == 0)
                    {
                        bufidx = i;
                        break;
                    }
                }
                if (bufidx >= 0)
                {
                    for (uint16_t k = 0; k < USART3_FRAME_LEN; k++)
                    {
                        usart3FrameBuf[bufidx].frame[k] = usart3_rx_buf[(idx + k) % USART3_RX_BUF_SIZE];
                    }
                    usart3FrameBuf[bufidx].len = USART3_FRAME_LEN;
                    usart3FrameUsed[bufidx] = 1;
                    if (usart3FrameQueueHandle != NULL)
                    {
                        osMessagePut(usart3FrameQueueHandle, (uint32_t)bufidx, 0);
                    }
                }
                usart3_rx_tail = (usart3_rx_tail + USART3_FRAME_LEN) % USART3_RX_BUF_SIZE;
                return;
            }
        }

        usart3_rx_tail = (usart3_rx_tail + 1U) % USART3_RX_BUF_SIZE;
    }
}

/* 
 * 发送 ADC 值回复帧: FF Addr 64 cmd2 Data_H Data_L CHECK
 */
static void usart3_send_ad_reply(uint8_t addr, uint8_t reply_cmd2, uint16_t ad_value)
{
    uint8_t frame[USART3_FRAME_LEN];
    frame[0] = 0xFF;
    frame[1] = addr;
    frame[2] = 0x64;
    frame[3] = reply_cmd2;
    frame[4] = (uint8_t)((ad_value >> 8) & 0xFFU);
    frame[5] = (uint8_t)(ad_value & 0xFFU);
    uint16_t sum = (uint16_t)addr + 0x64U + (uint16_t)reply_cmd2
                 + (uint16_t)frame[4] + (uint16_t)frame[5];
    frame[6] = (uint8_t)(sum & 0xFFU);
    USART2_SendBlocking(frame, USART3_FRAME_LEN);
}

/* 
 * Execute the command buffer.
 * buffer expected to be the full 7-byte frame starting with 0xFF.
 * The payload is at offset 1.
 */
void USART3_ExecuteCommand(uint8_t *frame_buffer)
{
    PrivateCmd_t cmd;
    uint16_t speed_pps;
    uint16_t speed_level;

    /* frame_buffer format:
     * [0]=0xFF [1]=addr [2]=cmd1 [3]=cmd2 [4]=data1 [5]=data2 [6]=check
     */
    cmd.addr = frame_buffer[1];
    cmd.cmd1 = frame_buffer[2];
    cmd.cmd2 = frame_buffer[3];
    cmd.data1 = frame_buffer[4];
    cmd.data2 = frame_buffer[5];

    // 地址匹配：支持本机地址和广播地址，后续可扩展
    if (cmd.addr != USART3_PROTO_ADDR_LOCAL && cmd.addr != USART3_PROTO_ADDR_BROADCAST)
    {
        return;
    }

    // 全电机停止: FF 01 00 00 00 00 CHECK
    if (cmd.cmd1 == 0x00 && cmd.cmd2 == 0x00 && cmd.data1 == 0x00 && cmd.data2 == 0x00)
    {
        motor_continue_move(ZOOM_MOTOR, 2, 0);
        motor_continue_move(FOCUS_MOTOR, 2, 0);
        motor_continue_move(IRIS_MOTOR, 2, 0);
        return;
    }

    // zoom速度设置: FF 01 00 25 speedH speedL CHECK
    if (cmd.cmd1 == 0x00 && cmd.cmd2 == 0x25)
    {
        speed_pps = (uint16_t)(((uint16_t)cmd.data1 << 8) | (uint16_t)cmd.data2);
        // 速度档位沿用现有映射：pps/100，最低限制为1
        speed_level = (uint16_t)(speed_pps / 100U);
        if (speed_level == 0U)
        {
            speed_level = 1U;
        }
        if (speed_level > 15U)
        {
            speed_level = 15U;
        }
        gZoom_info.max_speed = speed_level;
        return;
    }

    if (cmd.cmd1 == 0x00 && cmd.cmd2 == 0x27)
    {
        speed_pps = (uint16_t)(((uint16_t)cmd.data1 << 8) | (uint16_t)cmd.data2);
        // 速度档位沿用现有映射：pps/100，最低限制为1
        speed_level = (uint16_t)(speed_pps / 100U);
        if (speed_level == 0U)
        {
            speed_level = 1U;
        }
        if (speed_level > 15U)
        {
            speed_level = 15U;
        }
        gFocus_info.max_speed = speed_level;
        return;
    }

    // zoom正转: FF ADDR 00 20 Data_H Data_L CHECK
    // data=0 → 持续转动；data≠0 → 小步走(步数 = Data*8)
    if (cmd.cmd1 == 0x00 && cmd.cmd2 == 0x20)
    {
        uint16_t step = ((uint16_t)(((uint16_t)cmd.data1 << 8) | (uint16_t)cmd.data2));
        if (step == 0U)
        {
            if (gZoom_info.max_speed == 0U)
            {
                gZoom_info.max_speed = 1U;
            }
            motor_continue_move(ZOOM_MOTOR, 0, gZoom_info.max_speed);
        }
        else
        {
            MS_Jog_Step_Move(ZOOM_MOTOR, step * 8U, ZOOM_MOVE_MIN_DIR);
        }
        return;
    }

    // zoom反转: FF ADDR 00 40 Data_H Data_L CHECK
    // data=0 → 持续转动；data≠0 → 小步走(步数 = Data*8)
    if (cmd.cmd1 == 0x00 && cmd.cmd2 == 0x40)
    {
        uint16_t step = ((uint16_t)(((uint16_t)cmd.data1 << 8) | (uint16_t)cmd.data2));
        if (step == 0U)
        {
            if (gZoom_info.max_speed == 0U)
            {
                gZoom_info.max_speed = 1U;
            }
            motor_continue_move(ZOOM_MOTOR, 1, gZoom_info.max_speed);
        }
        else
        {
            MS_Jog_Step_Move(ZOOM_MOTOR, step * 8U, ZOOM_MOVE_MAX_DIR);
        }
        return;
    }

    // focus正转: FF ADDR 01 00 Data_H Data_L CHECK
    // data=0 → 持续转动；data≠0 → 小步走(步数 = Data*8)
    if (cmd.cmd1 == 0x01 && cmd.cmd2 == 0x00)
    {
        uint16_t step = ((uint16_t)(((uint16_t)cmd.data1 << 8) | (uint16_t)cmd.data2));
        if(step ==0U)
        {
            if (gFocus_info.max_speed == 0U)
            {
                gFocus_info.max_speed = 1U;
            }
            motor_continue_move(FOCUS_MOTOR, 0, gFocus_info.max_speed);
        }
        else
        {
            MS_Jog_Step_Move(FOCUS_MOTOR, step * 8U, FOCUS_MOVE_MIN_DIR);
        }
        return;
    }

    // focus反转: FF ADDR 00 80 Data_H Data_L CHECK
    // data=0 → 持续转动；data≠0 → 小步走(步数 = Data*8)
    if (cmd.cmd1 == 0x00 && cmd.cmd2 == 0x80)
    {
        uint16_t step = ((uint16_t)(((uint16_t)cmd.data1 << 8) | (uint16_t)cmd.data2));
        if(step ==0U)
        {
            if (gFocus_info.max_speed == 0U)
            {
                gFocus_info.max_speed = 1U;
            }
            motor_continue_move(FOCUS_MOTOR, 1, gFocus_info.max_speed);
        }
        else
        {
            MS_Jog_Step_Move(FOCUS_MOTOR, step * 8U, FOCUS_MOVE_MAX_DIR);
        }
        return;
    }
#if 0
    // 获取计数: FF 01 64 01 00 01 CHECK
    if (cmd.cmd1 == 0x64 && cmd.cmd2 == 0x01 && cmd.data1 == 0x00 && cmd.data2 == 0x01)
    {
        motor_position_get();
        limit_detection();
        return;
    }

    // 清零计数: FF 01 64 01 00 04 CHECK
    if (cmd.cmd1 == 0x64 && cmd.cmd2 == 0x01 && cmd.data1 == 0x00 && cmd.data2 == 0x04)
    {
        motor_cnt_clean(ZOOM_MOTOR);
        motor_cnt_clean(FOCUS_MOTOR);
        motor_cnt_clean(IRIS_MOTOR);
        motor_position_get();
        return;
    }
#endif
    // 获取Focus AD值: FF ADDR 64 02 00 00 CHECK
    // 回复: FF ADDR 64 03 Data_H Data_L CHECK
    if (cmd.cmd1 == 0x64 && cmd.cmd2 == 0x03)
    {
        int16_t ad = Average_AD_value(FOCUS_AD);
        usart3_send_ad_reply(cmd.addr, 0x03, (uint16_t)ad);
        return;
    }

    // 获取Zoom AD值: FF ADDR 64 04 00 00 CHECK
    // 回复: FF ADDR 64 05 Data_H Data_L CHECK
    if (cmd.cmd1 == 0x64 && cmd.cmd2 == 0x05)
    {
        int16_t ad = Average_AD_value(ZOOM_AD);
        usart3_send_ad_reply(cmd.addr, 0x05, (uint16_t)ad);
        return;
    }

    // Focus电位器定位: FF ADDR 64 15 Target_H Target_L CHECK
    if (cmd.cmd1 == 0x64 && cmd.cmd2 == 0x15)
    {
        uint16_t target = (uint16_t)(((uint16_t)cmd.data1 << 8) | (uint16_t)cmd.data2);
        printf("DBG:Focus target=%u (0x%04X)\r\n", target, target);
        MotorPosCtrl_SetTarget(&g_focus_pos_ctx, target);
        return;
    }

    // Zoom电位器定位: FF ADDR 64 13 Target_H Target_L CHECK
    if (cmd.cmd1 == 0x64 && cmd.cmd2 == 0x13)
    {
        uint16_t target = (uint16_t)(((uint16_t)cmd.data1 << 8) | (uint16_t)cmd.data2);
        MotorPosCtrl_SetTarget(&g_zoom_pos_ctx, target);
        return;
    }

#if 0
    // zoom正转小步走: FF ADDR 64 17 stepH stepL CHECK
    if (cmd.cmd1 == 0x64 && cmd.cmd2 == 0x17)
    {
        uint16_t step = ((uint16_t)(((uint16_t)cmd.data1 << 8) | (uint16_t)cmd.data2)) * 8;
        if (step > 0U)
        {
            MS_Jog_Step_Move(ZOOM_MOTOR, step, ZOOM_MOVE_MIN_DIR);
        }
        return;
    }

    // zoom反转小步走: FF ADDR 64 19 stepH stepL CHECK
    if (cmd.cmd1 == 0x64 && cmd.cmd2 == 0x19)
    {
        uint16_t step = ((uint16_t)(((uint16_t)cmd.data1 << 8) | (uint16_t)cmd.data2)) * 8;
        if (step > 0U)
        {
            MS_Jog_Step_Move(ZOOM_MOTOR, step, ZOOM_MOVE_MAX_DIR);
        }
        return;
    }

    // focus正转小步走: FF ADDR 64 21 stepH stepL CHECK
    if (cmd.cmd1 == 0x64 && cmd.cmd2 == 0x21)
    {
        uint16_t step = ((uint16_t)(((uint16_t)cmd.data1 << 8) | (uint16_t)cmd.data2)) * 8;
        if (step > 0U)
        {
            MS_Jog_Step_Move(FOCUS_MOTOR, step, FOCUS_MOVE_MIN_DIR);
        }
        return;
    }

    // focus反转小步走: FF ADDR 64 23 stepH stepL CHECK
    if (cmd.cmd1 == 0x64 && cmd.cmd2 == 0x23)
    {
        uint16_t step = ((uint16_t)(((uint16_t)cmd.data1 << 8) | (uint16_t)cmd.data2)) * 8;
        if (step > 0U)
        {
            MS_Jog_Step_Move(FOCUS_MOTOR, step, FOCUS_MOVE_MAX_DIR);
        }
        return;
    }
        #endif
}
