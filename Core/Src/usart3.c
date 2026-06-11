#include "usart3.h"
#include "bsp_41949.h"
#include "flash.h"
#include "lens_ctl.h"
#include "spi.h"
#include <stdio.h>
#include <string.h>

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
    // 等待队列消息 (阻塞等待)
    osEvent evt = osMessageGet(usart3FrameQueueHandle, osWaitForever);
    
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
    // 优化：每次只处理一帧或推进一次tail，减少中断耗时
    uint16_t head = usart3_rx_head;
    uint16_t tail = usart3_rx_tail;
    uint16_t used = (head >= tail) ? (head - tail) : (USART3_RX_BUF_SIZE - tail + head);
    if (used < USART3_FRAME_LEN)
        return;
    uint16_t idx = tail;
    
    // New Protocol: Header 0xFF, Checksum at byte 7 = (sum(byte 1..6) % 0x100)
    if (usart3_rx_buf[idx] == 0xFF)
    {
        uint16_t sum = 0;
        // Calculate checksum for bytes 1 to 6
        for (uint16_t j = 1; j < 7; j++) 
        {
            sum += usart3_rx_buf[(idx + j) % USART3_RX_BUF_SIZE];
        }
        
        // Byte 7 is checksum
        if (usart3_rx_buf[(idx + 7) % USART3_RX_BUF_SIZE] == (uint8_t)(sum % 0x100))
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
                // Copy frame (8 bytes)
                for (uint16_t k = 0; k < USART3_FRAME_LEN; k++)
                    usart3FrameBuf[bufidx].frame[k] = usart3_rx_buf[(idx + k) % USART3_RX_BUF_SIZE];
                usart3FrameBuf[bufidx].len = USART3_FRAME_LEN;
                usart3FrameUsed[bufidx] = 1;
                osMessagePut(usart3FrameQueueHandle, bufidx, 0);
            }
            usart3_rx_tail = (usart3_rx_tail + USART3_FRAME_LEN) % USART3_RX_BUF_SIZE;
            return;
        }
    }
}
    // If header not found or checksum failed, remove one byte and search again

/* 
 * Execute the command buffer.
 * buffer expected to be the full 8-byte frame starting with 0xFF.
 * The payload is at offset 1.
 */
void USART3_ExecuteCommand(uint8_t *frame_buffer)
{
    PrivateCmd_t cmd;
    
    /* Copy only the payload: cmd1, cmd2, data1..data4 (6 bytes).
     * frame_buffer[0] is header (0xFF), checksum is at [7]. 
     */
    memcpy(&cmd, &frame_buffer[1], sizeof(cmd));
    
    uint8_t target = cmd.cmd1 >> 5;        // 0x42>>5=0x02，0x46>>5=0x02
    uint8_t action_type = cmd.cmd1 & 0x1F; // 0x42&0x1F=0x02，0x46&0x1F=0x06

    // Note: Constants ZOOM_MOTOR, FOCUS_MOTOR, IRIS_MOTOR etc. must be defined in motor.h
    // Constants JOG_MOVE, CONTINUE_MOVE etc. must be defined in motor.h

    if (target == ZOOM_MOTOR || target == FOCUS_MOTOR || target == IRIS_MOTOR)
    {
        uint16_t speed_pps;   // 如 600，1000pps
        uint16_t speed_level; // 600 -> 5, 1000 -> 9
        switch (action_type)
        {
            case JOG_MOVE: // 点动
                speed_pps = (cmd.data2 << 16) | (cmd.data3 << 8) | cmd.data4;
                MS_Jog_Step_Move(target, speed_pps, cmd.cmd2);
                //printf("DBG:JOG_MOVE: motor=%d, dir=%d, step=%d\r\n", target, cmd.cmd2, speed_pps);
                break;
            case CONTINUE_MOVE:                            // 连续移动
                speed_pps = (cmd.data1 * 256 + cmd.data2); // 数据传输时，速度值➗256了，现在×回来
                speed_level = speed_pps / 100;
                motor_continue_move(target, cmd.cmd2, speed_level); // speed_pps / 100
                //printf("DBG:CONTINUE_MOVE: motor=%d, dir=%d, speed=%d\r\n", target, cmd.cmd2, speed_pps);
                break;
            case DURABILITY_ACTION:
                Lens_Linkage_Reset();
                // speed_pps = cmd.data2 * 10; // 数据传输时，速度值➗10了，现在×回来
                // speed_level = speed_pps / 100;
                // motor_durability_test_init(target, cmd.cmd2, cmd.data1, speed_level, cmd.data3, cmd.data4);
                break;
            case CNT_CLEAN_ACTION:
                motor_cnt_clean(target);
                motor_position_get();
                break;
            case CNT_GET_ACTION:
                motor_position_get();
                limit_detection();
                break;
            case SHUTTER_CTRL:
            {
                // Requires extern or include for Spi_Write
                Lens_Linkage_Reset();
                if (cmd.cmd2)
                {
                    // Spi_Write(0x2C, 0x06);
                    // HAL_Delay(100); // Replaced delay_ms with HAL_Delay
                    // Spi_Write(0x2C, 0x07);
                }
                else
                {
                    // Spi_Write(0x2C, 0x05);
                    // HAL_Delay(100); // Replaced delay_ms with HAL_Delay
                    // Spi_Write(0x2C, 0x07);
                }
                break;
            }
            case SINGLE_ACTION: 
            {
                // Data1..Data4 (4 bytes) encode a float target focal length in big-endian order
                unsigned char fb[4];
                fb[0] = cmd.data4; // LSB
                fb[1] = cmd.data3;
                fb[2] = cmd.data2;
                fb[3] = cmd.data1; // MSB
                float target_focal;
                memcpy(&target_focal, fb, sizeof(target_focal));
                
                Lens_Linkage_Move_To_Focal(target_focal);
                printf("DBG:Move to focal length: %.2f\r\n", target_focal);
                break;
            }
            case PRESET_ACTION:
            {
                // cmd.cmd2 == 1 => iris, == 2 => zoom
                uint32_t u = ((uint32_t)cmd.data1 << 24) | ((uint32_t)cmd.data2 << 16) | ((uint32_t)cmd.data3 << 8) | ((uint32_t)cmd.data4);
                float v;
                memcpy(&v, &u, sizeof(v));
                // multiply by 400 and truncate to integer (drop fraction)
                int delta = (int)(v * 400.0f);
                if (delta < 0) delta = 0;
                printf("DBG:PRESET_ACTION: cmd2=%d, float=%.3f, delta=%d\r\n", cmd.cmd2, v, delta);
                if (cmd.cmd2 == 1) // iris
                {
                    // Requires IRIS_DELTA_ADDR, IRIS_COMPENSATE_ARRAY_SIZE, etc.
                    int16_t d = (int16_t)delta;
                    WriteShortDataToFlash(IRIS_DELTA_ADDR, &d, 1);
                    // update runtime compensate based on base
                    for (size_t i = 0; i < IRIS_COMPENSATE_ARRAY_SIZE; ++i)
                    {
                        int newv = (int)iris_compensate_base[i] - d;
                        if (newv < 0)
                            newv = 0;
                        // round to nearest multiple of 8
                        #ifdef ROUND_TO_8
                        newv = ROUND_TO_8(newv);
                        #endif
                        iris_compensate[i] = (uint16_t)newv;
                    }
                    WriteWordDataToFlash(CALIBRATION_FLAG_ADDR, CALIBRATION_DONE_FLAG);
                    printf("DBG:Iris delta saved and applied: %d\r\n", d);
                }
                else if (cmd.cmd2 == 2) // zoom
                {
                    int16_t d = (int16_t)delta;
                    WriteShortDataToFlash(ZOOM_DELTA_ADDR, &d, 1);
                    for (size_t i = 0; i < ZOOM_COMPENSATE_ARRAY_SIZE; ++i)
                    {
                        int newv = (int)zoom_compensate_base[i] - d;
                        if (newv < 0)
                            newv = 0;
                        #ifdef ROUND_TO_8
                        newv = ROUND_TO_8(newv);
                        #endif
                        zoom_compensate[i] = (uint16_t)newv;
                    }
                    WriteWordDataToFlash(CALIBRATION_FLAG_ADDR, CALIBRATION_DONE_FLAG);
                    printf("DBG:Zoom delta saved and applied: %d\r\n", d);
                }
                break;
            }
            case POSITION_MOVE:
            {
                if (cmd.cmd2 == 1)
                {
                    Lens_Linkage_Move_To(IRIS_COMPENSATE_ARRAY_SIZE - 1);
                    printf("DBG:max = %d", IRIS_COMPENSATE_ARRAY_SIZE);
                }
                else if(cmd.cmd2 == 2)
                {
                    Lens_Linkage_Move_To(0); // 反向移动到数组开头
                }
                else
                {
                    Lens_Linkage_Stop(); // 暂停移动
                }
                break;
            }
        }
    }
}
