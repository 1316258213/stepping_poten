#ifndef __BSP_DELAY_H
#define __BSP_DELAY_H

#include <stdint.h>
#include "cmsis_os.h" // 引入FreeRTOS CMSIS接口

void DWT_Init(void);
void delay_us(uint32_t us);

#endif
