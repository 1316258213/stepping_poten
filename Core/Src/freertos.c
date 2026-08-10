/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"
#include "usart2.h"
#include "usart3.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "bsp_41949.h"
#include "lens_ctl.h"
#include "bsp_delay.h"
#include "motor_pos_ctrl.h"
#include <stdio.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* LensControlTask profiling/printf (default disabled).
 * Enable by changing the `#if 0` to `#if 1`.
 */
#if 1
/* Set to 1 if you want periodic printf output from LensControlTask */
#define LENS_PROFILE_PRINTF 1
/* Print period (ms) and exec time (us) every N milliseconds */
#define LENS_PROFILE_PRINTF_PERIOD_MS 100U
/* Print detail breakdown if exec_us >= threshold */
#define LENS_PROFILE_SPIKE_US 500U
/* Lens control periodic fallback when there is no external event. */
#define LENS_CONTROL_FALLBACK_MS 1U
#endif

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
osThreadId usart3_frameHandle;

#if 0
/* LensControlTask profiling (watch in debugger) */
volatile uint32_t g_lens_task_period_ms = 0;
volatile uint32_t g_lens_task_exec_ms = 0;
volatile uint32_t g_lens_task_period_us = 0;
volatile uint32_t g_lens_task_exec_us = 0;
volatile uint32_t g_lens_task_period_cycles = 0;
volatile uint32_t g_lens_task_exec_cycles = 0;
volatile uint32_t g_lens_task_control_us = 0;
volatile uint32_t g_lens_task_linkage_us = 0;
volatile uint32_t g_lens_task_overhead_us = 0;
#endif
/* USER CODE END Variables */
osThreadId Lens_ControlHandle;

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
void StartUsart3FrameTask(void const *argument);
/* USER CODE END FunctionPrototypes */

void LensControlTask(void const *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* GetIdleTaskMemory prototype (linked to static allocation support) */
void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize );

/* Hook prototypes */
void configureTimerForRunTimeStats(void);
unsigned long getRunTimeCounterValue(void);

/* USER CODE BEGIN 1 */
/* Functions needed when configGENERATE_RUN_TIME_STATS is on */
__weak void configureTimerForRunTimeStats(void)
{

}

__weak unsigned long getRunTimeCounterValue(void)
{
return 0;
}

void LensControl_RequestRun(void)
{
    if (Lens_ControlHandle != NULL)
    {
        xTaskNotifyGive((TaskHandle_t)Lens_ControlHandle);
    }
}
/* USER CODE END 1 */

/* USER CODE BEGIN GET_IDLE_TASK_MEMORY */
static StaticTask_t xIdleTaskTCBBuffer;
static StackType_t xIdleStack[configMINIMAL_STACK_SIZE];

void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize )
{
  *ppxIdleTaskTCBBuffer = &xIdleTaskTCBBuffer;
  *ppxIdleTaskStackBuffer = &xIdleStack[0];
  *pulIdleTaskStackSize = configMINIMAL_STACK_SIZE;
  /* place for user code */
}
/* USER CODE END GET_IDLE_TASK_MEMORY */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* definition and creation of LensControl */
  osThreadDef(LensControl, LensControlTask, osPriorityNormal, 0, 128);
  Lens_ControlHandle = osThreadCreate(osThread(LensControl), NULL);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  osThreadDef(usart3_frame, StartUsart3FrameTask, osPriorityNormal, 0, 128);
  usart3_frameHandle = osThreadCreate(osThread(usart3_frame), NULL);
  /* USER CODE END RTOS_THREADS */

}

/* USER CODE BEGIN LensControlTask */
/**
 * @brief  Function implementing the LensControl thread.
 * @param  argument: Not used
 * @retval None
 */
/* USER CODE END Header_StartLedTask */
void LensControlTask(void const *argument)
{
    /* USER CODE BEGIN LensControlTask */
    Lens_Ctrl_Init();
    // motor_durability_test_init(FOCUS_MOTOR, 1, 0, 4, 0, 0);
    // motor_durability_test_init(IRIS_MOTOR, 1, 0, 4, 0, 0);
    // motor_durability_test_init(ZOOM_MOTOR, 1, 0, 4, 0, 0);
    /* Enable profiling by changing the next line to `#if 1` */
#if 0
    TickType_t prev_start_tick = 0;
    uint32_t prev_start_cycle = 0;
    uint8_t has_prev = 0;

#if LENS_PROFILE_PRINTF
    TickType_t last_print_tick = 0;
#endif

    for (;;)
    {
        TickType_t start_tick = xTaskGetTickCount();
        uint32_t start_cycle = DWT->CYCCNT;

        if (has_prev)
        {
            TickType_t dt_ticks = start_tick - prev_start_tick;
            uint32_t dt_cycles = start_cycle - prev_start_cycle;
            g_lens_task_period_ms = (uint32_t)dt_ticks; /* configTICK_RATE_HZ=1000 -> 1tick=1ms */
            g_lens_task_period_cycles = dt_cycles;
            g_lens_task_period_us = (uint32_t)(((uint64_t)dt_cycles * 1000000ULL) / SystemCoreClock);
        }

        prev_start_tick = start_tick;
        prev_start_cycle = start_cycle;
        has_prev = 1;

        uint8_t new_vdA_in = new_vd_A_flg;
        uint8_t new_vdB_in = new_vd_B_flg;
        uint8_t new_vdD_in = new_vd_D_flg;
        uint32_t t0 = DWT->CYCCNT;
        Lens_Control();
        uint32_t t1 = DWT->CYCCNT;
        Lens_Linkage_Action();
        uint32_t t2 = DWT->CYCCNT;
        uint8_t new_vdA_out = new_vd_A_flg;
        uint8_t new_vdB_out = new_vd_B_flg;
        uint8_t new_vdD_out = new_vd_D_flg;
        //limit_detection();

        {
            TickType_t end_tick = xTaskGetTickCount();
            uint32_t end_cycle = DWT->CYCCNT;
            TickType_t exec_ticks = end_tick - start_tick;
            uint32_t exec_cycles = end_cycle - start_cycle;
            g_lens_task_exec_ms = (uint32_t)exec_ticks;
            g_lens_task_exec_cycles = exec_cycles;
            g_lens_task_exec_us = (uint32_t)(((uint64_t)exec_cycles * 1000000ULL) / SystemCoreClock);

            {
                uint32_t control_cycles = t1 - t0;
                uint32_t linkage_cycles = t2 - t1;
                uint32_t overhead_cycles = end_cycle - t2;
                g_lens_task_control_us = (uint32_t)(((uint64_t)control_cycles * 1000000ULL) / SystemCoreClock);
                g_lens_task_linkage_us = (uint32_t)(((uint64_t)linkage_cycles * 1000000ULL) / SystemCoreClock);
                g_lens_task_overhead_us = (uint32_t)(((uint64_t)overhead_cycles * 1000000ULL) / SystemCoreClock);
            }
        }

#if LENS_PROFILE_PRINTF
        if ((TickType_t)(start_tick - last_print_tick) >= (TickType_t)LENS_PROFILE_PRINTF_PERIOD_MS)
        {
            last_print_tick = start_tick;
            printf("[Lens] period=%lu ms (%lu us), exec=%lu ms (%lu us)\r\n",
                   (unsigned long)g_lens_task_period_ms,
                   (unsigned long)g_lens_task_period_us,
                   (unsigned long)g_lens_task_exec_ms,
                   (unsigned long)g_lens_task_exec_us);

            if (g_lens_task_exec_us >= LENS_PROFILE_SPIKE_US)
            {
                  printf("[Lens][detail] control=%lu us, linkage=%lu us, overhead=%lu us, start(A,B,D)=%u,%u,%u\r\n",
                       (unsigned long)g_lens_task_control_us,
                       (unsigned long)g_lens_task_linkage_us,
                       (unsigned long)g_lens_task_overhead_us,
                       (unsigned)start_step_Acount,
                       (unsigned)start_step_Bcount,
                      (unsigned)start_step_Dcount);
                  printf("[Lens][vd] in(A,B,D)=%u,%u,%u out(A,B,D)=%u,%u,%u\r\n",
                      (unsigned)new_vdA_in,
                      (unsigned)new_vdB_in,
                      (unsigned)new_vdD_in,
                      (unsigned)new_vdA_out,
                      (unsigned)new_vdB_out,
                      (unsigned)new_vdD_out);
            }
        }
#endif

        osDelay(1);
    }
#else
    for (;;)
    {
        /* Event-driven first: wake immediately on command notify.
         * Fallback timeout keeps legacy 1ms periodic behavior.
         */
        (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(LENS_CONTROL_FALLBACK_MS));
        Lens_Control();
        Lens_Linkage_Action();
        MotorPosCtrl_Run(&g_focus_pos_ctx);
        MotorPosCtrl_Run(&g_zoom_pos_ctx);
        //Lens_Focus_Durability();
        //Lens_IrisZoom_Simple_Aging_Run();
        //MS41949_Set();
    }
#endif
    /* USER CODE END LensControlTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
void StartUsart3FrameTask(void const *argument)
{
    /* USER CODE BEGIN StartUsart3FrameTask */
    /* Infinite loop */
    for (;;)
    {
        USART2_TaskLoop();
        USART3_TaskLoop();
        osDelay(1);
    }
    /* USER CODE END StartUsart3FrameTask */
}

/* USER CODE END Application */
