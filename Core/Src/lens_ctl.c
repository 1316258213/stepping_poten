#include "lens_ctl.h"
#include "bsp_41949.h"
#include "flash.h"
#include "bsp_delay.h" // For HAL_Delay
#include "usart.h" // For USART_SendData mock/replacement
#include "motor_pos_ctrl.h"
#include <stdio.h>
#include <string.h>
#include "adc.h"

#define LIMIT_DET_INTERVAL_COUNT 1000 // ~1s based on measured ~50000 ≈ 100ms
#define FOCUS_MOVE_INFINITY_STEP 65535
#define DURABILITY_STEP 65535

Focus_data_t gFocus_info = {0};
IRIS_data_t gIris_info = {0};
ZOOM_data_t gZoom_info = {0};

/* 电位器位置控制上下文 */
MotorPosCtrl_Ctx g_focus_pos_ctx;
MotorPosCtrl_Ctx g_zoom_pos_ctx;

uint8_t focus_start_timer = 0;
uint16_t focus_time_cnt = 0;

uint8_t iris_start_timer = 0;
uint16_t iris_time_cnt = 0;

uint8_t zoom_start_timer = 0;
uint16_t zoom_time_cnt = 0;

// static uint8_t g_focus_calibration_state = 0;
// static uint8_t g_iris_calibration_state = 0;
// static uint8_t g_zoom_calibration_state = 0;

void debug_dump_u16_array(const char *name, const uint16_t *arr, size_t len)
{
    printf("DBG:%s len=%u", name, (unsigned)len);
    for (size_t i = 0; i < len; ++i)
    {
        if ((i % 16) == 0)
        {
            printf("%03u:", (unsigned)i);
        }
        printf("%u", (unsigned)arr[i]);
        if ((i % 16) == 15 || i == len - 1)
        {
            printf("\r\n");
        }
    }
}

bool Focus_PI_low_block_check(void)
{
    if (HAL_GPIO_ReadPin(FOCUS_PI_LOW_GPIO_Port, FOCUS_PI_LOW_Pin) == GPIO_PIN_SET)
        return true;
    return false;
}

bool Focus_PI_high_block_check(void)
{
    if (HAL_GPIO_ReadPin(FOCUS_PI_HIGH_GPIO_Port, FOCUS_PI_HIGH_Pin) == GPIO_PIN_SET)
        return true;
    return false;
}

bool Iris_PI_low_block_check(void)
{
    if (HAL_GPIO_ReadPin(IRIS_PI_LOW_GPIO_Port, IRIS_PI_LOW_Pin) == GPIO_PIN_SET)
        return true;
    return false;
}

bool Iris_PI_high_block_check(void)
{
    if (HAL_GPIO_ReadPin(IRIS_PI_HIGH_GPIO_Port, IRIS_PI_HIGH_Pin) == GPIO_PIN_SET)
        return true;
    return false;
}

bool Zoom_PI_low_block_check(void)
{
    if (HAL_GPIO_ReadPin(ZOOM_PI_LOW_GPIO_Port, ZOOM_PI_LOW_Pin) == GPIO_PIN_SET)
        return true;
    return false;
}

bool Zoom_PI_high_block_check(void)
{
    if (HAL_GPIO_ReadPin(ZOOM_PI_HIGH_GPIO_Port, ZOOM_PI_HIGH_Pin) == GPIO_PIN_SET)
        return true;
    return false;
}

void Lens_Ctrl_Init(void)
{
    // int16_t calibration_flag = 0;
    // int16_t focus_max_step = 3000;
    // int16_t iris_max_step = 10000;
    // int16_t zoom_max_step = 10000;

    MS41949_Init();

    gFocus_info.max_speed = 7U;
    gZoom_info.max_speed = 7U;

    //ReadShortDataFromFlash(CALIBRATION_FLAG_ADDR, &calibration_flag, 1);

    gFocus_info.durability.cnt = *(__IO uint32_t *)FOCUS_DURATION_CNT_ADDR;
#if 0
    // Initialize motor status
    gFocus_info.cur_step = 0;
    gFocus_info.cur_speed = 0;
    gFocus_info.cur_dir = FOCUS_PI_LOW_DIR;
    //gFocus_info.ctrl.task_state = 0;
    gFocus_info.ctrl.task_id = LENS_TASK_FREE;

    gIris_info.cur_step = 0;
    gIris_info.cur_speed = 0;
    //gIris_info.min_step = 0;
    gIris_info.cur_dir = IRIS_PI_LOW_DIR;
    //gIris_info.ctrl.task_state = 0;
    gIris_info.ctrl.task_id = LENS_TASK_FREE;

    gZoom_info.cur_step = 0;
    gZoom_info.cur_speed = 0;
    //gZoom_info.min_step = 0;
    gZoom_info.cur_dir = ZOOM_PI_LOW_DIR;
    //gZoom_info.ctrl.task_state = 0;
    gZoom_info.ctrl.task_id = LENS_TASK_FREE;
#endif
    //if (calibration_flag == (int16_t)CALIBRATION_DONE_FLAG)
    //{
        // printf("DBG:Calibration data found. Loading from flash.\r\n");
        // ReadShortDataFromFlash(FOCUS_MAX_STEP_ADDR, &focus_max_step, 1);
        // ReadShortDataFromFlash(IRIS_MAX_STEP_ADDR, &iris_max_step, 1);
        // ReadShortDataFromFlash(ZOOM_MAX_STEP_ADDR, &zoom_max_step, 1);
        // gFocus_info.max_step = (uint16_t)focus_max_step; //删
        // gIris_info.max_step = (uint16_t)iris_max_step;   //删
        // gZoom_info.max_step = (uint16_t)zoom_max_step;   //删
    //}
    //else
    //{
        // printf("DBG:No calibration data. Starting auto-calibration.\r\n");
        // gFocus_info.max_step = (uint16_t)focus_max_step;
        // gIris_info.max_step = (uint16_t)iris_max_step;
        // gZoom_info.max_step = (uint16_t)zoom_max_step;
        // Lens_Focus_Calibration_Init();
        // Lens_Iris_Calibration_Init();
        // Lens_Zoom_Calibration_Init();
        // WriteWordDataToFlash(CALIBRATION_FLAG_ADDR, CALIBRATION_DONE_FLAG);
    //}
    
    // Apply stored deltas
    {
        // In legacy code: memcpy(iris_compensate, iris_compensate_base, ...);
        // Arrays are externed in bsp_41949.h
        memcpy(iris_compensate, iris_compensate_base, IRIS_COMPENSATE_ARRAY_SIZE * sizeof(uint16_t));
        memcpy(zoom_compensate, zoom_compensate_base, ZOOM_COMPENSATE_ARRAY_SIZE * sizeof(uint16_t));
        
        int16_t iris_delta = 4317; 
        int16_t zoom_delta = 1433; 
        ReadShortDataFromFlash(IRIS_DELTA_ADDR, &iris_delta, 1);
        ReadShortDataFromFlash(ZOOM_DELTA_ADDR, &zoom_delta, 1);
        
        if ((uint16_t)iris_delta == 0xFFFF) iris_delta = 4317;
        if ((uint16_t)zoom_delta == 0xFFFF) zoom_delta = 1433;

        if (iris_delta != 0)
        {
            for (size_t i = 0; i < IRIS_COMPENSATE_ARRAY_SIZE; ++i)
            {
                int newv = (int)iris_compensate_base[i] - iris_delta;
                if (newv < 0)
                    newv = 0;
                // round to nearest multiple of 8 (hardware moves in 8-step chunks)
                newv = ROUND_TO_8(newv);
                iris_compensate[i] = (uint16_t)newv;
            }
            printf("DBG:Applied iris delta %d\r\n", (int)iris_delta);
        }
        if (zoom_delta != 0)
        {
            for (size_t i = 0; i < ZOOM_COMPENSATE_ARRAY_SIZE; ++i)
            {
                int newv = (int)zoom_compensate_base[i] - zoom_delta;
                if (newv < 0)
                    newv = 0;
                // round to nearest multiple of 8 (hardware moves in 8-step chunks)
                newv = ROUND_TO_8(newv);
                zoom_compensate[i] = (uint16_t)newv;
            }
            printf("DBG:Applied zoom delta %d\r\n", (int)zoom_delta);
        }
    }

    /* 电位器位置控制初始化 */
    MotorPosCtrl_Init(&g_focus_pos_ctx, FOCUS_MOTOR, FOCUS_AD);
    MotorPosCtrl_SetDir(&g_focus_pos_ctx, MS41949_MOTOR_CCW);
    MotorPosCtrl_SetDeadband(&g_focus_pos_ctx, 2);
    MotorPosCtrl_SetStagedParams(&g_focus_pos_ctx, 200, 50, 8, 4, 1, 8);

    MotorPosCtrl_Init(&g_zoom_pos_ctx, ZOOM_MOTOR, ZOOM_AD);
    MotorPosCtrl_SetDir(&g_zoom_pos_ctx, MS41949_MOTOR_CCW); /* CCW 使 ADC 增大 */
    MotorPosCtrl_SetDeadband(&g_zoom_pos_ctx, 2);
    MotorPosCtrl_SetStagedParams(&g_zoom_pos_ctx, 200, 50, 8, 4, 1, 8);
}

void motor_continue_move(uint8_t motor, uint8_t action, uint16_t speed)
{
    if (motor == FOCUS_MOTOR)
    {
        MotorPosCtrl_Stop(&g_focus_pos_ctx);  /* 中断位置控制 */
        gFocus_info.ctrl.task_id = LENS_TASK_FOCUS_MANUAL_MOVE;
        gFocus_info.target_dir = action; // 0:CW, 1:CCW, 2:STOP
        if (action != 2U && speed > 0U)
        {
            gFocus_info.max_speed = speed;
        }
        gFocus_info.action_state = 0;
    }
    else if (motor == IRIS_MOTOR)
    {
        gIris_info.ctrl.task_id = LENS_TASK_IRIS_MANUAL_MOVE;
        gIris_info.target_dir = action; 
        if (action != 2U && speed > 0U)
        {
            gIris_info.max_speed = speed;
        }
        gIris_info.action_state = 0;
    }
    else
    {
        MotorPosCtrl_Stop(&g_zoom_pos_ctx);    /* 中断位置控制 */
        gZoom_info.ctrl.task_id = LENS_TASK_ZOOM_MANUAL_MOVE;
        gZoom_info.target_dir = action; 
        if (action != 2U && speed > 0U)
        {
            gZoom_info.max_speed = speed;
        }
        gZoom_info.action_state = 0;
    }
}
#if 0
void motor_durability_test_init(uint8_t motor, uint8_t action, uint8_t time, uint8_t speed, uint8_t inter_wait, uint8_t period_wait)
{
    if (action == DURABILITY_CLEAR)
    {
        WriteWordDataToFlash(FOCUS_DURATION_CNT_ADDR, 0);
        WriteWordDataToFlash(IRIS_DURATION_CNT_ADDR, 0);
        WriteWordDataToFlash(ZOOM_DURATION_CNT_ADDR, 0);
        return;
    }
    else if (action == DURABILITY_STOP)
    {
        Lens_Focus_Durability_Test_End();
        Lens_Iris_Durability_Test_End();
        Lens_Zoom_Durability_Test_End();
    }
    else if (motor == FOCUS_MOTOR)
    {
        if (gFocus_info.durability.mode != action)
        {
            gFocus_info.action_state = 0;
        }
        if (gFocus_info.ctrl.task_id != LENS_TASK_FOCUS_DURABILITY_TEST)
        {
            gFocus_info.durability.cnt = (*(__IO uint32_t *)(FOCUS_DURATION_CNT_ADDR)); // 读取flash中保存的次数
            gFocus_info.action_state = 0;
        }
        gFocus_info.ctrl.task_id = LENS_TASK_FOCUS_DURABILITY_TEST;
        gFocus_info.durability.mode = action;
        gFocus_info.durability.time = time;
        gFocus_info.durability.speed = speed;
        gFocus_info.max_speed = speed;
        gFocus_info.durability.inter_wait = inter_wait;
        gFocus_info.durability.period_wait = period_wait;
    }
    else if (motor == IRIS_MOTOR)
    {
        if (gIris_info.durability.mode != action)
        {
            gIris_info.action_state = 0;
        }
        if (gIris_info.ctrl.task_id != LENS_TASK_IRIS_DURABILITY_TEST)
        {
            gIris_info.durability.cnt = (*(__IO uint32_t *)(IRIS_DURATION_CNT_ADDR)); // 读取flash中保存的次数
            gIris_info.action_state = 0;
        }
        gIris_info.ctrl.task_id = LENS_TASK_IRIS_DURABILITY_TEST;
        gIris_info.durability.mode = action;
        gIris_info.durability.time = time;
        gIris_info.durability.speed = speed;
        gIris_info.max_speed = speed;
        gIris_info.durability.inter_wait = inter_wait;
        gIris_info.durability.period_wait = period_wait;
    }
    else if (motor == ZOOM_MOTOR)
    {
        if (gZoom_info.durability.mode != action)
        {
            gZoom_info.action_state = 0;
        }
        if (gZoom_info.ctrl.task_id != LENS_TASK_ZOOM_DURABILITY_TEST)
        {
            gZoom_info.durability.cnt = (*(__IO uint32_t *)(ZOOM_DURATION_CNT_ADDR)); // 读取flash中保存的次数
            gZoom_info.action_state = 0;
        }
        gZoom_info.ctrl.task_id = LENS_TASK_ZOOM_DURABILITY_TEST;
        gZoom_info.durability.mode = action;
        gZoom_info.durability.time = time;
        gZoom_info.durability.speed = speed;
        gZoom_info.max_speed = speed;
        gZoom_info.durability.inter_wait = inter_wait;
        gZoom_info.durability.period_wait = period_wait;
    }
}
#endif
void motor_cnt_clean(uint8_t motor)
{
    if (motor == FOCUS_MOTOR) gFocus_info.cur_step = 0;
    else if (motor == IRIS_MOTOR) gIris_info.cur_step = 0;
    else gZoom_info.cur_step = 0;
}

void motor_position_get(void)
{
    uint8_t data[16];
    uint8_t check = 0;
    int i;

    data[0] = 0x55;
    data[1] = 0xAA;
    data[2] = 0x01;

    // Focus
    data[3] = (gFocus_info.cur_step >> 24) & 0xFF;
    data[4] = (gFocus_info.cur_step >> 16) & 0xFF;
    data[5] = (gFocus_info.cur_step >> 8) & 0xFF;
    data[6] = gFocus_info.cur_step & 0xFF;

    // Iris
    data[7] = (gIris_info.cur_step >> 24) & 0xFF;
    data[8] = (gIris_info.cur_step >> 16) & 0xFF;
    data[9] = (gIris_info.cur_step >> 8) & 0xFF;
    data[10] = gIris_info.cur_step & 0xFF;

    // Zoom
    data[11] = (gZoom_info.cur_step >> 24) & 0xFF;
    data[12] = (gZoom_info.cur_step >> 16) & 0xFF;
    data[13] = (gZoom_info.cur_step >> 8) & 0xFF;
    data[14] = gZoom_info.cur_step & 0xFF;

    for (i = 2; i < 15; i++) 
		check ^= data[i];
    data[15] = check;

    HAL_UART_Transmit(&huart3, data, 16, 100);
}

void Lens_Control(void)
{
    /* 电位器位置闭环激活时，跳过对应轴的手动移动，避免寄存器冲突 */
    uint8_t focus_pos_active = MotorPosCtrl_IsRunning(&g_focus_pos_ctx);
    uint8_t zoom_pos_active  = MotorPosCtrl_IsRunning(&g_zoom_pos_ctx);

    // Focus Tasks（位置控制激活时跳过手动移动）
    if (!focus_pos_active && gFocus_info.ctrl.task_id == LENS_TASK_FOCUS_MANUAL_MOVE) //{
        Lens_Manual_Focus_move();
    // } else if (gFocus_info.ctrl.task_id == LENS_TASK_FOCUS_DURABILITY_TEST) {
    //     Lens_Focus_Durability();
    // } else if (gFocus_info.ctrl.task_id == LENS_TASK_FOCUS_CALIBRATION) {
    //     Lens_Focus_Calibration();
    // }
    
    // Iris Tasks
    if (gIris_info.ctrl.task_id == LENS_TASK_IRIS_MANUAL_MOVE) //{
        Lens_Manual_Iris_move();
    // } else if (gIris_info.ctrl.task_id == LENS_TASK_IRIS_DURABILITY_TEST) {
    //     Lens_Iris_Durability();
    // } else if (gIris_info.ctrl.task_id == LENS_TASK_IRIS_CALIBRATION) {
    //     Lens_Iris_Calibration();
    // }
    
    // Zoom Tasks（位置控制激活时跳过手动移动）
    if (!zoom_pos_active && gZoom_info.ctrl.task_id == LENS_TASK_ZOOM_MANUAL_MOVE) //{
        Lens_Manual_Zoom_move();
    // } else if (gZoom_info.ctrl.task_id == LENS_TASK_ZOOM_DURABILITY_TEST) {
    //     Lens_Zoom_Durability();
    // } else if (gZoom_info.ctrl.task_id == LENS_TASK_ZOOM_CALIBRATION) {
    //     Lens_Zoom_Calibration();
    // }
    
    if (Lens_Linkage_IsActive())
    {
        MS41949_Run_Linkage();
    }
    else
    {
        /* 持续转动步数补充：低于阈值时重新填满，防止有限步数走完后意外停止。
         * 位置控制激活时跳过补充，由 MotorPosCtrl_Run 自行管理步数。 */
        if (!focus_pos_active
            && gFocus_info.ctrl.task_id == LENS_TASK_FOCUS_MANUAL_MOVE
            && gFocus_info.target_dir != 2U
            && A_remain_step > 0U
            && A_remain_step < 2000U)
        {
            MS_Set_Remain_Step(FOCUS_MOTOR_INTERFACE, FOCUS_MOVE_INFINITY_STEP);
        }
        if (gIris_info.ctrl.task_id == LENS_TASK_IRIS_MANUAL_MOVE
            && gIris_info.target_dir != 2U
            && B_remain_step > 0U
            && B_remain_step < 2000U)
        {
            MS_Set_Remain_Step(IRIS_MOTOR_INTERFACE, 0xFFFFU);
        }
        if (!zoom_pos_active
            && gZoom_info.ctrl.task_id == LENS_TASK_ZOOM_MANUAL_MOVE
            && gZoom_info.target_dir != 2U
            && D_remain_step > 0U
            && D_remain_step < 2000U)
        {
            MS_Set_Remain_Step(ZOOM_MOTOR_INTERFACE, 0xFFFFU);
        }

        MS41949_Run();
    }
#if 0
    // 检测电机停止事件并上报位置
    {
        static uint8_t last_start_step_Acount = 0;
        static uint8_t last_start_step_Bcount = 0;
        static uint8_t last_start_step_Dcount = 0;

        if ((last_start_step_Acount && !start_step_Acount) || (last_start_step_Bcount && !start_step_Bcount) ||
            (last_start_step_Dcount && !start_step_Dcount))
        {
            motor_position_get();
        }

        last_start_step_Acount = start_step_Acount;
        last_start_step_Bcount = start_step_Bcount;
        last_start_step_Dcount = start_step_Dcount;
    }
        #endif
}

void Lens_Manual_Focus_move(void)
{
    if (gFocus_info.action_state == 0)
    {
        gFocus_info.action_state = 1;
        if (gFocus_info.target_dir == 2) // Stop
        {
            // MS_Set_A_Stop();
            // gFocus_info.action_state = 0;
            // gFocus_info.ctrl.task_id = LENS_TASK_FREE;
            MS_Set_Remain_Step(FOCUS_MOTOR_INTERFACE, 0);
        }
        else
        {
            MS_Set_Target_Dir(FOCUS_MOTOR_INTERFACE, gFocus_info.target_dir);
            MS_Set_Max_Speed(FOCUS_MOTOR_INTERFACE, gFocus_info.max_speed);
            MS_Set_Remain_Step(FOCUS_MOTOR_INTERFACE, FOCUS_MOVE_INFINITY_STEP);
        }
    }
}
#if 0
void Lens_Focus_Durability_Test_End(void)
{
    focus_start_timer = 0;
    gFocus_info.ctrl.task_id = LENS_TASK_FREE;
    MS_Set_Remain_Step(FOCUS_MOTOR_INTERFACE, 0);
    MS_Set_A_Stop();
    start_step_Acount = 0;
    WriteWordDataToFlash(FOCUS_DURATION_CNT_ADDR, gFocus_info.durability.cnt);
}
#endif
void Lens_Focus_Durability(void)
{
    static uint8_t step_count_flag = 0;
    switch (gFocus_info.action_state)
    {
        case 0:
            MS_Set_Target_Dir(FOCUS_MOTOR_INTERFACE, FOCUS_PI_LOW_DIR);
            MS_Set_Max_Speed(FOCUS_MOTOR_INTERFACE, 1);
            MS_Set_Remain_Step(FOCUS_MOTOR_INTERFACE, DURABILITY_STEP);
            // printf("DBG:Focus durability test start: mode %d, speed %d\r\n",
            // gFocus_info.durability.mode,gFocus_info.durability.speed);
            if (!Focus_PI_high_block_check())
            {
                MS_Set_Max_Speed(FOCUS_MOTOR_INTERFACE, DURABILITY_SPEED);
                gFocus_info.cur_step = 0;
                gFocus_info.action_state = 1;
                start_step_Acount = 1;
                step_count_flag = 0; // 重置计时标志
            }
            break;
        case 1:                             // 次数到达或收到光电开关信号后停止。
            if (Focus_PI_low_block_check()) // Focus到达了PI
            {
                MS_Set_A_Stop();
                printf("DBG:focus to high step_count %d\r\n", gFocus_info.cur_step);
                start_step_Acount = 0; // 暂停计时器3的步数计算
                gFocus_info.action_state = 2;
                focus_start_timer = 1; // 计时器4开始focus_time_cnt++
                focus_time_cnt = 0;    // 计时器4计数
                printf("DBG:Aging Test: FOCUS stopped at LOW limit.\r\n");
            }
            break;
        case 2: // 等待，时间到后开始调头走
            if (!step_count_flag)
            {
                if (focus_time_cnt >= 400)
                {
                    MS_Set_Target_Dir(FOCUS_MOTOR_INTERFACE, FOCUS_PI_HIGH_DIR); // 开始掉头向机械限位方向移动
                    MS_Set_Max_Speed(FOCUS_MOTOR_INTERFACE, 1);
                    MS_Set_Remain_Step(FOCUS_MOTOR_INTERFACE, DURABILITY_STEP);
                    focus_start_timer = 0;
                    step_count_flag = 1;
                    // printf("DBG:Focus durability turning to HIGH direction.\n");
                }
            }
            if (!Focus_PI_low_block_check())
            {
                MS_Set_Max_Speed(FOCUS_MOTOR_INTERFACE, DURABILITY_SPEED);
                start_step_Acount = 1;
                step_count_flag = 0;
                gFocus_info.action_state = 3; // 只在第一次进入时计时
            }
            break;
        case 3:                              // 等待步数走完或收到光电开关信号后停止。
            if (Focus_PI_high_block_check()) // Focus到达了PI
            {
                MS_Set_A_Stop();
                printf("DBG:focus to high step_count %d\r\n", gFocus_info.cur_step);
                start_step_Acount = 0;
                gFocus_info.action_state = 4;
                focus_start_timer = 1;
                focus_time_cnt = 0;
                printf("DBG:Aging Test: FOCUS stopped at HIGH limit.\r\n");
            }
            break;
        case 4: // 等待 period_wait时间，然后掉头
            if (focus_time_cnt >= 400)
            {
                gFocus_info.durability.cnt++;
                focus_start_timer = 0;
                printf("DBG:Focus durability cnt:%d\r\n", gFocus_info.durability.cnt);
                if (gFocus_info.durability.cnt % 100 == 0 &&
                    gFocus_info.durability.cnt != 0) // 每100次保存一次
                {
                    WriteWordDataToFlash(FOCUS_DURATION_CNT_ADDR, gFocus_info.durability.cnt);
                }
                gFocus_info.action_state = 0;
            }
            break;
    }
}
#if 0
void Lens_Focus_Calibration_Init(void)
{
    gFocus_info.ctrl.task_id = LENS_TASK_FOCUS_CALIBRATION;
    g_focus_calibration_state = 0;
}

void Lens_Focus_Calibration(void)
{
    switch (g_focus_calibration_state)
    {
        case 0: // 状态0：初始化，慢速走向一个边界
            printf("DBG:Focus Calibration Step 0: Moving to LOW limit...\r\n");
            MS_Set_Target_Dir(FOCUS_MOTOR_INTERFACE, FOCUS_PI_LOW_DIR);
            MS_Set_Max_Speed(FOCUS_MOTOR_INTERFACE, 1);
            MS_Set_Remain_Step(FOCUS_MOTOR_INTERFACE, 65535);
            g_focus_calibration_state = 1;
            break;

        case 1: // 状态1：等待到达低位传感器
            if (Focus_PI_low_block_check())
            {
                printf("DBG:Focus Calibration Step 1: LOW limit reached.\r\n");
                MS_Set_A_Stop();
                // 将当前位置定义为零点
                motor_cnt_clean(FOCUS_MOTOR);
                // 等待电机完全稳定
                osDelay(200);
                g_focus_calibration_state = 2;
            }
            break;

        case 2: // 状态2：慢速走向另一个边界（高位传感器），并开始计数
            printf("DBG:Focus Calibration Step 2: Moving to HIGH limit and counting...\r\n");
            MS_Set_Target_Dir(FOCUS_MOTOR_INTERFACE,
                              (FOCUS_PI_LOW_DIR == FOCUS_MOVE_MIN_DIR ? FOCUS_MOVE_MAX_DIR : FOCUS_MOVE_MIN_DIR));
            MS_Set_Max_Speed(FOCUS_MOTOR_INTERFACE, 1);
            MS_Set_Remain_Step(FOCUS_MOTOR_INTERFACE, 65535);
            g_focus_calibration_state = 3;
            break;

        case 3: // 状态3：等待到达高位传感器
            if (Focus_PI_high_block_check())
            {
                printf("DBG:Focus Calibration Step 3: HIGH limit reached.\r\n");
                MS_Set_A_Stop();
                // gFocus_info.max_step = abs(gFocus_info.cur_step) - 50; // 减去一个安全余量，防止过冲
                gFocus_info.max_step = gFocus_info.cur_step;
                printf("DBG:Focus Calibration complete! Measured max_step: %d\r\n", gFocus_info.max_step);
                WriteWordDataToFlash(FOCUS_MAX_STEP_ADDR, gFocus_info.max_step);
                g_focus_calibration_state = 4;
            }
            break;
        case 4:
            gFocus_info.ctrl.task_id = LENS_TASK_FREE; // 释放任务
            break;
    }
}

void Lens_Iris_Durability_Test_End(void)
{
    iris_start_timer = 0;
    gIris_info.ctrl.task_id = LENS_TASK_FREE;
    MS_Set_Remain_Step(IRIS_MOTOR_INTERFACE, 0);
    MS_Set_B_Stop();
    start_step_Bcount = 0;
    WriteWordDataToFlash(IRIS_DURATION_CNT_ADDR, gIris_info.durability.cnt);
}
#endif
void Lens_Manual_Iris_move(void)
{
    if (gIris_info.action_state == 0)
    {
        gIris_info.action_state = 1;
        if (gIris_info.target_dir == 2)
        {
            // MS_Set_B_Stop();
            // gIris_info.action_state = 0;
            // gIris_info.ctrl.task_id = LENS_TASK_FREE;
            MS_Set_Remain_Step(IRIS_MOTOR_INTERFACE, 0);
        }
        else
        {
            MS_Set_Target_Dir(IRIS_MOTOR_INTERFACE, gIris_info.target_dir);
            MS_Set_Max_Speed(IRIS_MOTOR_INTERFACE, gIris_info.max_speed);
            MS_Set_Remain_Step(IRIS_MOTOR_INTERFACE, 0xFFFF);
        }
        MS_Update_Lens_B_Ctrl();
    }
}
#if 0
void Lens_Iris_Durability(void)
{
    static uint8_t step_count_flag = 0;
    switch (gIris_info.action_state)
    {
        case 0: // 状态初始化，设置走向PI方向，
            MS_Set_Target_Dir(IRIS_MOTOR_INTERFACE, IRIS_PI_LOW_DIR);
            MS_Set_Max_Speed(IRIS_MOTOR_INTERFACE, 1);
            MS_Set_Remain_Step(IRIS_MOTOR_INTERFACE, 65535);
            // printf("DBG:Iris durability test start:\r\n");
            if (!Iris_PI_high_block_check())
            {
                MS_Set_Max_Speed(IRIS_MOTOR_INTERFACE, 4);
                gIris_info.cur_step = 0;
                gIris_info.action_state = 1;
                start_step_Bcount = 1;
                step_count_flag = 0; // 重置计时标志
                // printf("DBG:Iris moving to LOW direction.\n");
            }
            break;
        case 1:                            // 次数到达或收到光电开关信号后停止。
            if (Iris_PI_low_block_check()) // Focus到达了PI
            {
                MS_Set_B_Stop();
                printf("DBG:to low step_count %d\r\n", gIris_info.cur_step);
                start_step_Bcount = 0; // 暂停计时器3的步数计算
                gIris_info.action_state = 2;
                iris_start_timer = 1; // 计时器4开始focus_time_cnt++
                iris_time_cnt = 0;    // 计时器4计数
                // printf("DBG:Iris PI LOW triggered!\n");
            }
            break;
        case 2: // 等待，时间到后开始调头走
            if (!step_count_flag)
            {
                if (iris_time_cnt >= 200)
                {
                    MS_Set_Target_Dir(IRIS_MOTOR_INTERFACE, IRIS_PI_HIGH_DIR); // 开始掉头向机械限位方向移动
                    MS_Set_Max_Speed(IRIS_MOTOR_INTERFACE, 1);
                    MS_Set_Remain_Step(IRIS_MOTOR_INTERFACE, 65535);
                    iris_start_timer = 0;
                    step_count_flag = 1;
                    // printf("DBG:Iris durability turning to HIGH direction.\n");
                }
            }
            if (!Iris_PI_low_block_check())
            {
                MS_Set_Max_Speed(IRIS_MOTOR_INTERFACE, 4);
                start_step_Bcount = 1;
                step_count_flag = 0;
                gIris_info.action_state = 3; // 只在第一次进入时计时
                // printf("DBG:Iris moving to HIGH direction.\n");
            }
            break;
        case 3:                             // 等待步数走完或收到光电开关信号后停止。
            if (Iris_PI_high_block_check()) // Focus到达了PI
            {
                MS_Set_B_Stop();
                printf("DBG:to high step_count %d\r\n", gIris_info.cur_step);
                start_step_Bcount = 0;
                gIris_info.action_state = 4;
                iris_start_timer = 1;
                iris_time_cnt = 0;
                // printf("DBG:IRIS PI HIGH triggered!\n");
            }
            break;
        case 4: // 等待 period_wait时间，然后掉头
            if (iris_time_cnt >= 200)
            {
                gIris_info.durability.cnt++;
                iris_start_timer = 0;
                // printf("DBG:Focus durability cnt:%d\r\n", gFocus_info.durability.cnt);
                if (gIris_info.durability.cnt % 100 == 0) // 每100次保存一次
                {
                    WriteWordDataToFlash(IRIS_DURATION_CNT_ADDR, gIris_info.durability.cnt);
                }
                gIris_info.action_state = 0;
            }
            break;
    }
}

void Lens_Iris_Calibration_Init(void)
{
    gIris_info.ctrl.task_id = LENS_TASK_IRIS_CALIBRATION;
    g_iris_calibration_state = 0;
}

void Lens_Iris_Calibration(void)
{
    switch (g_iris_calibration_state)
    {
        case 0: // 状态0：初始化，慢速走向一个边界
            printf("DBG:Iris Calibration Step 0: Moving to LOW limit...\r\n");
            MS_Set_Target_Dir(IRIS_MOTOR_INTERFACE, IRIS_PI_LOW_DIR);
            MS_Set_Max_Speed(IRIS_MOTOR_INTERFACE, 1);       // 使用一个非常低的速度以确保能安全停止
            MS_Set_Remain_Step(IRIS_MOTOR_INTERFACE, 65535); // 给一个足够大的步数
            g_iris_calibration_state = 1;
            break;

        case 1:                            // 状态1：等待到达低位传感器
            if (Iris_PI_low_block_check()) // 使用Iris/Zoom的光电开关
            {
                printf("DBG:Iris Calibration Step 1: LOW limit reached.\r\n");
                MS_Set_B_Stop();             // 停止B电机
                motor_cnt_clean(IRIS_MOTOR); // 清零Iris步数
                osDelay(200);
                g_iris_calibration_state = 2;
            }
            break;

        case 2: // 状态2：慢速走向另一个边界（高位传感器），并开始计数
            printf("DBG:Iris Calibration Step 2: Moving to HIGH limit and counting...\r\n");
            MS_Set_Target_Dir(IRIS_MOTOR_INTERFACE,
                              (IRIS_PI_LOW_DIR == IRIS_MOVE_MIN_DIR ? IRIS_MOVE_MAX_DIR : IRIS_MOVE_MIN_DIR));
            MS_Set_Max_Speed(IRIS_MOTOR_INTERFACE, 1);
            MS_Set_Remain_Step(IRIS_MOTOR_INTERFACE, 65535);
            g_iris_calibration_state = 3;
            break;

        case 3: // 状态3：等待到达高位传感器
            if (Iris_PI_high_block_check())
            {
                printf("DBG:Iris Calibration Step 3: HIGH limit reached.\r\n");
                MS_Set_B_Stop();
                // gIris_info.max_step = abs(gIris_info.cur_step) - 50; // 减去一个安全余量
                gIris_info.max_step = gIris_info.cur_step;
                printf("DBG:Iris Calibration complete! Measured max_step: %d\r\n", gIris_info.max_step);
                WriteWordDataToFlash(IRIS_MAX_STEP_ADDR, gIris_info.max_step);
                g_iris_calibration_state = 4;
            }
            break;
        case 4:                                       // 状态4：校准完成
            gIris_info.ctrl.task_id = LENS_TASK_FREE; // 释放任务
            break;
    }
}
#endif
void Lens_Manual_Zoom_move(void)
{
    if (gZoom_info.action_state == 0)
    {
        gZoom_info.action_state = 1;
        if (gZoom_info.target_dir == 2)
        {
            //  MS_Set_D_Stop(); 
            //  gZoom_info.action_state = 0;
            //  gZoom_info.ctrl.task_id = LENS_TASK_FREE;
            MS_Set_Remain_Step(ZOOM_MOTOR_INTERFACE, 0);
        }
        else
        {
             MS_Set_Target_Dir(ZOOM_MOTOR_INTERFACE, gZoom_info.target_dir);
             MS_Set_Max_Speed(ZOOM_MOTOR_INTERFACE, gZoom_info.max_speed);
             MS_Set_Remain_Step(ZOOM_MOTOR_INTERFACE, 0xFFFF);
        }
    }
}
#if 0
void Lens_Zoom_Durability_Test_End(void)
{
    zoom_start_timer = 0;
    gZoom_info.ctrl.task_id = LENS_TASK_FREE;
    MS_Set_Remain_Step(ZOOM_MOTOR_INTERFACE, 0);
    MS_Set_D_Stop();
    start_step_Dcount = 0;
    WriteWordDataToFlash(ZOOM_DURATION_CNT_ADDR, gZoom_info.durability.cnt);
}

void Lens_Zoom_Durability(void)
{
    static uint8_t step_count_flag = 0;
    switch (gZoom_info.action_state)
    {
        case 0: // 状态初始化，设置走向PI方向，
            MS_Set_Target_Dir(ZOOM_MOTOR_INTERFACE, ZOOM_PI_LOW_DIR);
            MS_Set_Max_Speed(ZOOM_MOTOR_INTERFACE, 1);
            MS_Set_Remain_Step(ZOOM_MOTOR_INTERFACE, 65535);
            // printf("DBG:Zoom durability test start:\r\n");
            if (!Zoom_PI_high_block_check())
            {
                MS_Set_Max_Speed(ZOOM_MOTOR_INTERFACE, 4);
                gZoom_info.cur_step = 0;
                gZoom_info.action_state = 1;
                start_step_Dcount = 1;
                step_count_flag = 0; // 重置计时标志
                // printf("DBG:Zoom moving to LOW direction.\n");
            }
            break;
        case 1:                            // 次数到达或收到光电开关信号后停止。
            if (Zoom_PI_low_block_check()) // Focus到达了PI
            {
                MS_Set_D_Stop();
                printf("DBG:to low step_count %d\r\n", gZoom_info.cur_step);
                start_step_Dcount = 0; // 暂停计时器3的步数计算
                gZoom_info.action_state = 2;
                zoom_start_timer = 1; // 计时器4开始focus_time_cnt++
                zoom_time_cnt = 0;    // 计时器4计数
                // printf("DBG:Zoom PI LOW triggered!\n");
            }
            break;
        case 2: // 等待，时间到后开始调头走
            if (!step_count_flag)
            {
                if (zoom_time_cnt >= 200)
                {
                    MS_Set_Target_Dir(ZOOM_MOTOR_INTERFACE, ZOOM_PI_HIGH_DIR); // 开始掉头向机械限位方向移动
                    MS_Set_Max_Speed(ZOOM_MOTOR_INTERFACE, 1);
                    MS_Set_Remain_Step(ZOOM_MOTOR_INTERFACE, 65535);
                    zoom_start_timer = 0;
                    step_count_flag = 1;
                    // printf("DBG:Zoom durability turning to HIGH direction.\n");
                }
            }
            if (!Zoom_PI_low_block_check())
            {
                MS_Set_Max_Speed(ZOOM_MOTOR_INTERFACE, 4);
                start_step_Dcount = 1;
                step_count_flag = 0;
                gZoom_info.action_state = 3; // 只在第一次进入时计时
                // printf("DBG:Zoom moving to HIGH direction.\n");
            }
            break;
        case 3:                             // 等待步数走完或收到光电开关信号后停止。
            if (Zoom_PI_high_block_check()) // Focus到达了PI
            {
                MS_Set_D_Stop();
                printf("DBG:to high step_count %d\r\n", gZoom_info.cur_step);
                start_step_Dcount = 0;
                gZoom_info.action_state = 4;
                zoom_start_timer = 1;
                zoom_time_cnt = 0;
                // printf("DBG:ZOOM PI HIGH triggered!\n");
            }
            break;
        case 4: // 等待 period_wait时间，然后掉头
            if (zoom_time_cnt >= 200)
            {
                gZoom_info.durability.cnt++;
                zoom_start_timer = 0;
                // printf("DBG:Focus durability cnt:%d\r\n", gFocus_info.durability.cnt);
                if (gZoom_info.durability.cnt % 100 == 0) // 每100次保存一次
                {
                    WriteWordDataToFlash(ZOOM_DURATION_CNT_ADDR, gZoom_info.durability.cnt);
                }
                gZoom_info.action_state = 0;
            }
            break;
    }
}

void Lens_Zoom_Calibration_Init(void)
{
    gZoom_info.ctrl.task_id = LENS_TASK_ZOOM_CALIBRATION;
    g_zoom_calibration_state = 0;
}

void Lens_Zoom_Calibration(void)
{
    switch (g_zoom_calibration_state)
    {
        case 0: // 状态0：初始化，慢速走向一个边界
            printf("DBG:Zoom Calibration Step 0: Moving to LOW limit...\r\n");
            MS_Set_Target_Dir(ZOOM_MOTOR_INTERFACE, ZOOM_PI_LOW_DIR);
            MS_Set_Max_Speed(ZOOM_MOTOR_INTERFACE, 1);       // 使用一个非常低的速度以确保能安全停止
            MS_Set_Remain_Step(ZOOM_MOTOR_INTERFACE, 65535); // 给一个足够大的步数
            g_zoom_calibration_state = 1;
            break;

        case 1:                            // 状态1：等待到达低位传感器
            if (Zoom_PI_low_block_check()) // 使用Zoom的光电开关
            {
                printf("DBG:Zoom Calibration Step 1: LOW limit reached.\r\n");
                MS_Set_B_Stop();             // 停止B电机
                motor_cnt_clean(ZOOM_MOTOR); // 清零Zoom步数
                osDelay(200);
                g_zoom_calibration_state = 2;
            }
            break;

        case 2: // 状态2：慢速走向另一个边界（高位传感器），并开始计数
            printf("DBG:Zoom Calibration Step 2: Moving to HIGH limit and counting...\r\n");
            MS_Set_Target_Dir(ZOOM_MOTOR_INTERFACE,
                              (ZOOM_PI_LOW_DIR == ZOOM_MOVE_MIN_DIR ? ZOOM_MOVE_MAX_DIR : ZOOM_MOVE_MIN_DIR));
            MS_Set_Max_Speed(ZOOM_MOTOR_INTERFACE, 1);
            MS_Set_Remain_Step(ZOOM_MOTOR_INTERFACE, 65535);
            g_zoom_calibration_state = 3;
            break;

        case 3: // 状态3：等待到达高位传感器
            if (Zoom_PI_high_block_check())
            {
                printf("DBG:Zoom Calibration Step 3: HIGH limit reached.\r\n");
                MS_Set_B_Stop();
                // gZoom_info.max_step = abs(gZoom_info.cur_step) - 50; // 减去一个安全余量
                gZoom_info.max_step = gZoom_info.cur_step;
                printf("DBG:Zoom Calibration complete! Measured max_step: %d\r\n", gZoom_info.max_step);
                WriteWordDataToFlash(ZOOM_MAX_STEP_ADDR, gZoom_info.max_step);
                g_zoom_calibration_state = 4;
            }
            break;
        case 4:                                       // 状态4：校准完成
            gZoom_info.ctrl.task_id = LENS_TASK_FREE; // 释放任务
            break;
    }
}
#endif
void limit_detection(void)
{
    // static uint32_t limit_det_counter = 0;
    // if (++limit_det_counter < LIMIT_DET_INTERVAL_COUNT) return;
    // limit_det_counter = 0;
    uint8_t focus_low,focus_high,iris_low,iris_high,zoom_low,zoom_high = 0;

    if (Focus_PI_low_block_check()) {
        //printf("DBG:Focus Low Trigger\r\n");
        focus_low = 1;
    }
    else
        focus_low = 0;
    if (Focus_PI_high_block_check()) {
        //printf("DBG:Focus High Trigger\r\n");
        focus_high = 1;
    }
    else
        focus_high = 0;
    if (Zoom_PI_low_block_check())
    {
        // printf("DBG:Zoom Low Trigger\r\n");
        zoom_low = 1;
    }
    else
        zoom_low = 0;
    if (Zoom_PI_high_block_check())
    {
        // printf("DBG:Zoom High Trigger\r\n");
        zoom_high = 1;
    }
    else
        zoom_high = 0;
    if (Iris_PI_low_block_check()) {
        //printf("DBG:Iris Low Trigger\r\n");
        iris_low = 1;
    }
    else
        iris_low = 0;
    if (Iris_PI_high_block_check()) {
        //printf("DBG:Iris High Trigger\r\n");
        iris_high = 1;
    }
    else
        iris_high = 0;
    printf("DBG:Limit Status - Focus Low: %d, Focus High: %d, G03 Low: %d, G03 High: %d, G02 Low: %d, G02 High: %d\r\n",focus_low, focus_high, zoom_low, zoom_high, iris_low, iris_high);
}

void Lens_IrisZoom_Simple_Aging_Run(void)
{
    enum
    {
        AGE_INIT_FWD = 0,
        AGE_WAIT_FWD_STOPS = 1,
        AGE_WAIT_AFTER_FWD = 2,
        AGE_INIT_REV = 3,
        AGE_WAIT_REV_STOPS = 4,
        AGE_WAIT_AFTER_REV = 5
    };
    static uint8_t state = AGE_INIT_FWD;
    static uint8_t iris_stopped = 0;
    static uint8_t zoom_stopped = 0;
    static uint8_t last_state = 0xFF;
    static uint32_t state_enter_tick = 0;
    static uint32_t last_stuck_log_tick = 0;

    uint32_t now_tick = HAL_GetTick();
    if (state != last_state)
    {
        last_state = state;
        state_enter_tick = now_tick;
        last_stuck_log_tick = 0;
    }
    else if ((uint32_t)(now_tick - state_enter_tick) >= 30000U)
    {
        if (last_stuck_log_tick == 0U || (uint32_t)(now_tick - last_stuck_log_tick) >= 1000U)
        {
            last_stuck_log_tick = now_tick;
            printf("WARN:Aging stuck state=%u elapsed=%lums iris_stop=%u zoom_stop=%u\r\n",
                   (unsigned)state,
                   (unsigned long)(now_tick - state_enter_tick),
                   (unsigned)iris_stopped,
                   (unsigned)zoom_stopped);
        }
    }

    switch (state)
    {
        case AGE_INIT_FWD:
            iris_stopped = 0;
            zoom_stopped = 0;
            MS_Set_Target_Dir(IRIS_MOTOR_INTERFACE, IRIS_PI_LOW_DIR);
            MS_Set_Max_Speed(IRIS_MOTOR_INTERFACE, DURABILITY_SPEED);
            MS_Set_Remain_Step(IRIS_MOTOR_INTERFACE, DURABILITY_STEP);

            MS_Set_Target_Dir(ZOOM_MOTOR_INTERFACE, ZOOM_PI_HIGH_DIR);
            MS_Set_Max_Speed(ZOOM_MOTOR_INTERFACE, DURABILITY_SPEED);
            MS_Set_Remain_Step(ZOOM_MOTOR_INTERFACE, DURABILITY_STEP);
            state = AGE_WAIT_FWD_STOPS;
            // printf("DBG:Aging Test: FWD started.\n");
            break;

        case AGE_WAIT_FWD_STOPS:
            if (!iris_stopped && Iris_PI_low_block_check())
            {
                MS_Set_B_Stop();
                iris_stopped = 1;
                printf("DBG:Aging Test: G02 stopped at LOW limit.\r\n");
                //printf("DBG:iris to high step_count %d\r\n", gIris_info.cur_step);
                gIris_info.cur_step = 0;
            }
            if (!zoom_stopped && Zoom_PI_high_block_check())
            {
                MS_Set_D_Stop();
                zoom_stopped = 1;
                printf("DBG:Aging Test: G03 stopped at HIGH limit.\r\n");
                //printf("DBG:zoom to high step_count %d\r\n", gZoom_info.cur_step);
                gZoom_info.cur_step = 0;
            }
            if (iris_stopped && zoom_stopped)
            {
                iris_time_cnt = 0;    // 复用 IRIS 计时器计数（TIM4：5ms 节拍）
                iris_start_timer = 1; // 开始计时
                state = AGE_WAIT_AFTER_FWD;
                // printf("DBG:Aging Test: Both stopped, waiting after FWD.\n");
            }
            break;

        case AGE_WAIT_AFTER_FWD:
            if (iris_time_cnt >= 400) // 400*5ms = 2000ms
            {
                iris_start_timer = 0;
                state = AGE_INIT_REV;
                // printf("DBG:Aging Test: Wait after FWD complete, starting REV.\n");
            }
            break;

        case AGE_INIT_REV:
            iris_stopped = 0;
            zoom_stopped = 0;
            MS_Set_Target_Dir(IRIS_MOTOR_INTERFACE, IRIS_PI_HIGH_DIR);
            MS_Set_Max_Speed(IRIS_MOTOR_INTERFACE, DURABILITY_SPEED);
            MS_Set_Remain_Step(IRIS_MOTOR_INTERFACE, DURABILITY_STEP);

            MS_Set_Target_Dir(ZOOM_MOTOR_INTERFACE, ZOOM_PI_LOW_DIR);
            MS_Set_Max_Speed(ZOOM_MOTOR_INTERFACE, DURABILITY_SPEED);
            MS_Set_Remain_Step(ZOOM_MOTOR_INTERFACE, DURABILITY_STEP);
            state = AGE_WAIT_REV_STOPS;
            // printf("DBG:Aging Test: REV started.\n");
            break;

        case AGE_WAIT_REV_STOPS:
            if (!iris_stopped && Iris_PI_high_block_check())
            {
                MS_Set_B_Stop();
                iris_stopped = 1;
                printf("DBG:Aging Test: G02 stopped at HIGH limit.\r\n");
                //printf("DBG:iris to high step_count %d\r\n", gIris_info.cur_step);
                gIris_info.cur_step = 0;
            }
            if (!zoom_stopped && Zoom_PI_low_block_check())
            {
                MS_Set_D_Stop();
                zoom_stopped = 1;
                printf("DBG:Aging Test: G03 stopped at LOW limit.\r\n");
                //printf("DBG:zoom to low step_count %d\r\n", gZoom_info.cur_step);
                gZoom_info.cur_step = 0;
            }
            if (iris_stopped && zoom_stopped)
            {
                iris_time_cnt = 0;
                iris_start_timer = 1;
                state = AGE_WAIT_AFTER_REV;
                // printf("DBG:Aging Test: Both stopped, waiting after REV.\n");
            }
            break;

        case AGE_WAIT_AFTER_REV:
            if (iris_time_cnt >= 400) // 2s 间隔
            {
                iris_start_timer = 0;
                state = AGE_INIT_FWD; // 循环往复
                // printf("DBG:Aging Test: Wait after REV complete, starting FWD.\n");
                gZoom_info.durability.cnt++;
                printf("DBG:GO2 GO3 durability cnt:%d\r\n", gZoom_info.durability.cnt);
                if (gZoom_info.durability.cnt % 100 == 0 && gZoom_info.durability.cnt != 0) // 每100次保存一次
                {
                    WriteWordDataToFlash(ZOOM_DURATION_CNT_ADDR, gZoom_info.durability.cnt);
                }
            }
            break;
    }
}
