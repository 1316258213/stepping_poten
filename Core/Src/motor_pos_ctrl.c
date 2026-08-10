/**
 * @file    motor_pos_ctrl.c
 * @brief   步进电机指定位置移动模块（电位器ADC反馈）
 *
 * 支持两种控制策略：
 *   1. 分段减速 (POS_CTRL_MODE_STAGED)：越靠近目标速度越低
 *   2. PID 控制 (POS_CTRL_MODE_PID)：实时误差反馈调速
 *
 * 周期调用 MotorPosCtrl_Run() 推进状态机。
 */

#include "motor_pos_ctrl.h"
#include "adc.h"
#include "bsp_41949.h"
#include "lens_ctl.h"
#include <stdio.h>

/* ================================================================
 *  内部辅助：电机 → MS41949 接口映射
 * ================================================================ */
static uint8_t motor_to_iface(uint8_t motor)
{
    switch (motor) {
    case ZOOM_MOTOR:  return ZOOM_MOTOR_INTERFACE;  /* MS41949_MOTOR_D */
    case FOCUS_MOTOR: return FOCUS_MOTOR_INTERFACE; /* MS41949_MOTOR_A */
    case IRIS_MOTOR:  return IRIS_MOTOR_INTERFACE;  /* MS41949_MOTOR_B */
    default:          return 0U;
    }
}

static volatile uint8_t* motor_running_flag(uint8_t motor)
{
    switch (motor) {
    case ZOOM_MOTOR:  return &motor_D_running_flg;
    case FOCUS_MOTOR: return &motor_A_running_flg;
    case IRIS_MOTOR:  return &motor_B_running_flg;
    default:          return NULL;
    }
}

/* 位置控制旁路：通知 MS_Update_Lens_*_Ctrl 跳过梯形加减速 */
static void pos_ctrl_set_bypass(uint8_t iface)
{
    switch (iface) {
    case MS41949_MOTOR_A: pos_ctrl_bypass_A = 1; break;
    case MS41949_MOTOR_B: pos_ctrl_bypass_B = 1; break;
    case MS41949_MOTOR_D: pos_ctrl_bypass_D = 1; break;
    default: break;
    }
}

/* ================================================================
 *  API 实现
 * ================================================================ */

void MotorPosCtrl_Init(MotorPosCtrl_Ctx *ctx, uint8_t motor, uint8_t adc_ch)
{
    if (ctx == NULL) return;
    ctx->motor      = motor;
    ctx->adc_ch     = adc_ch;
    ctx->adc_inc_dir = MS41949_MOTOR_CW;
    ctx->target_adc = 0;
    ctx->deadband   = 10;
    ctx->mode       = POS_CTRL_MODE_STAGED;

    /* 分段减速默认值 */
    ctx->staged_far_thresh    = 200;
    ctx->staged_near_thresh   = 50;
    ctx->staged_speed_far     = 8;
    ctx->staged_speed_mid     = 4;
    ctx->staged_speed_near    = 1;
    ctx->staged_step_per_tick = 8;

    /* PID 默认值 */
    ctx->pid_kp         = 256;   /* 1.0  in Q8.8 */
    ctx->pid_ki         = 5;     /* ~0.02 */
    ctx->pid_kd         = 128;   /* 0.5 */
    ctx->pid_integral   = 0;
    ctx->pid_last_error = 0;
    ctx->pid_out_min    = 1;
    ctx->pid_out_max    = 15;

    ctx->active = 0;
    ctx->done   = 0;
}

void MotorPosCtrl_SetDir(MotorPosCtrl_Ctx *ctx, uint8_t adc_inc_dir)
{
    if (ctx == NULL) return;
    ctx->adc_inc_dir = adc_inc_dir;
}

void MotorPosCtrl_SetDeadband(MotorPosCtrl_Ctx *ctx, uint16_t deadband)
{
    if (ctx == NULL) return;
    ctx->deadband = deadband;
}

void MotorPosCtrl_SetMode(MotorPosCtrl_Ctx *ctx, uint8_t mode)
{
    if (ctx == NULL) return;
    ctx->mode = mode;
}

void MotorPosCtrl_SetTarget(MotorPosCtrl_Ctx *ctx, uint16_t target_adc)
{
    if (ctx == NULL) return;
    ctx->target_adc = target_adc;
    ctx->active     = 1;
    ctx->done       = 0;
    /* 重置PID状态 */
    ctx->pid_integral   = 0;
    ctx->pid_last_error = 0;
}

void MotorPosCtrl_SetStagedParams(MotorPosCtrl_Ctx *ctx,
    uint16_t far_thresh, uint16_t near_thresh,
    uint8_t speed_far, uint8_t speed_mid, uint8_t speed_near,
    uint16_t step_per_tick)
{
    if (ctx == NULL) return;
    ctx->staged_far_thresh    = far_thresh;
    ctx->staged_near_thresh   = near_thresh;
    ctx->staged_speed_far     = speed_far;
    ctx->staged_speed_mid     = speed_mid;
    ctx->staged_speed_near    = speed_near;
    ctx->staged_step_per_tick = step_per_tick;
}

void MotorPosCtrl_SetPIDParams(MotorPosCtrl_Ctx *ctx,
    int16_t kp, int16_t ki, int16_t kd,
    int16_t out_min, int16_t out_max)
{
    if (ctx == NULL) return;
    ctx->pid_kp      = kp;
    ctx->pid_ki      = ki;
    ctx->pid_kd      = kd;
    ctx->pid_out_min = out_min;
    ctx->pid_out_max = out_max;
}

void MotorPosCtrl_Stop(MotorPosCtrl_Ctx *ctx)
{
    if (ctx == NULL) return;
    ctx->active = 0;
    ctx->done   = 0;
    /* 清除所有旁路标志，恢复 MS_Update_Lens_*_Ctrl 正常加减速 */
    pos_ctrl_bypass_A = 0;
    pos_ctrl_bypass_B = 0;
    pos_ctrl_bypass_D = 0;
}

uint8_t MotorPosCtrl_IsRunning(MotorPosCtrl_Ctx *ctx)
{
    if (ctx == NULL) return 0;
    return ctx->active && !ctx->done;
}

uint8_t MotorPosCtrl_IsDone(MotorPosCtrl_Ctx *ctx)
{
    if (ctx == NULL) return 0;
    return ctx->done;
}

/* ================================================================
 *  分段减速策略
 * ================================================================ */
static uint8_t MotorPosCtrl_Staged_Step(MotorPosCtrl_Ctx *ctx, int16_t error)
{
    uint16_t abs_err = (uint16_t)((error > 0) ? error : (-error));
    uint8_t  dir;
    uint8_t  speed_lvl;

    /* 确定方向 */
    if (error > 0)
        dir = ctx->adc_inc_dir;
    else
        dir = (ctx->adc_inc_dir == MS41949_MOTOR_CW) ? MS41949_MOTOR_CCW : MS41949_MOTOR_CW;

    /* 按距离分段选速 */
    if (abs_err > ctx->staged_far_thresh)
        speed_lvl = ctx->staged_speed_far;
    else if (abs_err > ctx->staged_near_thresh)
        speed_lvl = ctx->staged_speed_mid;
    else
        speed_lvl = ctx->staged_speed_near;

    /* 速度档位钳位 1~20 */
    if (speed_lvl < 1U)  speed_lvl = 1U;
    if (speed_lvl > 20U) speed_lvl = 20U;

    /* 自适应步长：远段大步减少启停噪音，近段小步保证精度 */
    uint16_t step;
    if (abs_err > ctx->staged_far_thresh)
        step = 256U;               /* 远段：大步快跑，少启停 */
    else if (abs_err > ctx->staged_near_thresh)
        step = 64U;                /* 中段：中等步长 */
    else
        step = ROUND_TO_8(ctx->staged_step_per_tick);  /* 近段：小步精调 */
    if (step == 0U) step = 8U;

    /* 下发 */
    uint8_t iface = motor_to_iface(ctx->motor);
    // printf("DBG:Staged iface=%u dir=%s speed=%u step=%u abs_err=%u\r\n",
    //        iface, (dir == MS41949_MOTOR_CW) ? "CW" : "CCW",
    //        speed_lvl, step, abs_err);
    MS_Set_Target_Dir(iface, dir);
    MS_Set_Max_Speed(iface, speed_lvl);
    /* 通知 MS_Update_Lens_*_Ctrl 跳过梯形加减速 */
    pos_ctrl_set_bypass(iface);
    MS_Set_Remain_Step(iface, step);

    return 0;
}

/* ================================================================
 *  PID 控制策略
 * ================================================================ */
static uint8_t MotorPosCtrl_PID_Step(MotorPosCtrl_Ctx *ctx, int16_t error)
{
    /* 积分（带限幅抗饱和） */
    ctx->pid_integral += error;
    {
        int32_t clamp = (int32_t)ctx->pid_out_max * 256 / (int32_t)(ctx->pid_ki > 0 ? ctx->pid_ki : 1);
        if (clamp < 0) clamp = -clamp;
        if (ctx->pid_integral >  clamp) ctx->pid_integral =  clamp;
        if (ctx->pid_integral < -clamp) ctx->pid_integral = -clamp;
    }

    /* 微分 */
    int16_t deriv = error - ctx->pid_last_error;
    ctx->pid_last_error = error;

    /* PID 输出 (Q8.8) */
    int32_t out = (int32_t)ctx->pid_kp * error
                + (int32_t)ctx->pid_ki * ctx->pid_integral
                + (int32_t)ctx->pid_kd * deriv;
    out /= 256;

    /* 输出 → 方向 + 速度档位 */
    uint8_t dir;
    uint8_t speed_lvl;
    if (out >= 0)
    {
        dir       = ctx->adc_inc_dir;
        speed_lvl = (uint8_t)out;
    }
    else
    {
        dir       = (ctx->adc_inc_dir == MS41949_MOTOR_CW) ? MS41949_MOTOR_CCW : MS41949_MOTOR_CW;
        speed_lvl = (uint8_t)(-out);
    }

    /* 钳位 */
    if (speed_lvl < ctx->pid_out_min)  speed_lvl = ctx->pid_out_min;
    if (speed_lvl > ctx->pid_out_max)  speed_lvl = ctx->pid_out_max;
    if (speed_lvl > 20U)               speed_lvl = 20U;

    /* 步数：低速时用小步，高速时用大步 */
    uint16_t step;
    if (speed_lvl <= 2U)
        step = 8U;
    else if (speed_lvl <= 5U)
        step = 16U;
    else
        step = 32U;

    /* 下发 */
    uint8_t iface = motor_to_iface(ctx->motor);
    MS_Set_Target_Dir(iface, dir);
    MS_Set_Max_Speed(iface, speed_lvl);
    /* 通知 MS_Update_Lens_*_Ctrl 跳过梯形加减速 */
    pos_ctrl_set_bypass(iface);
    MS_Set_Remain_Step(iface, step);

    return 0;
}

/* ================================================================
 *  周期运行入口
 * ================================================================ */
uint8_t MotorPosCtrl_Run(MotorPosCtrl_Ctx *ctx)
{
    if (ctx == NULL || !ctx->active || ctx->done) return 1;

    /* 等待电机完成上一次步进 */
    {
        volatile uint8_t *pflag = motor_running_flag(ctx->motor);
        if (pflag != NULL && *pflag != 0U) return 0;
    }

    /* 读取当前ADC */
    int16_t cur_adc = Average_AD_value(ctx->adc_ch);
    int16_t error   = (int16_t)ctx->target_adc - cur_adc;

    /* 到达目标 */
    if (error < 0) error = -error;  /* abs */
    if ((uint16_t)error <= ctx->deadband)
    {
        ctx->done = 1;
        // printf("DBG:motor=%u DONE adc=%d target=%u\r\n",
        //        ctx->motor, (int)cur_adc, ctx->target_adc);
        return 1;
    }

    /* 恢复符号 */
    error = (int16_t)ctx->target_adc - cur_adc;

    // printf("DBG:motor=%u cur=%d target=%u err=%d\r\n",
    //        ctx->motor, (int)cur_adc, ctx->target_adc, (int)error);

    if (ctx->mode == POS_CTRL_MODE_PID)
    {
        return MotorPosCtrl_PID_Step(ctx, error);
    }
    else
    {
        return MotorPosCtrl_Staged_Step(ctx, error);
    }
}
