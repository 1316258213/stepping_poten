#ifndef __MOTOR_POS_CTRL_H
#define __MOTOR_POS_CTRL_H

#include "main.h"

/* 位置控制模式 */
#define POS_CTRL_MODE_STAGED  0  /* 分段减速 */
#define POS_CTRL_MODE_PID     1  /* PID控制 */

/* 单电机位置控制上下文 */
typedef struct {
    uint8_t  motor;             /* ZOOM_MOTOR / FOCUS_MOTOR / IRIS_MOTOR */
    uint8_t  adc_ch;            /* FOCUS_AD(0) / ZOOM_AD(1) */
    uint8_t  adc_inc_dir;       /* ADC增大时电机的物理方向 (MS41949_MOTOR_CW=0 / CCW=1) */
    uint16_t target_adc;        /* 目标ADC值 */
    uint16_t deadband;          /* 死区 (ADC counts)，误差小于此值视为到达 */
    uint8_t  mode;              /* POS_CTRL_MODE_STAGED 或 POS_CTRL_MODE_PID */

    /* ---- 分段减速参数 ---- */
    uint16_t staged_far_thresh;    /* 远距离阈值 (ADC counts) */
    uint16_t staged_near_thresh;   /* 近距离阈值 (ADC counts) */
    uint8_t  staged_speed_far;     /* 远距离速度档位 (1~20) */
    uint8_t  staged_speed_mid;     /* 中距离速度档位 (1~20) */
    uint8_t  staged_speed_near;    /* 近距离速度档位 (1~20) */
    uint16_t staged_step_per_tick; /* 每次周期前进步数 (会被 ROUND_TO_8) */

    /* ---- PID 参数 (Q8.8 定点) ---- */
    int16_t  pid_kp;            /* 比例系数 ×256 */
    int16_t  pid_ki;            /* 积分系数 ×256 */
    int16_t  pid_kd;            /* 微分系数 ×256 */
    int32_t  pid_integral;      /* 积分累加 */
    int16_t  pid_last_error;    /* 上次误差 */
    int16_t  pid_out_min;       /* PID输出下限 (映射到最低速度) */
    int16_t  pid_out_max;       /* PID输出上限 (映射到最高速度) */

    /* ---- 运行状态 ---- */
    uint8_t  active;            /* 是否激活 */
    uint8_t  done;              /* 是否已到达目标 */
} MotorPosCtrl_Ctx;

/* 初始化上下文，绑定电机和ADC通道 */
void MotorPosCtrl_Init(MotorPosCtrl_Ctx *ctx, uint8_t motor, uint8_t adc_ch);

/* 设置方向和死区 */
void MotorPosCtrl_SetDir(MotorPosCtrl_Ctx *ctx, uint8_t adc_inc_dir);
void MotorPosCtrl_SetDeadband(MotorPosCtrl_Ctx *ctx, uint16_t deadband);

/* 选择模式 */
void MotorPosCtrl_SetMode(MotorPosCtrl_Ctx *ctx, uint8_t mode);

/* 设置目标ADC值，激活控制 */
void MotorPosCtrl_SetTarget(MotorPosCtrl_Ctx *ctx, uint16_t target_adc);

/* 分段减速参数配置 */
void MotorPosCtrl_SetStagedParams(MotorPosCtrl_Ctx *ctx,
    uint16_t far_thresh, uint16_t near_thresh,
    uint8_t speed_far, uint8_t speed_mid, uint8_t speed_near,
    uint16_t step_per_tick);

/* PID参数配置 */
void MotorPosCtrl_SetPIDParams(MotorPosCtrl_Ctx *ctx,
    int16_t kp, int16_t ki, int16_t kd,
    int16_t out_min, int16_t out_max);

/* 周期调用（在任务循环中调用）。返回: 0=运行中, 1=已到达 */
uint8_t MotorPosCtrl_Run(MotorPosCtrl_Ctx *ctx);

/* 停止控制 */
void MotorPosCtrl_Stop(MotorPosCtrl_Ctx *ctx);

/* 状态查询 */
uint8_t MotorPosCtrl_IsRunning(MotorPosCtrl_Ctx *ctx);
uint8_t MotorPosCtrl_IsDone(MotorPosCtrl_Ctx *ctx);

/* 全局实例（在 lens_ctl.c 中定义） */
extern MotorPosCtrl_Ctx g_focus_pos_ctx;
extern MotorPosCtrl_Ctx g_zoom_pos_ctx;

#endif /* __MOTOR_POS_CTRL_H */
