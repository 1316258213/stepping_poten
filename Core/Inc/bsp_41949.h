#ifndef __BSP_41949_H
#define __BSP_41949_H

#include "main.h"

// Motor ID Definitions
#define MS41949_MOTOR_A 2
#define MS41949_MOTOR_B 3
#define MS41949_MOTOR_D 1

// Motor Direction Definitions
#define MS41949_MOTOR_CW 0
#define MS41949_MOTOR_CCW 1

// LED Status
#define MS41949_LED_OFF 0
#define MS41949_LED_ON 1

// Speed Levels
#define A_MOTOR_MAX_SPEED_LEVEL 21
#define B_MOTOR_MAX_SPEED_LEVEL 21
#define D_MOTOR_MAX_SPEED_LEVEL 21

// Compensate Array Sizes
#define IRIS_COMPENSATE_ARRAY_SIZE 451
#define ZOOM_COMPENSATE_ARRAY_SIZE 451

// Round to nearest multiple of 8
#define ROUND_TO_8(x) ((((int)(x) + 4) / 8) * 8)

// External Variables
extern uint16_t iris_compensate[IRIS_COMPENSATE_ARRAY_SIZE];
extern uint16_t zoom_compensate[ZOOM_COMPENSATE_ARRAY_SIZE];
extern const uint16_t iris_compensate_base[IRIS_COMPENSATE_ARRAY_SIZE];
extern const uint16_t zoom_compensate_base[ZOOM_COMPENSATE_ARRAY_SIZE];
extern uint8_t start_step_Acount;
extern uint8_t start_step_Bcount;
extern uint8_t start_step_Dcount;

/* Per-motor "new VD" flags set by TIM IRQs (A->TIM2, B->TIM3, D->TIM4). */
extern volatile uint8_t new_vd_A_flg;
extern volatile uint8_t new_vd_B_flg;
extern volatile uint8_t new_vd_D_flg;
extern volatile uint8_t motor_A_running_flg;
extern volatile uint8_t motor_B_running_flg;
extern volatile uint8_t motor_D_running_flg;
extern volatile uint16_t A_remain_step;
extern volatile uint16_t B_remain_step;
extern volatile uint16_t D_remain_step;
extern uint8_t pos_ctrl_bypass_A;
extern uint8_t pos_ctrl_bypass_B;
extern uint8_t pos_ctrl_bypass_D;

// Function Prototypes
void MS41949_Init(void);
void MS41949_Run(void);
void MS41949_Run_Linkage(void);
void MS41949_Set(void);

// Low level control
void MS41949_Rest(void);
void MS41949_Int1(void);

// Motor A Control
void MS_Set_A_Register(uint8_t psum, uint32_t speed, uint8_t dir);
void MS_Set_A_Stop(void);
void MS_Set_A_Run_Register(uint8_t psum, uint32_t speed);
void MS_Cal_Motor_A_Stop_Step(uint16_t *stop_step1, uint16_t *stop_step2);
void MS_Update_Lens_A_Ctrl(void);

// Motor B Control
void MS_Set_B_Register(uint8_t psum, uint32_t speed, uint8_t dir);
void MS_Set_B_Stop(void);
void MS_Set_B_Run_Register(uint8_t psum, uint32_t speed);
void MS_Cal_Motor_B_Stop_Step(uint16_t *stop_step1, uint16_t *stop_step2);
void MS_Update_Lens_B_Ctrl(void);

// Motor D Control
void MS_Set_D_Register(uint8_t psum, uint32_t speed, uint8_t dir);
void MS_Set_D_Stop(void);
void MS_Set_D_Run_Register(uint8_t psum, uint32_t speed);
void MS_Cal_Motor_D_Stop_Step(uint16_t *stop_step1, uint16_t *stop_step2);
void MS_Update_Lens_D_Ctrl(void);

// Common Control
void MS_Set_Target_Dir(uint8_t motor, uint8_t dir);
void MS_Set_Max_Speed(uint8_t motor, uint8_t speed_level);
void MS_Set_Remain_Step(uint8_t motor, uint16_t step);
void MS_Jog_Step_Move(uint8_t motor, uint16_t step, uint8_t dir);

// Linkage Control
void Lens_Linkage_Reset(void);
void Lens_Linkage_Move_To(uint16_t target_index);
void Lens_Linkage_Move_To_Focal(float focal);
void Lens_Linkage_Stop(void);
void Lens_Linkage_Action(void);
uint8_t Lens_Linkage_IsActive(void);

// Interrupt Simulators (Called by TIM callback)
void VFA_IRQ(void);
void VFB_IRQ(void);
void VFD_IRQ(void);

#endif /* __BSP_41949_H */
