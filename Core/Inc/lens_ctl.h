#ifndef __LENS_CTRL_H
#define __LENS_CTRL_H

#include "main.h" // Includes stm32f1xx_hal.h
#include <stdbool.h>

#define FOCUS_MOTOR_INTERFACE MS41949_MOTOR_A
#define IRIS_MOTOR_INTERFACE MS41949_MOTOR_B
#define ZOOM_MOTOR_INTERFACE MS41949_MOTOR_D

#define FOCUS_MOVE_MIN_DIR MS41949_MOTOR_CCW
#define FOCUS_MOVE_MAX_DIR MS41949_MOTOR_CW

#define IRIS_MOVE_MIN_DIR MS41949_MOTOR_CW
#define IRIS_MOVE_MAX_DIR MS41949_MOTOR_CCW

#define ZOOM_MOVE_MIN_DIR MS41949_MOTOR_CW
#define ZOOM_MOVE_MAX_DIR MS41949_MOTOR_CCW

#define FOCUS_PI_LOW_DIR FOCUS_MOVE_MIN_DIR
#define FOCUS_PI_HIGH_DIR FOCUS_MOVE_MAX_DIR

#define IRIS_PI_LOW_DIR IRIS_MOVE_MIN_DIR
#define IRIS_PI_HIGH_DIR IRIS_MOVE_MAX_DIR

#define ZOOM_PI_LOW_DIR ZOOM_MOVE_MIN_DIR
#define ZOOM_PI_HIGH_DIR ZOOM_MOVE_MAX_DIR

enum motor_type_e
{
    ZOOM_MOTOR = 1,
    FOCUS_MOTOR,
    IRIS_MOTOR,
    FOCUS_ENCODER
};

enum action_type_e
{
    JOG_MOVE = 1,
    CONTINUE_MOVE = 2,
    POSITION_MOVE = 3,
    PRESET_ACTION = 4,
    SINGLE_ACTION = 5,
    DURABILITY_ACTION = 6,
    CNT_CLEAN_ACTION = 7,
    CNT_GET_ACTION = 8,
    SHUTTER_CTRL = 9
};

typedef struct
{
    uint8_t task_id;
    uint8_t task_state;
} Ctrl_Info_T;

enum durability_action_mode
{
    DURABILITY_STOP = 0,
    DURABILITY_COUNT_MODE,
    DURABILITY_TIME_MODE,
    DURABILITY_CLEAR
};

typedef struct
{
    //uint8_t mode;
    //uint8_t time; // In units of 10k times or hours
    uint8_t speed;
    //uint8_t inter_wait;  // Wait time at PI. Unit: 100ms
    //uint8_t period_wait; // Wait time at other end. Unit: 100ms
    uint32_t cnt;        // Total durability count
} Durability_Action_T;

typedef struct
{
    Ctrl_Info_T ctrl;
    int32_t cur_step;
    //uint16_t min_step;
    //uint16_t max_step;
    uint8_t action_state;
    uint16_t cur_speed;
    uint16_t max_speed;
    uint8_t cur_dir;
    uint8_t target_dir;
    uint16_t remain_step; 
    Durability_Action_T durability;
} Focus_data_t;

typedef struct
{
    Ctrl_Info_T ctrl;
    int16_t cur_step;
    //uint16_t min_step;
    //uint16_t max_step;
    uint8_t action_state;
    uint16_t cur_speed;
    uint16_t max_speed;
    uint8_t cur_dir;
    uint8_t target_dir;
    uint16_t remain_step;
    Durability_Action_T durability;
} IRIS_data_t;

typedef struct
{
    Ctrl_Info_T ctrl;
    int16_t cur_step;
    //uint16_t min_step;
    //uint16_t max_step;
    uint8_t action_state;
    uint16_t cur_speed;
    uint16_t max_speed;
    uint8_t cur_dir;
    uint8_t target_dir;
    uint16_t remain_step;
    Durability_Action_T durability;
} ZOOM_data_t;

enum
{
    LENS_TASK_FREE = 0,
    LENS_TASK_FOCUS_MANUAL_MOVE,
    LENS_TASK_FOCUS_DURABILITY_TEST,
    LENS_TASK_FOCUS_CALIBRATION,
    LENS_TASK_IRIS_MANUAL_MOVE,
    LENS_TASK_IRIS_DURABILITY_TEST,
    LENS_TASK_IRIS_CALIBRATION,
    LENS_TASK_ZOOM_MANUAL_MOVE,
    LENS_TASK_ZOOM_DURABILITY_TEST,
    LENS_TASK_ZOOM_CALIBRATION,
    LENS_TASK_FOCUS_JOG_MOVE,
    LENS_TASK_IRIS_JOG_MOVE,
    LENS_TASK_ZOOM_JOG_MOVE
};

#define DURABILITY_SPEED 4

// Extern globals
extern Focus_data_t gFocus_info;
extern IRIS_data_t gIris_info;
extern ZOOM_data_t gZoom_info;
extern uint8_t focus_start_timer;
extern uint8_t iris_start_timer;
extern uint8_t zoom_start_timer;
extern uint16_t focus_time_cnt;
extern uint16_t iris_time_cnt;
extern uint16_t zoom_time_cnt;

// Function Prototypes
void debug_dump_u16_array(const char *name, const uint16_t *arr, size_t len);

bool Focus_PI_low_block_check(void);
bool Focus_PI_high_block_check(void);
bool Iris_PI_low_block_check(void);
bool Iris_PI_high_block_check(void);
bool Zoom_PI_low_block_check(void);
bool Zoom_PI_high_block_check(void);

void Lens_IrisZoom_Simple_Aging_Run(void);

void Lens_Focus_Calibration_Init(void);
void Lens_Focus_Calibration(void);
void Lens_Iris_Calibration_Init(void);
void Lens_Iris_Calibration(void);
void Lens_Zoom_Calibration_Init(void);
void Lens_Zoom_Calibration(void);

void Lens_Focus_Durability(void);
void Lens_Manual_Focus_move(void);
void Lens_Focus_Durability_Test_End(void);

void Lens_Manual_Iris_move(void);
void Lens_Iris_Durability(void);
void Lens_Iris_Durability_Test_End(void);

void Lens_Manual_Zoom_move(void);
void Lens_Zoom_Durability(void);
void Lens_Zoom_Durability_Test_End(void);

void motor_position_get(void);
void motor_cnt_clean(uint8_t motor);
void Lens_Ctrl_Init(void);
void Lens_Control(void);
void motor_continue_move(uint8_t motor, uint8_t action, uint16_t speed);
void motor_durability_test_init(uint8_t motor, uint8_t action, uint8_t time, uint8_t speed, uint8_t inter_wait, uint8_t period_wait);
void limit_detection(void);

#endif /* __LENS_CTRL_H */
