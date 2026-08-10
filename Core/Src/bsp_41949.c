#include "bsp_41949.h"
#include "bsp_delay.h" // For delay_ms / HAL_Delay
#include "lens_ctl.h"
#include "spi.h"
#include "tim.h"
#include <stdlib.h>
#include <stdio.h>

#define VFA_Low()    HAL_GPIO_WritePin(VF_A_GPIO_Port, VF_A_Pin, GPIO_PIN_RESET)
#define VFA_High()   HAL_GPIO_WritePin(VF_A_GPIO_Port, VF_A_Pin, GPIO_PIN_SET)
#define VFB_Low()   HAL_GPIO_WritePin(VF_B_GPIO_Port, VF_B_Pin, GPIO_PIN_RESET)
#define VFB_High()  HAL_GPIO_WritePin(VF_B_GPIO_Port, VF_B_Pin, GPIO_PIN_SET)
#define VFD_Low()   HAL_GPIO_WritePin(VF_D_GPIO_Port, VF_D_Pin, GPIO_PIN_RESET)
#define VFD_High()  HAL_GPIO_WritePin(VF_D_GPIO_Port, VF_D_Pin, GPIO_PIN_SET)

#define MS41949_Low()    HAL_GPIO_WritePin(MS41949_RS_GPIO_Port, MS41949_RS_Pin, GPIO_PIN_RESET)
#define MS41949_High()   HAL_GPIO_WritePin(MS41949_RS_GPIO_Port, MS41949_RS_Pin, GPIO_PIN_SET)

#define A_PWM 0xffff
#define B_PWM 0xffff
#define D_PWM 0xffff

/* VF pulse width in microseconds.
 * If the motor vibrates / misses steps, try increasing to 5~10us.
 */
#define VF_PULSE_WIDTH_US 2U

static inline void VF_Pulse(GPIO_TypeDef *port, uint16_t pin)
{
    /* Use direct register access for clean edges and minimal jitter. */
    port->BSRR = pin;   /* set high */
    delay_us(VF_PULSE_WIDTH_US);
    port->BRR = pin;    /* set low (STM32F1 has BRR) */
}

#define MOTOR_DIR_BIT 8
#define MOTOR_BREAK_BIT 9
#define MOTOR_ENABLE_BIT 10
#define LED_CONFIG_BIT 11

#define A_MOTOR_PARA_ADDR 0x24
#define A_MOTOR_SPEED_ADDR 0x25

#define B_MOTOR_PARA_ADDR 0x29
#define B_MOTOR_SPEED_ADDR 0x2A

#define D_MOTOR_PARA_ADDR 0x09
#define D_MOTOR_SPEED_ADDR 0x0A
#define D_MOTOR_MAX_STEP 0XFF

//#define __nop() __asm("nop")

uint32_t A_PPS_LIST[A_MOTOR_MAX_SPEED_LEVEL] = {0, 100, 200, 300, 400, 500, 600, 700, 800, 900, 1000, 1100, 1200, 1300, 1400, 1500, 1600, 1700, 1800, 1900, 2000};
uint32_t A_INTCTA[A_MOTOR_MAX_SPEED_LEVEL] = {0xFFFF, 0x0341, 0x01A0, 0x0115, 0x00D0, 0x00A6, 0x008A, 0x0077, 0x0068, 0x005C, 0x0053, 0x004B, 0x0045, 0x0040, 0x003B, 0x0037, 0x0034, 0x0031, 0x002E, 0x002B, 0x0029};
uint8_t A_PSUM[A_MOTOR_MAX_SPEED_LEVEL] = {0x00, 0x08, 0x10, 0x18, 0x20, 0x28, 0x30, 0x38, 0x40, 0x48, 0x50, 0x58, 0x60, 0x68, 0x70, 0x78, 0x80, 0x88, 0x90, 0x98, 0xA0};

uint32_t B_PPS_LIST[B_MOTOR_MAX_SPEED_LEVEL] = {0, 100, 200, 300, 400, 500, 600, 700, 800, 900, 1000, 1100, 1200, 1300, 1400, 1500, 1600, 1700, 1800, 1900, 2000};
uint32_t B_INTCTB[B_MOTOR_MAX_SPEED_LEVEL] = {0xFFFF, 0x0341, 0x01A0, 0x0115, 0x00D0, 0x00A6, 0x008A, 0x0077, 0x0068, 0x005C, 0x0053, 0x004B, 0x0045, 0x0040, 0x003B, 0x0037, 0x0034, 0x0031, 0x002E, 0x002B, 0x0029};
uint8_t B_PSUM[B_MOTOR_MAX_SPEED_LEVEL] = {0x00, 0x08, 0x10, 0x18, 0x20, 0x28, 0x30, 0x38, 0x40, 0x48, 0x50, 0x58, 0x60, 0x68, 0x70, 0x78, 0x80, 0x88, 0x90, 0x98, 0xA0};

uint32_t D_PPS_LIST[D_MOTOR_MAX_SPEED_LEVEL] = {0, 100, 200, 300, 400, 500, 600, 700, 800, 900, 1000, 1100, 1200, 1300, 1400, 1500, 1600, 1700, 1800, 1900, 2000};
uint32_t D_INTCTD[D_MOTOR_MAX_SPEED_LEVEL] = {0xFFFF, 0x0341, 0x01A0, 0x0115, 0x00D0, 0x00A6, 0x008A, 0x0077, 0x0068, 0x005C, 0x0053, 0x004B, 0x0045, 0x0040, 0x003B, 0x0037, 0x0034, 0x0031, 0x002E, 0x002B, 0x0029};
uint8_t D_PSUM[D_MOTOR_MAX_SPEED_LEVEL] = {0x00, 0x08, 0x10, 0x18, 0x20, 0x28, 0x30, 0x38, 0x40, 0x48, 0x50, 0x58, 0x60, 0x68, 0x70, 0x78, 0x80, 0x88, 0x90, 0x98, 0xA0};

const uint16_t iris_compensate_base[IRIS_COMPENSATE_ARRAY_SIZE] = {
    4385,  4460,  4535,  4611,  4687,  4764,  4841,  4918,  4996,  5075,  5154,  5234,  5314,  5396,  5478,  5560,
    5644,  5728,  5814,  5899,  5986,  6073,  6160,  6247,  6334,  6421,  6507,  6592,  6675,  6758,  6838,  6916,
    6992,  7065,  7136,  7204,  7270,  7333,  7393,  7451,  7507,  7561,  7614,  7665,  7715,  7764,  7812,  7860,
    7908,  7955,  8003,  8050,  8098,  8146,  8194,  8242,  8291,  8339,  8387,  8436,  8484,  8531,  8579,  8626,
    8673,  8719,  8764,  8809,  8854,  8898,  8941,  8984,  9026,  9067,  9108,  9148,  9187,  9226,  9264,  9302,
    9339,  9375,  9411,  9446,  9481,  9516,  9549,  9583,  9615,  9648,  9680,  9711,  9742,  9773,  9803,  9833,
    9863,  9892,  9921,  9949,  9978,  10006, 10033, 10061, 10088, 10115, 10142, 10168, 10194, 10221, 10246, 10272,
    10298, 10323, 10349, 10374, 10399, 10424, 10449, 10473, 10498, 10523, 10547, 10572, 10596, 10620, 10644, 10668,
    10692, 10716, 10740, 10764, 10788, 10812, 10835, 10859, 10882, 10906, 10929, 10953, 10976, 10999, 11022, 11045,
    11068, 11091, 11114, 11137, 11160, 11182, 11205, 11227, 11250, 11272, 11294, 11316, 11338, 11360, 11381, 11403,
    11424, 11445, 11466, 11487, 11508, 11529, 11549, 11570, 11590, 11610, 11630, 11649, 11669, 11688, 11707, 11726,
    11745, 11764, 11782, 11800, 11819, 11836, 11854, 11872, 11889, 11906, 11923, 11939, 11956, 11972, 11988, 12004,
    12020, 12036, 12051, 12066, 12081, 12096, 12111, 12125, 12139, 12154, 12168, 12181, 12195, 12208, 12222, 12235,
    12248, 12261, 12273, 12286, 12299, 12311, 12323, 12335, 12347, 12359, 12371, 12382, 12394, 12405, 12417, 12428,
    12439, 12450, 12461, 12472, 12483, 12494, 12505, 12515, 12526, 12537, 12547, 12558, 12568, 12579, 12589, 12599,
    12610, 12620, 12630, 12641, 12651, 12661, 12671, 12682, 12692, 12702, 12712, 12723, 12733, 12743, 12753, 12763,
    12774, 12784, 12794, 12804, 12815, 12825, 12835, 12845, 12856, 12866, 12876, 12886, 12897, 12907, 12917, 12928,
    12938, 12948, 12959, 12969, 12979, 12989, 13000, 13010, 13020, 13030, 13041, 13051, 13061, 13071, 13081, 13091,
    13102, 13112, 13122, 13132, 13142, 13152, 13162, 13171, 13181, 13191, 13201, 13210, 13220, 13230, 13239, 13249,
    13258, 13268, 13277, 13286, 13296, 13305, 13314, 13323, 13332, 13341, 13350, 13359, 13367, 13376, 13385, 13393,
    13402, 13410, 13418, 13427, 13435, 13443, 13451, 13459, 13467, 13475, 13483, 13491, 13498, 13506, 13514, 13521,
    13529, 13536, 13544, 13551, 13558, 13566, 13573, 13580, 13587, 13594, 13601, 13608, 13615, 13622, 13629, 13636,
    13643, 13650, 13656, 13663, 13670, 13677, 13683, 13690, 13697, 13704, 13710, 13717, 13724, 13730, 13737, 13744,
    13751, 13757, 13764, 13771, 13778, 13784, 13791, 13798, 13805, 13812, 13818, 13825, 13832, 13839, 13846, 13853,
    13860, 13867, 13874, 13881, 13888, 13895, 13902, 13909, 13916, 13924, 13931, 13938, 13945, 13952, 13959, 13967,
    13974, 13981, 13988, 13995, 14002, 14009, 14017, 14024, 14031, 14038, 14045, 14052, 14059, 14066, 14072, 14079,
    14086, 14093, 14099, 14106, 14112, 14118, 14124, 14131, 14137, 14142, 14148, 14154, 14159, 14165, 14170, 14175,
    14180, 14184, 14189, 14193, 14197, 14201, 14205, 14208, 14212, 14215, 14217, 14220, 14222, 14224, 14226, 14227,
    14228, 14229, 14230};

const uint16_t zoom_compensate_base[ZOOM_COMPENSATE_ARRAY_SIZE] = {
    1492,  1517,  1543,  1569,  1596,  1623,  1651,  1679,  1708,  1737,  1767,  1797,  1828,  1860,  1892,  1925,
    1959,  1993,  2028,  2064,  2101,  2138,  2175,  2213,  2251,  2290,  2328,  2367,  2405,  2443,  2481,  2518,
    2554,  2589,  2623,  2656,  2689,  2720,  2750,  2779,  2807,  2835,  2862,  2888,  2914,  2939,  2965,  2990,
    3015,  3041,  3066,  3092,  3118,  3145,  3171,  3198,  3226,  3253,  3281,  3308,  3336,  3364,  3392,  3421,
    3449,  3477,  3505,  3533,  3561,  3588,  3616,  3644,  3671,  3698,  3725,  3752,  3779,  3806,  3832,  3859,
    3885,  3911,  3937,  3963,  3988,  4014,  4039,  4065,  4090,  4115,  4140,  4164,  4189,  4214,  4238,  4263,
    4287,  4312,  4336,  4360,  4384,  4408,  4432,  4456,  4480,  4504,  4528,  4551,  4575,  4599,  4623,  4647,
    4670,  4694,  4718,  4741,  4765,  4788,  4812,  4835,  4859,  4882,  4906,  4929,  4952,  4976,  4999,  5022,
    5045,  5067,  5090,  5113,  5135,  5157,  5179,  5201,  5223,  5244,  5265,  5286,  5307,  5328,  5348,  5368,
    5388,  5407,  5426,  5445,  5464,  5482,  5501,  5518,  5536,  5554,  5571,  5588,  5605,  5621,  5638,  5654,
    5671,  5687,  5703,  5719,  5736,  5752,  5768,  5784,  5800,  5817,  5833,  5850,  5866,  5883,  5900,  5918,
    5935,  5952,  5970,  5988,  6006,  6024,  6043,  6061,  6080,  6099,  6118,  6138,  6157,  6177,  6196,  6216,
    6236,  6256,  6276,  6297,  6317,  6337,  6358,  6378,  6398,  6419,  6439,  6459,  6480,  6500,  6520,  6541,
    6561,  6581,  6601,  6621,  6641,  6661,  6681,  6700,  6720,  6740,  6759,  6778,  6798,  6817,  6836,  6855,
    6874,  6893,  6912,  6931,  6949,  6968,  6987,  7005,  7023,  7042,  7060,  7078,  7097,  7115,  7133,  7151,
    7169,  7187,  7205,  7223,  7241,  7259,  7277,  7294,  7312,  7330,  7348,  7366,  7383,  7401,  7419,  7437,
    7454,  7472,  7490,  7508,  7525,  7543,  7561,  7578,  7596,  7614,  7632,  7649,  7667,  7684,  7702,  7720,
    7737,  7755,  7772,  7790,  7808,  7825,  7843,  7860,  7878,  7895,  7912,  7930,  7947,  7964,  7982,  7999,
    8016,  8033,  8050,  8068,  8085,  8102,  8119,  8135,  8152,  8169,  8186,  8203,  8219,  8236,  8252,  8269,
    8285,  8301,  8318,  8334,  8350,  8366,  8382,  8398,  8414,  8430,  8445,  8461,  8476,  8492,  8507,  8523,
    8538,  8553,  8568,  8583,  8598,  8613,  8628,  8642,  8657,  8671,  8686,  8700,  8715,  8729,  8743,  8757,
    8771,  8785,  8799,  8813,  8827,  8841,  8855,  8868,  8882,  8896,  8909,  8923,  8937,  8950,  8964,  8977,
    8991,  9004,  9018,  9031,  9045,  9058,  9072,  9085,  9099,  9112,  9126,  9140,  9153,  9167,  9181,  9195,
    9209,  9223,  9237,  9251,  9265,  9279,  9293,  9308,  9322,  9337,  9352,  9366,  9381,  9396,  9411,  9426,
    9441,  9457,  9472,  9488,  9503,  9519,  9535,  9551,  9567,  9583,  9599,  9615,  9631,  9648,  9664,  9681,
    9697,  9714,  9730,  9747,  9764,  9781,  9798,  9814,  9831,  9848,  9865,  9882,  9898,  9915,  9931,  9948,
    9964,  9981,  9997,  10013, 10029, 10044, 10060, 10075, 10090, 10105, 10119, 10134, 10148, 10161, 10174, 10187,
    10200, 10212, 10223, 10235, 10245, 10255, 10265, 10274, 10283, 10290, 10298, 10304, 10310, 10315, 10320, 10323,
    10326, 10328, 10330};

uint16_t iris_compensate[IRIS_COMPENSATE_ARRAY_SIZE];
uint16_t zoom_compensate[ZOOM_COMPENSATE_ARRAY_SIZE];

float focal_length[451] = {
    15,    15.2,  15.4,  15.6,  15.8,  16,    16.2,  16.4,  16.6,  16.8,  17,   17.2,  17.4,  17.6,  17.8,  18,   18.2,
    18.4,  18.6,  18.8,  19,    19.2,  19.4,  19.6,  19.8,  20,    20.2,  20.4, 20.6,  20.8,  21,    21.2,  21.4, 21.6,
    21.8,  22,    22.2,  22.4,  22.6,  22.8,  23,    23.2,  23.4,  23.6,  23.8, 24,    24.2,  24.4,  24.6,  24.8, 25,
    25.2,  25.4,  25.6,  25.8,  26,    26.2,  26.4,  26.6,  26.8,  27,    27.2, 27.4,  27.6,  27.8,  28,    28.2, 28.4,
    28.6,  28.8,  29,    29.2,  29.4,  29.6,  29.8,  30,    30.2,  30.4,  30.6, 30.8,  31,    31.2,  31.4,  31.6, 31.8,
    32,    32.2,  32.4,  32.6,  32.8,  33,    33.2,  33.4,  33.6,  33.8,  34,   34.2,  34.4,  34.6,  34.8,  35,   35.2,
    35.4,  35.6,  35.8,  36,    36.2,  36.4,  36.6,  36.8,  37,    37.2,  37.4, 37.6,  37.8,  38,    38.2,  38.4, 38.6,
    38.8,  39,    39.2,  39.4,  39.6,  39.8,  40,    40.2,  40.4,  40.6,  40.8, 41,    41.2,  41.4,  41.6,  41.8, 42,
    42.2,  42.4,  42.6,  42.8,  43,    43.2,  43.4,  43.6,  43.8,  44,    44.2, 44.4,  44.6,  44.8,  45,    45.2, 45.4,
    45.6,  45.8,  46,    46.2,  46.4,  46.6,  46.8,  47,    47.2,  47.4,  47.6, 47.8,  48,    48.2,  48.4,  48.6, 48.8,
    49,    49.2,  49.4,  49.6,  49.8,  50,    50.2,  50.4,  50.6,  50.8,  51,   51.2,  51.4,  51.6,  51.8,  52,   52.2,
    52.4,  52.6,  52.8,  53,    53.2,  53.4,  53.6,  53.8,  54,    54.2,  54.4, 54.6,  54.8,  55,    55.2,  55.4, 55.6,
    55.8,  56,    56.2,  56.4,  56.6,  56.8,  57,    57.2,  57.4,  57.6,  57.8, 58,    58.2,  58.4,  58.6,  58.8, 59,
    59.2,  59.4,  59.6,  59.8,  60,    60.2,  60.4,  60.6,  60.8,  61,    61.2, 61.4,  61.6,  61.8,  62,    62.2, 62.4,
    62.6,  62.8,  63,    63.2,  63.4,  63.6,  63.8,  64,    64.2,  64.4,  64.6, 64.8,  65,    65.2,  65.4,  65.6, 65.8,
    66,    66.2,  66.4,  66.6,  66.8,  67,    67.2,  67.4,  67.6,  67.8,  68,   68.2,  68.4,  68.6,  68.8,  69,   69.2,
    69.4,  69.6,  69.8,  70,    70.2,  70.4,  70.6,  70.8,  71,    71.2,  71.4, 71.6,  71.8,  72,    72.2,  72.4, 72.6,
    72.8,  73,    73.2,  73.4,  73.6,  73.8,  74,    74.2,  74.4,  74.6,  74.8, 75,    75.2,  75.4,  75.6,  75.8, 76,
    76.2,  76.4,  76.6,  76.8,  77,    77.2,  77.4,  77.6,  77.8,  78,    78.2, 78.4,  78.6,  78.8,  79,    79.2, 79.4,
    79.6,  79.8,  80,    80.2,  80.4,  80.6,  80.8,  81,    81.2,  81.4,  81.6, 81.8,  82,    82.2,  82.4,  82.6, 82.8,
    83,    83.2,  83.4,  83.6,  83.8,  84,    84.2,  84.4,  84.6,  84.8,  85,   85.2,  85.4,  85.6,  85.8,  86,   86.2,
    86.4,  86.6,  86.8,  87,    87.2,  87.4,  87.6,  87.8,  88,    88.2,  88.4, 88.6,  88.8,  89,    89.2,  89.4, 89.6,
    89.8,  90,    90.2,  90.4,  90.6,  90.8,  91,    91.2,  91.4,  91.6,  91.8, 92,    92.2,  92.4,  92.6,  92.8, 93,
    93.2,  93.4,  93.6,  93.8,  94,    94.2,  94.4,  94.6,  94.8,  95,    95.2, 95.4,  95.6,  95.8,  96,    96.2, 96.4,
    96.6,  96.8,  97,    97.2,  97.4,  97.6,  97.8,  98,    98.2,  98.4,  98.6, 98.8,  99,    99.2,  99.4,  99.6, 99.8,
    100,   100.2, 100.4, 100.6, 100.8, 101,   101.2, 101.4, 101.6, 101.8, 102,  102.2, 102.4, 102.6, 102.8, 103,  103.2,
    103.4, 103.6, 103.8, 104,   104.2, 104.4, 104.6, 104.8, 105};

uint8_t linkage_action_state = 0; // 0: stop, 1: running
uint16_t linkage_cur_index = 0;
uint16_t linkage_target_index = 0;
int8_t linkage_direction = 0; // 0: stop, 1: forward, -1: backward

/* Continuous linkage test mode:
 * Move by short index segments and assign per-axis speed by step ratio,
 * so both motors tend to reach each segment end at the same time.
 */
#define LINKAGE_CONTINUOUS_MODE 0U
#define LINKAGE_SEGMENT_SPAN 6U
#define LINKAGE_SPEED_MIN 1U
#define LINKAGE_SPEED_MAX 8U

#define LINKAGE_SPEED_METHOD_RATIO 0U
#define LINKAGE_SPEED_METHOD_PULSE_MATCH 1U

/* Linkage-only constant speed mode: no accel/decel inside each segment. */
volatile uint8_t linkage_const_speed_mode = 0;
uint8_t linkage_const_speed_B = 1;
uint8_t linkage_const_speed_D = 1;
volatile uint8_t linkage_speed_method = LINKAGE_SPEED_METHOD_RATIO;

uint32_t addr24_value, addr25_value, addr29_value, addr2A_value, addr09_value, addr0A_value;
uint8_t speed_level_A, speed_level_B, speed_level_D;
/* 位置控制旁路标志：置1时 MS_Update_Lens_*_Ctrl 跳过加减速，直接用 max_speed */
uint8_t pos_ctrl_bypass_A, pos_ctrl_bypass_B, pos_ctrl_bypass_D;
volatile uint16_t A_remain_step, B_remain_step, D_remain_step;
uint8_t last_A_psum, last_B_psum, last_D_psum;
volatile uint8_t new_vd_A_flg, new_vd_B_flg, new_vd_D_flg;
volatile uint8_t motor_A_running_flg, motor_B_running_flg, motor_D_running_flg;
uint8_t start_step_Acount, start_step_Bcount, start_step_Dcount;
uint8_t motor_A_target_dir, motor_B_target_dir, motor_D_target_dir;
static volatile uint8_t linkage_reset_pwm_lock = 0;

/* Jog step speed save/restore: saved when jog starts, restored when motor fully stops. */
static uint8_t jog_saved_speed_A = 0;
static uint8_t jog_saved_speed_B = 0;
static uint8_t jog_saved_speed_D = 0;

void VF_A(void)
{
    VF_Pulse(VF_A_GPIO_Port, VF_A_Pin);
}

void VF_B(void)
{
    VF_Pulse(VF_B_GPIO_Port, VF_B_Pin);
}

void VF_D(void)
{
    VF_Pulse(VF_D_GPIO_Port, VF_D_Pin);
}

void VFA_IRQ(void)
{
    uint8_t cur_dir = (addr24_value & (1 << MOTOR_DIR_BIT)) >> MOTOR_DIR_BIT; // 电机方向0/1
    new_vd_A_flg = 1;
    VF_A();
    if (start_step_Acount)
    {
        if (motor_A_target_dir == 0)
        {
            gFocus_info.cur_step += A_PSUM[speed_level_A];
        }
        else
        {
            gFocus_info.cur_step -= A_PSUM[speed_level_A];
        }
        if (motor_A_target_dir == cur_dir)
        {
            if (A_remain_step <= A_PSUM[speed_level_A]) // 减速到最后时
            {
                A_remain_step = 0;
                //printf("DBG:MS_TIMER_IRQ A_remain_step zero!\n");
            }
            else
            {
                A_remain_step -= A_PSUM[speed_level_A]; // 加速时
                // printf("DBG:MS_TIMER_IRQ A_remain_step %d\n", A_remain_step);
            }
        }
        else
        {
            A_remain_step += A_PSUM[speed_level_A];
            // printf("DBG:MS_TIMER_IRQ A_remain_step increase %d\n", A_remain_step);
        }
    }
}

void VFB_IRQ(void)
{
    uint8_t cur_dir = (addr29_value & (1 << MOTOR_DIR_BIT)) >> MOTOR_DIR_BIT; // 电机方向0/1
    new_vd_B_flg = 1;
    VF_B();
    if (start_step_Bcount)
    {
        if (motor_B_target_dir == 0)
        {
            gIris_info.cur_step += B_PSUM[speed_level_B];
            // printf("DBG:Iris cur_step=%d,speed_level_b = %d\n", gIris_info.cur_step, speed_level_B);
        }
        else
        {
            gIris_info.cur_step -= B_PSUM[speed_level_B];
            // printf("DBG:Iris cur_step=%d,speed_level_b = %d\n", gIris_info.cur_step,speed_level_B);
        }
        if (motor_B_target_dir == cur_dir)
        {
            if (B_remain_step <= B_PSUM[speed_level_B]) // 减速到最后时
            {
                B_remain_step = 0;
                //printf("DBG:MS_TIMER_IRQ B_remain_step zero!\n");
            }
            else
            {
                B_remain_step -= B_PSUM[speed_level_B]; // 加速时
            }
        }
        else
        {
            B_remain_step += B_PSUM[speed_level_B];
        }
        //printf("DBG:VFB_IRQ called\r\n");
    }
}

void VFD_IRQ(void)
{
    uint8_t cur_dir = (addr09_value & (1 << MOTOR_DIR_BIT)) >> MOTOR_DIR_BIT; // 电机方向0/1
    new_vd_D_flg = 1;
    VF_D();
    if (start_step_Dcount)
    {
        if (motor_D_target_dir == 0)
        {
            gZoom_info.cur_step += D_PSUM[speed_level_D];
        }
        else
        {
            gZoom_info.cur_step -= D_PSUM[speed_level_D];
        }
        if (motor_D_target_dir == cur_dir)
        {
            if (D_remain_step <= D_PSUM[speed_level_D]) // 减速到最后时
            {
                D_remain_step = 0;
                //printf("DBG:MS_TIMER_IRQ D_remain_step zero!\n");
            }
            else
            {
                D_remain_step -= D_PSUM[speed_level_D]; // 加速时
            }
        }
        else
        {
            D_remain_step += D_PSUM[speed_level_D];
        }
    }
}

void MS41949_Rest(void)
{
    /* NOTE: Previous NOP-based delays were << 1us at 72MHz and may violate
     * MS41949 reset timing requirements. Use ms-level delays for reliability.
     */
    MS41949_High();
    HAL_Delay(1);
    MS41949_Low();
    HAL_Delay(5);
    MS41949_High();
    //HAL_Delay(5);
}

void MS41949_Int1(void)
{
    Spi_Write(0x20, 0x3c0a);    // PWMMODE=28,PWMRES=1,35KHZ,DT1AB=a,3ms
    //Spi_Write(0x20, 0x390a);    // PWMMODE=25,PWMRES=1,40KHZ
    //Spi_Write(0x20, 0x310a);    // PWMMODE=17,PWMRES=1,60KHZ
    //Spi_Write(0x22, 0x0003); // 设置A通道DT2延时设定为0x0002=>0.6ms
    Spi_Write(0x23, A_PWM); // PPWAα=占空比×(PWMMODEAB×8),1×17×8=136=0x88
    Spi_Write(0x24, addr24_value);
    Spi_Write(0x25, addr25_value);

    //Spi_Write(0x27, 0x0003);       // 设置B通道DT1延时设为0.9ms
    Spi_Write(0x28, B_PWM);       // 设置B通道最大占空比为 90%  
    Spi_Write(0x29, addr29_value); // 设置B通道256细分
    Spi_Write(0x2a, addr2A_value); // 设置B通道每一步的步进周期

    //Spi_Write(0x07, 0x0003);       // 设置D通道DT1延时设为0.9ms
    Spi_Write(0x08, D_PWM);       // 设置D
    Spi_Write(0x09, addr09_value); // 设置D通道256细分
    Spi_Write(0x0A, addr0A_value); // 设置D通道

    VFA_IRQ();
    VFB_IRQ();
    VFD_IRQ();
    HAL_Delay(100);

    MS_Set_A_Stop();
    MS_Set_B_Stop();
    MS_Set_D_Stop();
    VFA_IRQ();
    VFB_IRQ();
    VFD_IRQ();
    //ms_param_install_flag = 1;

#if 0
    /* Optional: verify SPI writes by reading back key registers */
    {
        uint16_t v = 0;
        Spi_Read(0x22, &v);
        printf("MS41949 R22=0x%04X (expect 0x0002)\r\n", (unsigned)v);
        Spi_Read(0x23, &v);
        printf("MS41949 R23=0x%04X (expect 0xF0F0)\r\n", (unsigned)v);
        Spi_Read(0x24, &v);
        printf("MS41949 R24=0x%04X (expect 0x%04X)\r\n", (unsigned)v, (unsigned)addr24_value);
        Spi_Read(0x25, &v);
        printf("MS41949 R25=0x%04X (expect 0x%04X)\r\n", (unsigned)v, (unsigned)addr25_value);
        Spi_Read(0x27, &v);
        printf("MS41949 R27=0x%04X (expect 0x0002)\r\n", (unsigned)v);
        Spi_Read(0x28, &v);
        printf("MS41949 R28=0x%04X (expect 0xF0F0)\r\n", (unsigned)v);
        Spi_Read(0x29, &v);
        printf("MS41949 R29=0x%04X (expect 0x%04X)\r\n", (unsigned)v, (unsigned)addr29_value);
        Spi_Read(0x2A, &v);
        printf("MS41949 R2A=0x%04X (expect 0x%04X)\r\n", (unsigned)v, (unsigned)addr2A_value);
        Spi_Read(0x07, &v);
        printf("MS41949 R07=0x%04X (expect 0x0202)\r\n", (unsigned)v);
        Spi_Read(0x08, &v);
        printf("MS41949 R08=0x%04X (expect 0xF0F0)\r\n", (unsigned)v);
        Spi_Read(0x09, &v);
        printf("MS41949 R09=0x%04X (expect 0x%04X)\r\n", (unsigned)v, (unsigned)addr09_value);
        Spi_Read(0x0A, &v);
        printf("MS41949 R0A=0x%04X (expect 0x%04X)\r\n", (unsigned)v, (unsigned)addr0A_value);
        Spi_Read(0x20, &v);
        printf("MS41949 R20=0x%04X (expect 0x9503)\r\n", (unsigned)v);
    }
#endif
}

void MS41949_Init(void)
{
    MS41949_Rest(); // 复位MS41949
    speed_level_A = 0;
    speed_level_B = 0;
    speed_level_D = 0;
    last_A_psum = 0;
    last_B_psum = 0;
    last_D_psum = 0;
    // 0400->256分频，电机A enable，LEDB off，不刹车，cw，psum=0
    addr24_value = 0x400; 
    addr25_value = A_INTCTA[0];
    
    // (0400->256分频，3400->64分频)电机B enable，LEDA off，不刹车，cw，psum=0
    addr29_value = 0x400; 
    addr2A_value = B_INTCTB[0];
    
    // 0400->256分频，电机D enable，LEDB off，不刹车，cw，psum=0
    addr09_value = 0x400; 
    addr0A_value = D_INTCTD[0];
    MS41949_Int1(); // 初始化MS41949的寄存器

    new_vd_A_flg = 0;
    new_vd_B_flg = 0;
    new_vd_D_flg = 0;
    
    A_remain_step = 0;
    B_remain_step = 0;
    D_remain_step = 0;
    motor_A_running_flg = 0;
    motor_B_running_flg = 0;
    motor_D_running_flg = 0;
}

void MS_Set_Target_Dir(uint8_t motor, uint8_t dir)
{
    if (dir != 0 && dir != 1) return;

    if (motor != MS41949_MOTOR_A && motor != MS41949_MOTOR_B && motor != MS41949_MOTOR_D) return;

    if (motor == MS41949_MOTOR_A)
        motor_A_target_dir = dir;
    else if (motor == MS41949_MOTOR_B)
        motor_B_target_dir = dir;
    else
        motor_D_target_dir = dir;
}

void MS_Set_Max_Speed(uint8_t motor, uint8_t speed_level)
{
    if (motor != MS41949_MOTOR_A && motor != MS41949_MOTOR_B && motor != MS41949_MOTOR_D) return;

    if (motor == MS41949_MOTOR_A)
    {
        if (speed_level > A_MOTOR_MAX_SPEED_LEVEL - 1)
            gFocus_info.max_speed = A_MOTOR_MAX_SPEED_LEVEL - 1;
        else
            gFocus_info.max_speed = speed_level;
    }
    else if (motor == MS41949_MOTOR_B)
    {
        if (speed_level > B_MOTOR_MAX_SPEED_LEVEL - 1)
            gIris_info.max_speed = B_MOTOR_MAX_SPEED_LEVEL - 1;
        else
            gIris_info.max_speed = speed_level;
    }
    else
    {
        if (speed_level > D_MOTOR_MAX_SPEED_LEVEL - 1)
            gZoom_info.max_speed = D_MOTOR_MAX_SPEED_LEVEL - 1;
        else
            gZoom_info.max_speed = speed_level;
    }
}

void MS_Set_Remain_Step(uint8_t motor, uint16_t step)
{
    if (motor != MS41949_MOTOR_A && motor != MS41949_MOTOR_B && motor != MS41949_MOTOR_D) return;

    if (motor == MS41949_MOTOR_A)
    {
        A_remain_step = step;
        motor_A_running_flg = 1;
        HAL_TIM_Base_Start_IT(&htim2);
    }
    else if (motor == MS41949_MOTOR_B)
    {
        B_remain_step = step;
        motor_B_running_flg = 1;
        HAL_TIM_Base_Start_IT(&htim3);
    }
    else
    {
        D_remain_step = step;
        motor_D_running_flg = 1;
        HAL_TIM_Base_Start_IT(&htim4);
    }
}

void MS41949_Run(void)
{
    /* Update only motors whose TIM IRQ fired since last run. */
    if (new_vd_A_flg)
    {
        if (motor_A_running_flg)
        {
            MS_Update_Lens_A_Ctrl();
        }
        new_vd_A_flg = 0;
    }
    if (new_vd_B_flg)
    {
        if (motor_B_running_flg)
        {
            MS_Update_Lens_B_Ctrl();
        }
        new_vd_B_flg = 0;
    }
    if (new_vd_D_flg)
    {
        if (motor_D_running_flg)
        {
            MS_Update_Lens_D_Ctrl();
        }
        new_vd_D_flg = 0;
    }
}

uint8_t Lens_Linkage_IsActive(void)
{
    return (uint8_t)(linkage_action_state || linkage_const_speed_mode);
}

void MS41949_Run_Linkage(void)
{
    /* Linkage mode forbids A-axis control. If A is still running, force stop. */
    if (new_vd_A_flg)
    {
        if (motor_A_running_flg)
        {
            MS_Set_A_Stop();
            start_step_Acount = 0;
        }
        new_vd_A_flg = 0;
    }

    /* Linkage path for B axis: register-only update, no accel/decel decision. */
    if (new_vd_B_flg)
    {
        if (motor_B_running_flg)
        {
            if (B_remain_step == 0)
            {
                MS_Set_B_Stop();
                start_step_Bcount = 0;
            }
            else
            {
                uint8_t speed = linkage_const_speed_mode ? linkage_const_speed_B : gIris_info.max_speed;
                if (speed < 1U)
                    speed = 1U;
                if (speed > (B_MOTOR_MAX_SPEED_LEVEL - 1U))
                    speed = (B_MOTOR_MAX_SPEED_LEVEL - 1U);

                speed_level_B = speed;
                if (motor_B_target_dir == MS41949_MOTOR_CW)
                    addr29_value &= ~(1 << MOTOR_DIR_BIT);
                else
                    addr29_value |= (1 << MOTOR_DIR_BIT);

                MS_Set_B_Run_Register(B_PSUM[speed_level_B], B_INTCTB[speed_level_B]);
                start_step_Bcount = 1;
            }
        }
        new_vd_B_flg = 0;
    }

    /* Linkage path for D axis: register-only update, no accel/decel decision. */
    if (new_vd_D_flg)
    {
        if (motor_D_running_flg)
        {
            if (D_remain_step == 0)
            {
                MS_Set_D_Stop();
                start_step_Dcount = 0;
            }
            else
            {
                uint8_t speed = linkage_const_speed_mode ? linkage_const_speed_D : gZoom_info.max_speed;
                if (speed < 1U)
                    speed = 1U;
                if (speed > (D_MOTOR_MAX_SPEED_LEVEL - 1U))
                    speed = (D_MOTOR_MAX_SPEED_LEVEL - 1U);

                speed_level_D = speed;
                if (motor_D_target_dir == MS41949_MOTOR_CW)
                    addr09_value &= ~(1 << MOTOR_DIR_BIT);
                else
                    addr09_value |= (1 << MOTOR_DIR_BIT);

                MS_Set_D_Run_Register(D_PSUM[speed_level_D], D_INTCTD[speed_level_D]);
                start_step_Dcount = 1;
            }
        }
        new_vd_D_flg = 0;
    }
}
#if 1
void MS41949_Set(void)
{
    if (new_vd_A_flg)
    {
        if (motor_A_running_flg)
            MS_Set_A_Register(A_PSUM[gFocus_info.max_speed], A_INTCTA[gFocus_info.max_speed],
                              motor_A_target_dir);
        new_vd_A_flg = 0;
    }
    if (new_vd_B_flg)
    {
        if (motor_B_running_flg)
            MS_Set_B_Register(B_PSUM[gIris_info.max_speed], B_INTCTB[gIris_info.max_speed],
                              motor_B_target_dir);
        new_vd_B_flg = 0;
    }
    if (new_vd_D_flg)
    {
        if (motor_D_running_flg)
            MS_Set_D_Register(D_PSUM[gZoom_info.max_speed], D_INTCTD[gZoom_info.max_speed],
                              motor_D_target_dir);
        new_vd_D_flg = 0;
    }
}
#endif
/* Motor A Control */

void MS_Set_A_Run_Register(uint8_t psum, uint32_t speed)
{
    last_A_psum = psum;
    addr24_value &= 0xFF00;
    addr24_value += psum;
    
    addr24_value &= ~(1 << MOTOR_BREAK_BIT);
    addr24_value |= (1 << MOTOR_ENABLE_BIT);
    addr25_value = speed;
    
    Spi_Write(0x23, A_PWM);
    Spi_Write(A_MOTOR_PARA_ADDR, addr24_value);
    Spi_Write(A_MOTOR_SPEED_ADDR, addr25_value);
}
#if 1
void MS_Set_A_Register(uint8_t psum, uint32_t speed, uint8_t dir)
{
    speed_level_A = DURABILITY_SPEED;
    last_A_psum = psum;
    addr24_value &= 0xFF00;
    addr24_value += psum;
    
    addr24_value &= ~(1 << MOTOR_BREAK_BIT);
    if (dir == MS41949_MOTOR_CW)
    {
        addr24_value &= ~(1 << MOTOR_DIR_BIT);
    }
    else if (dir == MS41949_MOTOR_CCW)
    {
        addr24_value |= (1 << MOTOR_DIR_BIT);
    }
    addr24_value |= (1 << MOTOR_ENABLE_BIT);
    addr25_value = speed;
    
    Spi_Write(0x23, A_PWM);
    Spi_Write(A_MOTOR_PARA_ADDR, addr24_value);
    Spi_Write(A_MOTOR_SPEED_ADDR, addr25_value);
}
#endif
void MS_Set_A_Stop(void)
{
    last_A_psum = 0;
    A_remain_step = 0;
    motor_A_running_flg = 0;
    speed_level_A = 0;
    addr24_value &= 0xFF00; // 设置psum为0
    Spi_Write(0x23, 0x0000);
    Spi_Write(A_MOTOR_PARA_ADDR, addr24_value);
    //HAL_TIM_Base_Stop_IT(&htim2);
    //VF_A(); // 立即输出一个脉冲，确保电机停止
}

void MS_Cal_Motor_A_Stop_Step(uint16_t *stop_step1, uint16_t *stop_step2)
{
    *stop_step1 = 0;
    *stop_step2 = 0;

    if (gFocus_info.max_speed > A_MOTOR_MAX_SPEED_LEVEL - 1)
        gFocus_info.max_speed = A_MOTOR_MAX_SPEED_LEVEL - 1;

    for (uint8_t i = 0; i <= (gFocus_info.max_speed); i++)
    {
        *stop_step1 += A_PSUM[i];
    }

    if (speed_level_A < gFocus_info.max_speed)
    {
        for (uint8_t i = 0; i <= (speed_level_A); i++)
        {
            *stop_step2 += A_PSUM[i];
        }
    }
    else
    {
        *stop_step2 = *stop_step1;
    }
}

void MS_Update_Lens_A_Ctrl(void)
{
    uint16_t stop_require_step1 = 0, stop_require_step2 = 0;
    uint8_t psum = 0;
    uint8_t cur_dir = (addr24_value & (1 << MOTOR_DIR_BIT)) >> MOTOR_DIR_BIT; // 电机方向0/1

    /* 位置控制旁路：跳过加减速，直接用目标速度，避免小步数时速度起不来 */
    if (pos_ctrl_bypass_A)
    {
        if (A_remain_step == 0)
        {
            MS_Set_A_Stop();
            start_step_Acount = 0;
            pos_ctrl_bypass_A = 0;
            return;
        }
        /* 同步方向寄存器（正常路径在加减速逻辑里做，旁路需要自己做） */
        if (motor_A_target_dir != cur_dir)
        {
            addr24_value &= ~(1 << MOTOR_DIR_BIT);
            if (motor_A_target_dir != MS41949_MOTOR_CW)
                addr24_value |= (1 << MOTOR_DIR_BIT);
        }
        speed_level_A = gFocus_info.max_speed;
        psum = A_PSUM[speed_level_A];
        MS_Set_A_Run_Register(psum, A_INTCTA[speed_level_A]);
        if (A_remain_step > 0)
        {
            start_step_Acount = 1;
        }
        return;
    }

    /* 停止逻辑：如果剩余步数为0，且速度已降为0，则停止；否则继续减速 */
    if (A_remain_step == 0)
    {
        if (speed_level_A == 0)
        {
            MS_Set_A_Stop();
            start_step_Acount = 0;
            if (jog_saved_speed_A != 0)
            {
                gFocus_info.max_speed = jog_saved_speed_A;
                gFocus_info.ctrl.task_id = LENS_TASK_FREE;
                jog_saved_speed_A = 0;
            }
            return;
        }
        else
        {
            speed_level_A--; // 减速
            //psum = A_PSUM[speed_level_A];
        }
    }
    else
    {
        MS_Cal_Motor_A_Stop_Step(&stop_require_step1, &stop_require_step2);
        
        /* 换向与加减速逻辑 */
        // 如果 目标方向与当前方向一致 或者 当前速度为0
        if (motor_A_target_dir == cur_dir || speed_level_A == 0)
        {
            // 速度为0时，检查是否需要改变方向寄存器
            if (motor_A_target_dir != cur_dir)
            {
                addr24_value &= ~(1 << MOTOR_DIR_BIT); // 清除旧值，先把addr24_value方向设为0
                if (motor_A_target_dir != MS41949_MOTOR_CW)
                {                                         // 同时如果指令方向不是0，即是要写入1，与上面相悖，要重新写入1
                    addr24_value |= (1 << MOTOR_DIR_BIT); // 将电机方向设为1
                }
            }

            /* 加速 */
            // 原代码逻辑: if (A_remain_step > (gFocus_info.max_step - stop_require_step2))
            // 现通用逻辑: 剩余步数 > 减速所需步数，则可以加速
            if (A_remain_step > stop_require_step2)
            {
                if (speed_level_A < gFocus_info.max_speed) // 去除 A_MOTOR_MAX_SPEED_LEVEL - 1 检查，假设 gFocus_info.max_speed 已被限制
                {
                    speed_level_A++;
                }
            }
            /* 减速 */
            else if (A_remain_step <= stop_require_step1)
            {
                if (speed_level_A > 1) // 旧代码是 > 1，可能是为了保持最低速度运行一段？通常 > 0 即可
                {
                    speed_level_A--;
                }
            }
            //psum = A_PSUM[speed_level_A];
        }
        else // 运行中接收到反向指令：先减速到停
        {
            speed_level_A--;
            //psum = A_PSUM[speed_level_A];
        }
    }
    psum = A_PSUM[speed_level_A];
    MS_Set_A_Run_Register(psum, A_INTCTA[speed_level_A]);

    // 标志位维护
    if (A_remain_step > 0)
    {
        start_step_Acount = 1;
    }
    else
    {
        start_step_Acount = 0;
    }
}

/* Motor B Control */
void MS_Set_B_Run_Register(uint8_t psum, uint32_t speed)
{
    last_B_psum = psum;
    addr29_value &= 0xFF00;
    addr29_value += psum;

    addr29_value &= ~(1 << MOTOR_BREAK_BIT);
    addr29_value |= (1 << MOTOR_ENABLE_BIT);

    addr2A_value = speed;

    if (!linkage_reset_pwm_lock)
    {
        Spi_Write(0x28, B_PWM);
    }
    Spi_Write(B_MOTOR_PARA_ADDR, addr29_value);
    Spi_Write(B_MOTOR_SPEED_ADDR, addr2A_value);
}
#if 1
void MS_Set_B_Register(uint8_t psum, uint32_t speed, uint8_t dir)
{
    speed_level_B = DURABILITY_SPEED;
    last_B_psum = psum;
    addr29_value &= 0xFF00;
    addr29_value += psum;
    
    addr29_value &= ~(1 << MOTOR_BREAK_BIT);
    if (dir == MS41949_MOTOR_CW)
    {
        addr29_value &= ~(1 << MOTOR_DIR_BIT);
    }
    else if (dir == MS41949_MOTOR_CCW)
    {
        addr29_value |= (1 << MOTOR_DIR_BIT);
    }
    addr29_value |= (1 << MOTOR_ENABLE_BIT);
    addr2A_value = speed;
    
    Spi_Write(0x28, B_PWM);
    Spi_Write(B_MOTOR_PARA_ADDR, addr29_value);
    Spi_Write(B_MOTOR_SPEED_ADDR, addr2A_value);
}
#endif
void MS_Set_B_Stop(void)
{
    last_B_psum = 0;
    B_remain_step = 0;
    motor_B_running_flg = 0;
    speed_level_B = 0;
    addr29_value &= 0xFF00;
    Spi_Write(0x28, 0x0000);
    Spi_Write(B_MOTOR_PARA_ADDR, addr29_value);
    //HAL_TIM_Base_Stop_IT(&htim3);
    //VF_B();
}

void MS_Cal_Motor_B_Stop_Step(uint16_t *stop_step1, uint16_t *stop_step2)
{
    *stop_step1 = 0;
    *stop_step2 = 0;

    if (gIris_info.max_speed > B_MOTOR_MAX_SPEED_LEVEL - 1)
        gIris_info.max_speed = B_MOTOR_MAX_SPEED_LEVEL - 1;

    for (uint8_t i = 0; i <= (gIris_info.max_speed); i++)
    {
        *stop_step1 += B_PSUM[i];
    }

    if (speed_level_B < gIris_info.max_speed)
    {
        for (uint8_t i = 0; i <= (speed_level_B); i++)
        {
            *stop_step2 += B_PSUM[i];
        }
    }
    else
    {
        *stop_step2 = *stop_step1;
    }
}

void MS_Update_Lens_B_Ctrl(void)
{
    uint16_t stop_require_step1 = 0, stop_require_step2 = 0;
    uint8_t psum = 0;
    uint8_t cur_dir = (addr29_value & (1 << MOTOR_DIR_BIT)) >> MOTOR_DIR_BIT;

    /* 位置控制旁路：跳过加减速，直接用目标速度 */
    if (pos_ctrl_bypass_B)
    {
        if (B_remain_step == 0)
        {
            MS_Set_B_Stop();
            start_step_Bcount = 0;
            pos_ctrl_bypass_B = 0;
            return;
        }
        if (motor_B_target_dir != cur_dir)
        {
            addr29_value &= ~(1 << MOTOR_DIR_BIT);
            if (motor_B_target_dir != MS41949_MOTOR_CW)
                addr29_value |= (1 << MOTOR_DIR_BIT);
        }
        speed_level_B = gIris_info.max_speed;
        psum = B_PSUM[speed_level_B];
        MS_Set_B_Run_Register(psum, B_INTCTB[speed_level_B]);
        if (B_remain_step > 0)
            start_step_Bcount = 1;
        return;
    }

    if (linkage_const_speed_mode)
    {
        if (B_remain_step == 0)
        {
            MS_Set_B_Stop();
            start_step_Bcount = 0;
            return;
        }

        if (motor_B_target_dir != cur_dir)
        {
            addr29_value &= ~(1 << MOTOR_DIR_BIT);
            if (motor_B_target_dir != MS41949_MOTOR_CW)
            {
                addr29_value |= (1 << MOTOR_DIR_BIT);
            }
        }

        speed_level_B = linkage_const_speed_B;
        if (speed_level_B < 1)
            speed_level_B = 1;
        if (speed_level_B > B_MOTOR_MAX_SPEED_LEVEL - 1)
            speed_level_B = B_MOTOR_MAX_SPEED_LEVEL - 1;

        psum = B_PSUM[speed_level_B];
        MS_Set_B_Run_Register(psum, B_INTCTB[speed_level_B]);
        start_step_Bcount = 1;
        return;
    }

    if (B_remain_step == 0)
    {
        if (speed_level_B == 0)
        {
            MS_Set_B_Stop();
            start_step_Bcount = 0;
            if (jog_saved_speed_B != 0)
            {
                gIris_info.max_speed = jog_saved_speed_B;
                gIris_info.ctrl.task_id = LENS_TASK_FREE;
                jog_saved_speed_B = 0;
            }
            return;
        }
        else
        {
            speed_level_B--;
            //psum = B_PSUM[speed_level_B];
        }
    }
    else
    {
        MS_Cal_Motor_B_Stop_Step(&stop_require_step1, &stop_require_step2);

        if (motor_B_target_dir == cur_dir || speed_level_B == 0)
        {
            if (motor_B_target_dir != cur_dir)
            {
                addr29_value &= ~(1 << MOTOR_DIR_BIT);
                if (motor_B_target_dir != MS41949_MOTOR_CW)
                {
                    addr29_value |= (1 << MOTOR_DIR_BIT);
                }
            }
            /* 加速 */
            if (B_remain_step > stop_require_step2)
            {
                if (speed_level_B < gIris_info.max_speed)
                {
                    speed_level_B++;
                }
            }
            /* 减速 */
            else if (B_remain_step <= stop_require_step1)
            {
                if (speed_level_B > 1)
                {
                    speed_level_B--;
                }
            }
            //psum = B_PSUM[speed_level_B];
        }
        else
        {
            speed_level_B--;
            //psum = B_PSUM[speed_level_B];
        }
    }
    psum = B_PSUM[speed_level_B];
    MS_Set_B_Run_Register(psum, B_INTCTB[speed_level_B]);

    if (B_remain_step > 0 || psum > 0)
        start_step_Bcount = 1;
    else
        start_step_Bcount = 0;

    //printf("DBG:MS41949_Run\r\n");
}

/* Motor D Control */
void MS_Set_D_Run_Register(uint8_t psum, uint32_t speed)
{
    last_D_psum = psum;
    addr09_value &= 0xFF00;
    addr09_value += psum;

    addr09_value &= ~(1 << MOTOR_BREAK_BIT);
    addr09_value |= (1 << MOTOR_ENABLE_BIT);

    addr0A_value = speed;

    if (!linkage_reset_pwm_lock)
    {
        Spi_Write(0x08, D_PWM);
    }
    Spi_Write(D_MOTOR_PARA_ADDR, addr09_value);
    Spi_Write(D_MOTOR_SPEED_ADDR, addr0A_value);
}

void MS_Set_D_Stop(void)
{
    last_D_psum = 0;
    D_remain_step = 0;
    motor_D_running_flg = 0;
    speed_level_D = 0;
    addr09_value &= 0xFF00;
    Spi_Write(0x08, 0x0000);
    Spi_Write(D_MOTOR_PARA_ADDR, addr09_value);
    //HAL_TIM_Base_Stop_IT(&htim4);
    //VF_D();
}

void MS_Cal_Motor_D_Stop_Step(uint16_t *stop_step1, uint16_t *stop_step2)
{
    *stop_step1 = 0;
    *stop_step2 = 0;

    if (gZoom_info.max_speed > D_MOTOR_MAX_SPEED_LEVEL - 1)
        gZoom_info.max_speed = D_MOTOR_MAX_SPEED_LEVEL - 1;

    for (uint8_t i = 0; i <= (gZoom_info.max_speed); i++)
    {
        *stop_step1 += D_PSUM[i];
    }

    if (speed_level_D < gZoom_info.max_speed)
    {
        for (uint8_t i = 0; i <= (speed_level_D); i++)
        {
            *stop_step2 += D_PSUM[i];
        }
    }
    else
    {
        *stop_step2 = *stop_step1;
    }
}

void MS_Update_Lens_D_Ctrl(void)
{
    uint16_t stop_require_step1 = 0, stop_require_step2 = 0;
    uint8_t psum = 0;
    uint8_t cur_dir = (addr09_value & (1 << MOTOR_DIR_BIT)) >> MOTOR_DIR_BIT;

    /* 位置控制旁路：跳过加减速，直接用目标速度 */
    if (pos_ctrl_bypass_D)
    {
        if (D_remain_step == 0)
        {
            MS_Set_D_Stop();
            start_step_Dcount = 0;
            pos_ctrl_bypass_D = 0;
            return;
        }
        if (motor_D_target_dir != cur_dir)
        {
            addr09_value &= ~(1 << MOTOR_DIR_BIT);
            if (motor_D_target_dir != MS41949_MOTOR_CW)
                addr09_value |= (1 << MOTOR_DIR_BIT);
        }
        speed_level_D = gZoom_info.max_speed;
        psum = D_PSUM[speed_level_D];
        MS_Set_D_Run_Register(psum, D_INTCTD[speed_level_D]);
        if (D_remain_step > 0)
            start_step_Dcount = 1;
        return;
    }

    if (linkage_const_speed_mode)
    {
        if (D_remain_step == 0)
        {
            MS_Set_D_Stop();
            start_step_Dcount = 0;
            return;
        }

        if (motor_D_target_dir != cur_dir)
        {
            addr09_value &= ~(1 << MOTOR_DIR_BIT);
            if (motor_D_target_dir != MS41949_MOTOR_CW)
            {
                addr09_value |= (1 << MOTOR_DIR_BIT);
            }
        }

        speed_level_D = linkage_const_speed_D;
        if (speed_level_D < 1)
            speed_level_D = 1;
        if (speed_level_D > D_MOTOR_MAX_SPEED_LEVEL - 1)
            speed_level_D = D_MOTOR_MAX_SPEED_LEVEL - 1;

        psum = D_PSUM[speed_level_D];
        MS_Set_D_Run_Register(psum, D_INTCTD[speed_level_D]);
        start_step_Dcount = 1;
        return;
    }

    if (D_remain_step == 0)
    {
        if (speed_level_D == 0)
        {
            MS_Set_D_Stop();
            start_step_Dcount = 0;
            if (jog_saved_speed_D != 0)
            {
                gZoom_info.max_speed = jog_saved_speed_D;
                gZoom_info.ctrl.task_id = LENS_TASK_FREE;
                jog_saved_speed_D = 0;
            }
            return;
        }
        else
        {
            speed_level_D--;
        }
    }
    else
    {
        MS_Cal_Motor_D_Stop_Step(&stop_require_step1, &stop_require_step2);

        if (motor_D_target_dir == cur_dir || speed_level_D == 0)
        {
            if (motor_D_target_dir != cur_dir)
            {
                addr09_value &= ~(1 << MOTOR_DIR_BIT);
                if (motor_D_target_dir != MS41949_MOTOR_CW)
                {
                    addr09_value |= (1 << MOTOR_DIR_BIT);
                }
            }
            if (D_remain_step > stop_require_step2)
            {
                if (speed_level_D < gZoom_info.max_speed)
                {
                    speed_level_D++;
                }
            }
            else if (D_remain_step <= stop_require_step1)
            {
                if (speed_level_D > 0)
                {
                    speed_level_D--;
                }
            }
        }
        else
        {
            speed_level_D--;
        }
    }
    psum = D_PSUM[speed_level_D];
    MS_Set_D_Run_Register(psum, D_INTCTD[speed_level_D]);

    if (D_remain_step > 0 || psum > 0)
        start_step_Dcount = 1;
    else
        start_step_Dcount = 0;
}

#if 1
void MS_Set_D_Register(uint8_t psum, uint32_t speed, uint8_t dir)
{
    speed_level_D = DURABILITY_SPEED;
    last_D_psum = psum;
    addr09_value &= 0xFF00;
    addr09_value += psum;
    
    addr09_value &= ~(1 << MOTOR_BREAK_BIT);
    if (dir == MS41949_MOTOR_CW)
    {
        addr09_value &= ~(1 << MOTOR_DIR_BIT);
    }
    else if (dir == MS41949_MOTOR_CCW)
    {
        addr09_value |= (1 << MOTOR_DIR_BIT);
    }
    addr09_value |= (1 << MOTOR_ENABLE_BIT);
    addr0A_value = speed;
    
    Spi_Write(0x08, D_PWM);
    Spi_Write(D_MOTOR_PARA_ADDR, addr09_value);
    Spi_Write(D_MOTOR_SPEED_ADDR, addr0A_value);
}
#endif

void MS_Jog_Step_Move(uint8_t motor, uint16_t step, uint8_t dir)
{
    int pulses = step;
    pulses = ROUND_TO_8(pulses);

    if (motor == ZOOM_MOTOR)
    {
        jog_saved_speed_D = gZoom_info.max_speed;
        gZoom_info.ctrl.task_id = LENS_TASK_ZOOM_JOG_MOVE;
        MS_Set_Target_Dir(ZOOM_MOTOR_INTERFACE, dir);
        MS_Set_Max_Speed(ZOOM_MOTOR_INTERFACE, 1); // 设置为最低速度
        MS_Set_Remain_Step(ZOOM_MOTOR_INTERFACE, pulses);
    }
    else if (motor == FOCUS_MOTOR)
    {
        jog_saved_speed_A = gFocus_info.max_speed;
        gFocus_info.ctrl.task_id = LENS_TASK_FOCUS_JOG_MOVE;
        MS_Set_Target_Dir(FOCUS_MOTOR_INTERFACE, dir);
        MS_Set_Max_Speed(FOCUS_MOTOR_INTERFACE, 1); // 设置为最低速度
        MS_Set_Remain_Step(FOCUS_MOTOR_INTERFACE, pulses);
    }
    else if (motor == IRIS_MOTOR)
    {
        jog_saved_speed_B = gIris_info.max_speed;
        gIris_info.ctrl.task_id = LENS_TASK_IRIS_JOG_MOVE;
        MS_Set_Target_Dir(IRIS_MOTOR_INTERFACE, dir);
        MS_Set_Max_Speed(IRIS_MOTOR_INTERFACE, 1); // 设置为最低速度
        MS_Set_Remain_Step(IRIS_MOTOR_INTERFACE, pulses);
    }
}

// Helper: linearly interpolate from focal_length[] to a compensating table (iris/zoom)
static uint16_t Interp_Compensate(const uint16_t *comp_table, const float *focal_table, size_t length, float focal)
{
    if (focal <= focal_table[0]) return comp_table[0];
    if (focal >= focal_table[length - 1]) return comp_table[length - 1];

    for (size_t i = 0; i < length - 1; ++i)
    {
        if (focal >= focal_table[i] && focal < focal_table[i + 1])
        {
            float ratio = (focal - focal_table[i]) / (focal_table[i + 1] - focal_table[i]);
            return (uint16_t)(comp_table[i] + ratio * (comp_table[i + 1] - comp_table[i]));
        }
    }
    return comp_table[length - 1];
}

void Lens_Linkage_Reset(void)
{
    const uint32_t reset_wait_timeout_ms = 6000U;
    linkage_reset_pwm_lock = 1;

    // --- IRIS Reset ---，向下
    MS_Set_Max_Speed(IRIS_MOTOR_INTERFACE, 10);
    MS_Set_Target_Dir(IRIS_MOTOR_INTERFACE, IRIS_PI_LOW_DIR);
    MS_Set_Remain_Step(IRIS_MOTOR_INTERFACE, 65535);
    MS_Set_B_Register(B_PSUM[10], B_INTCTB[10], IRIS_PI_LOW_DIR);
    {
        uint32_t t0 = HAL_GetTick();
        while (!Iris_PI_low_block_check())
        {
            if ((HAL_GetTick() - t0) >= reset_wait_timeout_ms)
            {
                MS_Set_B_Stop();
                break;
            }
            osDelay(1);
        }
    }
    MS_Set_B_Stop();
#if 1
    MS_Set_Max_Speed(IRIS_MOTOR_INTERFACE, 6);
    MS_Set_Remain_Step(IRIS_MOTOR_INTERFACE, 65535); // Keep moving
    MS_Set_B_Register(B_PSUM[6], B_INTCTB[6], IRIS_PI_LOW_DIR);
    Spi_Write(0x28, 0x6666);
    osDelay(500);   // Move for 2 seconds
    MS_Set_B_Stop(); // Stop motor
    osDelay(2000);  // Pause for 1 second
    Spi_Write(0x28, B_PWM);
    gIris_info.cur_step = 0;

    MS_Jog_Step_Move(IRIS_MOTOR, iris_compensate[0], IRIS_PI_HIGH_DIR);
    while (motor_B_running_flg)
    {
        osDelay(1);
    }
#endif
    // --- ZOOM Reset ---，向上
    MS_Set_Max_Speed(ZOOM_MOTOR_INTERFACE, 10);
    MS_Set_Target_Dir(ZOOM_MOTOR_INTERFACE, ZOOM_PI_LOW_DIR);
    MS_Set_Remain_Step(ZOOM_MOTOR_INTERFACE, 65535);
    MS_Set_D_Register(D_PSUM[10], D_INTCTD[10], ZOOM_PI_LOW_DIR);
    {
        uint32_t t0 = HAL_GetTick();
        while (!Zoom_PI_low_block_check())
        {
            if ((HAL_GetTick() - t0) >= reset_wait_timeout_ms)
            {
                MS_Set_D_Stop();
                break;
            }
            osDelay(1);
        }
    }
    MS_Set_D_Stop();
#if 1
    MS_Set_Max_Speed(ZOOM_MOTOR_INTERFACE, 6);
    MS_Set_Remain_Step(ZOOM_MOTOR_INTERFACE, 65535);
    MS_Set_D_Register(D_PSUM[6], D_INTCTD[6], ZOOM_PI_LOW_DIR);
    Spi_Write(0x08, 0x6666);
    osDelay(500);
    MS_Set_D_Stop();
    osDelay(2000);
    Spi_Write(0x08, D_PWM);
    gZoom_info.cur_step = 0;

    MS_Jog_Step_Move(ZOOM_MOTOR, zoom_compensate[0], ZOOM_PI_HIGH_DIR);
    while (motor_D_running_flg)
    {
        osDelay(1);
    }
#endif

    MS_Set_A_Stop(); // Stop motor

    linkage_cur_index = 0;
    linkage_target_index = 0;
    linkage_direction = 0;
    linkage_reset_pwm_lock = 0;
}

void Lens_Linkage_Move_To(uint16_t target_index)
{
    if (target_index >= IRIS_COMPENSATE_ARRAY_SIZE)
        return; // Invalid index

    linkage_target_index = target_index;

    if (linkage_cur_index < linkage_target_index)
    {
        linkage_direction = 1; // Forward
    }
    else if (linkage_cur_index > linkage_target_index)
    {
        linkage_direction = -1; // Backward
    }
    else
    {
        linkage_direction = 0; // Already at target
        linkage_action_state = 0;
        return;
    }

    linkage_action_state = 1;
}

void Lens_Linkage_Move_To_Focal(float focal)
{
    // Stop any active linkage state so we can command a direct move
    Lens_Linkage_Stop();
    // Determine index length
    const size_t iris_len = sizeof(iris_compensate) / sizeof(iris_compensate[0]);
    const size_t zoom_len = sizeof(zoom_compensate) / sizeof(zoom_compensate[0]);
    const size_t focal_len = sizeof(focal_length) / sizeof(focal_length[0]);
    // Use min length of all three to avoid out-of-bounds
    size_t len = iris_len;
    if (zoom_len < len)
        len = zoom_len;
    if (focal_len < len)
        len = focal_len;

    if (len == 0)
        return;

    // Clamp focal_value into available table range; account for ascending/descending focal table
    bool focal_ascending = (focal_length[0] <= focal_length[len - 1]);
    float focal_min = focal_ascending ? focal_length[0] : focal_length[len - 1];
    float focal_max = focal_ascending ? focal_length[len - 1] : focal_length[0];
    if (focal < focal_min)
        focal = focal_min;
    if (focal > focal_max)
        focal = focal_max;

    // Interpolate compensating steps
    uint16_t iris_target_pos = Interp_Compensate(iris_compensate, focal_length, len, focal);
    uint16_t zoom_target_pos = Interp_Compensate(zoom_compensate, focal_length, len, focal);

    // compute deltas relative to current values; existing code uses abs(cur_step)
    int16_t iris_cur = (int16_t)abs(gIris_info.cur_step);
    int16_t zoom_cur = (int16_t)abs(gZoom_info.cur_step);

    int16_t iris_move_steps = (int16_t)iris_target_pos - iris_cur;
    int16_t zoom_move_steps = (int16_t)zoom_target_pos - zoom_cur;

    if (iris_move_steps != 0)
    {
        MS_Jog_Step_Move(IRIS_MOTOR, abs(iris_move_steps), (iris_move_steps > 0) ? IRIS_PI_HIGH_DIR : IRIS_PI_LOW_DIR);
    }
    if (zoom_move_steps != 0)
    {
        MS_Jog_Step_Move(ZOOM_MOTOR, abs(zoom_move_steps), (zoom_move_steps > 0) ? ZOOM_PI_HIGH_DIR : ZOOM_PI_LOW_DIR);
    }
    // Update linkage index to the nearest index so subsequent linkage actions align
    // Find nearest index by minimal absolute difference to focal_length
    size_t nearest_idx = 0;
    float best_diff = 1e9f; // 10亿，保证第一次比较时 d 一定会被替换掉
    for (size_t i = 0; i < len; i++)
    {
        float d = focal_length[i] - focal;
        if (d < 0)
            d = -d;
        if (d < best_diff)
        {
            best_diff = d;
            nearest_idx = i;
        }
    }
    linkage_cur_index = (uint16_t)nearest_idx;
    linkage_target_index = (uint16_t)nearest_idx;
}

void Lens_Linkage_Stop(void)
{
    linkage_action_state = 0;
    linkage_direction = 0;
    linkage_const_speed_mode = 0;
    linkage_const_speed_B = 1;
    linkage_const_speed_D = 1;
    // MS_Set_A_Stop();
    // MS_Set_B_Stop();
    // MS_Set_D_Stop();
}

static uint16_t Lens_Linkage_NextSegmentIndex(void)
{
    if (linkage_direction == 0)
        return linkage_cur_index;

    uint16_t remain = (linkage_cur_index > linkage_target_index)
                          ? (linkage_cur_index - linkage_target_index)
                          : (linkage_target_index - linkage_cur_index);
    uint16_t span = (remain > LINKAGE_SEGMENT_SPAN) ? LINKAGE_SEGMENT_SPAN : remain;

    return (uint16_t)(linkage_cur_index + linkage_direction * span);
}

static uint8_t Lens_Linkage_ScaleSpeed(uint32_t axis_steps, uint32_t max_steps)
{
    if (axis_steps == 0U)
        return 0U;

    if (max_steps == 0U)
        return LINKAGE_SPEED_MIN;

    uint32_t scaled = (axis_steps * LINKAGE_SPEED_MAX + (max_steps / 2U)) / max_steps;
    if (scaled < LINKAGE_SPEED_MIN)
        scaled = LINKAGE_SPEED_MIN;
    if (scaled > LINKAGE_SPEED_MAX)
        scaled = LINKAGE_SPEED_MAX;
    return (uint8_t)scaled;
}

static uint32_t Lens_Linkage_DivRoundUp(uint32_t num, uint32_t den)
{
    return (num + den - 1U) / den;
}

static void Lens_Linkage_SelectSpeedByPulseMatch(uint32_t iris_abs, uint32_t zoom_abs,
                                                 uint8_t *iris_speed, uint8_t *zoom_speed)
{
    uint8_t b_min = (iris_abs == 0U) ? 0U : LINKAGE_SPEED_MIN;
    uint8_t b_max = (iris_abs == 0U) ? 0U : LINKAGE_SPEED_MAX;
    uint8_t d_min = (zoom_abs == 0U) ? 0U : LINKAGE_SPEED_MIN;
    uint8_t d_max = (zoom_abs == 0U) ? 0U : LINKAGE_SPEED_MAX;

    uint8_t best_b = b_min;
    uint8_t best_d = d_min;
    uint32_t best_diff = 0xFFFFFFFFU;
    uint32_t best_sum = 0xFFFFFFFFU;

    for (uint8_t sb = b_min; sb <= b_max; ++sb)
    {
        uint32_t pb = (iris_abs == 0U) ? 0U : Lens_Linkage_DivRoundUp(iris_abs, (uint32_t)B_PSUM[sb]);
        for (uint8_t sd = d_min; sd <= d_max; ++sd)
        {
            uint32_t pd = (zoom_abs == 0U) ? 0U : Lens_Linkage_DivRoundUp(zoom_abs, (uint32_t)D_PSUM[sd]);
            uint32_t diff = (pb >= pd) ? (pb - pd) : (pd - pb);
            uint32_t sum = pb + pd;

            if (diff < best_diff || (diff == best_diff && sum < best_sum))
            {
                best_diff = diff;
                best_sum = sum;
                best_b = sb;
                best_d = sd;
            }
        }
    }

    *iris_speed = best_b;
    *zoom_speed = best_d;
}

static void Lens_Linkage_SelectSpeeds(uint32_t iris_abs, uint32_t zoom_abs,
                                      uint8_t *iris_speed, uint8_t *zoom_speed)
{
    if (linkage_speed_method == LINKAGE_SPEED_METHOD_PULSE_MATCH)
    {
        Lens_Linkage_SelectSpeedByPulseMatch(iris_abs, zoom_abs, iris_speed, zoom_speed);
        return;
    }

    {
        uint32_t max_abs = (iris_abs > zoom_abs) ? iris_abs : zoom_abs;
        *iris_speed = Lens_Linkage_ScaleSpeed(iris_abs, max_abs);
        *zoom_speed = Lens_Linkage_ScaleSpeed(zoom_abs, max_abs);
    }
}

void Lens_Linkage_Action(void)
{
    if (!linkage_action_state)
    {
        return;
    }

    // Wait for both motors to be idle before starting the next move
    if (motor_B_running_flg || motor_D_running_flg)
    {
        return;
    }

    if (linkage_cur_index == linkage_target_index)
    {
        Lens_Linkage_Stop();
        return;
    }

    uint16_t next_index;
#if LINKAGE_CONTINUOUS_MODE
    next_index = Lens_Linkage_NextSegmentIndex();
#else
    next_index = (uint16_t)(linkage_cur_index + linkage_direction);
#endif

    uint16_t iris_target_pos = iris_compensate[next_index];
    uint16_t zoom_target_pos = zoom_compensate[next_index];

    int32_t iris_move_steps = (int32_t)iris_target_pos - (int32_t)abs(gIris_info.cur_step);
    int32_t zoom_move_steps = (int32_t)zoom_target_pos - (int32_t)abs(gZoom_info.cur_step);

    uint32_t iris_abs = (uint32_t)abs((int)iris_move_steps);
    uint32_t zoom_abs = (uint32_t)abs((int)zoom_move_steps);
    uint8_t iris_speed = 0;
    uint8_t zoom_speed = 0;
    Lens_Linkage_SelectSpeeds(iris_abs, zoom_abs, &iris_speed, &zoom_speed);

    linkage_const_speed_mode = 1;
    linkage_const_speed_B = iris_speed;
    linkage_const_speed_D = zoom_speed;

    // Move Iris
    if (iris_abs != 0U)
    {
        MS_Set_Target_Dir(IRIS_MOTOR_INTERFACE, (iris_move_steps > 0) ? IRIS_PI_HIGH_DIR : IRIS_PI_LOW_DIR);
        MS_Set_Max_Speed(IRIS_MOTOR_INTERFACE, iris_speed);
        MS_Set_Remain_Step(IRIS_MOTOR_INTERFACE, (uint16_t)ROUND_TO_8((int)iris_abs));
    }

    // Move Zoom
    if (zoom_abs != 0U)
    {
        MS_Set_Target_Dir(ZOOM_MOTOR_INTERFACE, (zoom_move_steps > 0) ? ZOOM_PI_HIGH_DIR : ZOOM_PI_LOW_DIR);
        MS_Set_Max_Speed(ZOOM_MOTOR_INTERFACE, zoom_speed);
        MS_Set_Remain_Step(ZOOM_MOTOR_INTERFACE, (uint16_t)ROUND_TO_8((int)zoom_abs));
    }

    linkage_cur_index = next_index;
}
