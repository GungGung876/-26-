/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <ctype.h>
#include <math.h>

#include "font.h"
#include "oled.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

I2C_HandleTypeDef hi2c1;
I2C_HandleTypeDef hi2c2;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;

UART_HandleTypeDef huart4;
UART_HandleTypeDef huart5;
UART_HandleTypeDef huart2;
DMA_HandleTypeDef hdma_uart4_rx;
DMA_HandleTypeDef hdma_uart5_tx;
DMA_HandleTypeDef hdma_usart2_tx;

/* Definitions for BaseUpdateTask */
osThreadId_t BaseUpdateTaskHandle;
const osThreadAttr_t BaseUpdateTask_attributes = {
  .name = "BaseUpdateTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};
/* Definitions for UartUpdateTask */
osThreadId_t UartUpdateTaskHandle;
const osThreadAttr_t UartUpdateTask_attributes = {
  .name = "UartUpdateTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityBelowNormal,
};
/* Definitions for OledUpdateTask */
osThreadId_t OledUpdateTaskHandle;
const osThreadAttr_t OledUpdateTask_attributes = {
  .name = "OledUpdateTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityBelowNormal,
};
/* Definitions for ControlUpdate */
osThreadId_t ControlUpdateHandle;
const osThreadAttr_t ControlUpdate_attributes = {
  .name = "ControlUpdate",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};
/* Definitions for MappingTask */
osThreadId_t MappingTaskHandle;
const osThreadAttr_t MappingTask_attributes = {
  .name = "MappingTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for NavigationTsak */
osThreadId_t NavigationTsakHandle;
const osThreadAttr_t NavigationTsak_attributes = {
  .name = "NavigationTsak",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for ICPTask */
osThreadId_t ICPTaskHandle;
const osThreadAttr_t ICPTask_attributes = {
  .name = "ICPTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityBelowNormal,
};
/* USER CODE BEGIN PV */

//时钟相关变量
int loop_delay = 0;
int uart_delay = 0;
int oled_delay = 0;
int ctrl_delay = 0;
int map_delay = 0;
int navi_delay = 0;
int icp_delay = 0;

int loop_tick = 0;
int loop_tick_l = 0;
int uart_tick = 0;
int uart_tick_l = 0;
int oled_tick = 0;
int oled_tick_l = 0;
int ctrl_tick = 0;
int ctrl_tick_l = 0;
int map_tick = 0;
int map_tick_l = 0;
int navi_tick = 0;
int navi_tick_l = 0;
int icp_tick = 0;
int icp_tick_l = 0;

int map_send_start_tick = 0;
int map_total_cost_tick = 0;

//按键相关变量
volatile uint8_t keymode = 0;
volatile uint8_t offmode = 1;
volatile uint8_t offmode_flag = 0;
volatile uint8_t mfdmode = 1;
volatile uint8_t mfdmode_flag = 0;

uint32_t key_last_tick[5] = {0};

//串口和蓝牙控制相关变量
volatile uint16_t uart2_rx_size = 0;
volatile uint8_t uart2_rx_flag = 0;
volatile uint16_t uart5_rx_size = 0;
volatile uint8_t uart5_rx_flag = 0;

uint8_t uartData[50] = "";
uint8_t bleData[50] = "";

int ble_val1 = 0;
int ble_val2 = 0;
int ble_val3 = 0;
int ble_val4 = 0;

//数据发送相关变量
char showData [256] = "";
#define MAP_FRAME_BYTES 664U
#define RADAR_BINS 180U
#define RADAR_FRAME_BYTES (2U + 2U * RADAR_BINS + 2U)
#define MISSION_PATH_TELEMETRY 24U
#define MISSION_FRAME_BYTES (18U + 4U * MISSION_PATH_TELEMETRY)
uint8_t showMapData[MAP_FRAME_BYTES + RADAR_FRAME_BYTES + MISSION_FRAME_BYTES] = "";

//ADC相关变量
uint16_t adcData[3];
uint16_t adcData_map[3];
uint16_t adc_min[3] = {0,0,0};
uint16_t adc_max[3] = {3300,3300,3300};

uint8_t adc_calibrated = 0;

//电机和编码器相关变量
#define TIMER_MAX 65535

int count_L = 0;
int count_R = 0;
int last_count_L = 0;
int last_count_R = 0;
int speed_L = 0;
int speed_R = 0;

#define SPEED_ALPHA 0.2f
float speed_L_f = 0;
float speed_R_f = 0;

//PID相关变量
typedef struct
{
   	float kp, ki, kd;
    float error, lastError, prevError;
    float integral, maxIntegral;
    float output, maxOutput;
} PID;
PID pid_steer_yaw = {0};
PID pid_move_yaw = {0};
PID pid_move_L = {0};
PID pid_move_R = {0};

//陀螺仪相关变量
#define MPU6500_I2C_ADDR    (0x68 << 1)
#define MPU6500_IO_TIMEOUT_MS 5U
#define MPU6500_GYRO_LSB_PER_DPS 65.5f
#define GYRO_Z_GAIN 0.91f          // 手动转向与轮编码器对比，陀螺仪转角约偏大一成
#define GYRO_Z_DEADBAND_DPS 0.30f  // 静止时约 0.12 °/s 的零漂不应累积成航向
#define MPU6500_CAL_MIN_SAMPLES 80U
#define MPU6500_CAL_MAX_RAW 655
#define WHO_AM_I            0x75
#define PWR_MGMT_1          0x6B
#define GYRO_CONFIG         0x1B
#define GYRO_XOUT_H         0x43

float dt_gyro = 0.01f;

typedef struct
{
    int16_t gyro_bias[3];
    uint8_t valid;
} MPU6500_Calib;
MPU6500_Calib calib;

int16_t gyro_raw[3];

#define GYRO_ALPHA 0.3f
float filtered_gyro_z = 0.0f;

float yaw_deg = 0.0f;
int yaw_int = 0;
int yaw_dec = 0;

//雷达相关变量
#define LS_HEADER1      0x0A
#define LS_HEADER2      0x05
#define LS_F_LEN        84
#define LS_DENSE_SAMPLES 40U
#define LS_SAMPLED_POINTS LS_DENSE_SAMPLES
#define LS_SCAN_POINTS RADAR_BINS
#define LS_MIN_MAP_RANGE_MM 25U
// 实测同一正前方墙面：尺量 500/700/1000 mm，Dense 原始回波约 804/992/1285 mm。
// 以约 295 mm 固定偏差校正；近于该偏差的非零回波保留为近距离障碍。
#define LS_RANGE_BIAS_MM 295U

#define UART4_RX_BUF_LEN 256
uint8_t uart4_rx_dma_buf[UART4_RX_BUF_LEN];

uint8_t uart4_rx_buf[LS_F_LEN];
uint8_t uart4_rx_con=0;
uint8_t uart4_rx_chksum;

typedef struct
{
    uint16_t angle;
    uint16_t distance;
} LaserPointTypeDef;

LaserPointTypeDef ax_ls_point[LS_SCAN_POINTS];
uint16_t angle_map[360];
static volatile uint32_t radar_scan_number;

int radar_ready = 0;

//全场定位里程计相关变量
#define WHEEL_RADIUS    0.0325f    // 轮子半径 (m)
#define SPEED_REFERENCE_COUNTS_PER_REV 780.0f  // 速度目标使用的原计数尺度
#define WHEEL_BASE      0.174f     // 两轮间距 (m)
#define WHEEL_CIRCUMFERENCE (2.0f * 3.14159265358979f * WHEEL_RADIUS)
#define SPEED_REFERENCE_DIST_PER_TICK (WHEEL_CIRCUMFERENCE / SPEED_REFERENCE_COUNTS_PER_REV)
// 地面沿车头方向直线手推 600 mm：左轮 +2210、右轮 -2236 计数。
// speed_R 已在 Encoder_Update() 中反号，此处两侧均使用正的每计数行进距离。
#define DIST_PER_TICK_L (0.600f / 2210.0f)
#define DIST_PER_TICK_R (0.600f / 2236.0f)

float dt_odom = 0.01f;

float odom_cx = 0.0f;
float odom_cy = 0.0f;
float odom_theta = 0.0f;
float odom_deg = 0.0f;

#define FUSE_ALPHA 0.996f  				// 融合系数，越大越信陀螺仪，越小越信编码器
float fused_theta = 0.0f;
float fused_deg   = 0.0f;

int odom_x = 0;
int odom_y = 0;
int odom_int = 0;
int odom_dec = 0;

#define DIST_TOLERANCE 30.0f			// 距离允许误差（mm）
#define TURN_THRESHOLD 5.0f   			// 初始转向阈值（°）
#define ODOM_SLOW_K 10					// 乘目标功率后为开始减速的距离

#define ODOM_BRANCH_NONE        0
#define ODOM_BRANCH_TURN        1
#define ODOM_BRANCH_MOVE        2
#define ODOM_BRANCH_PRE_TURN    3

#define ODOM_RAMP_START_PER       8      // 初始允许功率
#define ODOM_RAMP_STEP_PER        5       // 每次增加多少功率
#define ODOM_RAMP_STEP_TICKS      10      // 每多少个10ms循环增加一次
#define ODOM_DECEL_STEP_PER       5       // 每次降低多少功率
#define ODOM_DECEL_STEP_TICKS     6       // 每多少个10ms循环降低一次
#define ODOM_TARGET_CHANGE_MM     200.0f  // 目标点变化超过200mm就重置加速
#define ODOM_TARGET_CHANGE_DEG	  25.0f   // 目标点变化超过前方15度就重置加速
#define ODOM_STEER_PER_MAX        40	  // 转向的最大功率
#define ODOM_MOVE_PER_MIN         8	      // 直走的最小功率

#define POSITION_MODE              3
#define POSITION_RELATIVE_MODE     8
#define POSITION_RETURN_MODE       10
#define POSITION_STALL_MS          1500U
#define POSITION_PROGRESS_MM       8.0f
#define POSITION_PROGRESS_DEG      2.0f
#define POSITION_ALIGN_DEG         18.0f
#define POSITION_REALIGN_DEG       28.0f
#define POSITION_TURN_RESUME_DEG   10.0f
#define POSITION_SLOW_DIST_MM     160.0f
#define POSITION_SLOW_MIN_PER      18
#define POSITION_LOOKAHEAD_MM     250.0f
#define POSITION_MAX_CORRECTION   15.0f
#define POSITION_ASSIST_DELAY_MS   100U
#define POSITION_ASSIST_STEP_MS    100U
#define POSITION_ASSIST_START      40
#define POSITION_ASSIST_STEP       10
#define POSITION_ASSIST_MAX        100
#define POSITION_WHEEL_SYNC_GAIN   2.0f
#define POSITION_WHEEL_SYNC_MAX    18
#define RETURN_LOOKAHEAD_MM        170.0f
#define RETURN_MAX_CORRECTION_DEG  20.0f
#define RETURN_ALIGN_TOL_DEG       3.5f
#define RETURN_ALIGN_SETTLE_DPS    8.0f
#define RETURN_ALIGN_SETTLE_MS     180U
#define RETURN_ALIGN_TIMEOUT_MS    8000U
#define RETURN_ALIGN_MAX_TRIMS     2U
#define RETURN_ALIGN_TRIM_POWER    55
static uint32_t position_request;

//屏幕刷新相关变量
char oledData [512] = "";

//画瞬时雷达图相关变量
#define OLED_PC_X_MIN   0
#define OLED_PC_X_MAX   127
#define OLED_PC_Y_MIN   16
#define OLED_PC_Y_MAX   63
#define OLED_PC_CENTER_X   ((OLED_PC_X_MIN + OLED_PC_X_MAX) / 2)
#define OLED_PC_CENTER_Y   ((OLED_PC_Y_MIN + OLED_PC_Y_MAX) / 2)
#define OLED_PC_SCALE_MM_PER_PIXEL   25.0f		//多少mm对应1像素

//OGM相关变量
int ogm_cloud[180][2];

#define MAP_W 100
#define MAP_H 100

#define MAP_RES_MM 100		//多少mm对应1个cell
#define MAP_ORIGIN_X (MAP_W/2)
#define MAP_ORIGIN_Y (MAP_H/2)

#define OGM_SCORE_MIN   (-20)
#define OGM_SCORE_MAX   (25)
#define OGM_OCC_TH      (8)
#define OGM_FREE_TH     (-8)
#define OGM_OCC        (6)
#define OGM_FREE      (-3)

int8_t ogm_score[MAP_W][MAP_H];

#define CELL_FREE      (0)
#define CELL_OCCUPIED  (1)
#define CELL_UNKNOWN   (2)
#define CELL_XXX	   (3)
int8_t ogm_map[MAP_W][MAP_H];

int8_t ogm_astar[MAP_W][MAP_H];

//A星相关变量
#define ASTAR_W MAP_W
#define ASTAR_H MAP_H

#define ASTAR_OPEN_MAX       1024
#define ASTAR_MAX_PATH       512
// 椭圆车身 200 x 230 mm，原地转向外接圆半径约 153 mm；
// 10 cm 地图用两格膨胀，给离散格和定位误差留余量。
#define ROBOT_WIDTH_MM 200
#define ROBOT_LENGTH_MM 230
// 雷达位于从车尾向前 1/4 车长处，约在车身中心后方 58 mm。
#define LIDAR_REAR_OFFSET_MM ((ROBOT_LENGTH_MM + 2) / 4)
#define ASTAR_INFLATE_RADIUS 2

#define ASTAR_COST_STRAIGHT 10
#define ASTAR_G_INF         65535

#define ASTAR_STATE_NONE    0
#define ASTAR_STATE_OPEN    1
#define ASTAR_STATE_CLOSED  2

#define ASTAR_NEAREST_GOAL_ENABLE_DIST_MM 300

typedef struct
{
    uint8_t x;
    uint8_t y;
} AStarNode;

typedef struct
{
    int16_t x_mm;
    int16_t y_mm;
} WorldPoint;

static uint16_t astar_g[ASTAR_W][ASTAR_H];
static uint8_t  astar_state[ASTAR_W][ASTAR_H];
static int8_t   astar_parent_dir[ASTAR_W][ASTAR_H];

static AStarNode astar_open[ASTAR_OPEN_MAX];
static uint16_t astar_open_count = 0;

static AStarNode astar_raw_path[ASTAR_MAX_PATH];
static WorldPoint astar_world_path[ASTAR_MAX_PATH];

static uint16_t astar_raw_path_len = 0;
static uint16_t astar_path_len = 0;

volatile uint8_t astar_allow_unknown = 1;

//导航控制相关变量
int16_t nav_goal_x_mm = 0;
int16_t nav_goal_y_mm = 0;
int16_t nav_goal_per = 0;

#define NAV_SMOOTH_PATH_MAX 256
static WorldPoint nav_smooth_path[NAV_SMOOTH_PATH_MAX];
static uint16_t nav_smooth_path_len = 0;

#define NAV_UPDATE_FAILED   0
#define NAV_UPDATE_OK       1
#define NAV_UPDATE_REACHED  2

#define NAV_REACH_DIST_MM 30
#define NAV_GOAL_SEARCH_RADIUS  2

int16_t nav_target_x_mm = 0;
int16_t nav_target_y_mm = 0;
uint8_t nav_target_valid = 0;

// 验收任务使用上电时的车端原点和朝向，格中心间距 700 mm。
#define MISSION_MODE 6
#define MISSION_GRID 5
#define MISSION_CELL_MM 700
#define MISSION_WIDTH (MISSION_GRID * MISSION_CELL_MM / MAP_RES_MM)
#define MISSION_LIDAR_TIMEOUT_MS 900U
#define MISSION_REACH_MM 55
#define MISSION_LEASE_MS 3000U
#define MISSION_FRONT_STOP_MM (300 + LIDAR_REAR_OFFSET_MM)
#define MISSION_FRONT_SLOW_MM (600 + LIDAR_REAR_OFFSET_MM)
#define MISSION_MIN_DRIVE_PER 30
#define MISSION_DRIVE_PER 100
#define MISSION_SLOW_DIST_MM 150.0f
#define MISSION_ALIGN_DEG 8.0f
#define MISSION_REALIGN_DEG 24.0f
#define MISSION_TURN_START_PER 30
#define MISSION_TURN_STEP_PER 10
#define MISSION_TURN_STEP_MS 100U
#define MISSION_TURN_STALL_MS 2000U
#define MISSION_TURN_SAMPLE_GAP_MS 100U
#define MISSION_TURN_PROGRESS_DEG 3.0f
#define MISSION_TURN_MAX_PER 65
#define MISSION_TURN_SLOW_MIN_PER 55
#define MISSION_TURN_SLOW_DEG 45.0f
#define MISSION_TRAIL_POINTS 160
#define MISSION_TRAIL_STEP_MM 100
#define MISSION_TRAIL_LOOKAHEAD_MM 500
#define MANUAL_TURN_TOLERANCE_DEG 3.0f
#define MANUAL_TURN_COAST_TIME_S 0.17f  // 实车转向停电后的惯性角，约等于当前角速度乘 0.17 s
#define MANUAL_TURN_STOP_LEAD_MAX_DEG 24.0f
#define MANUAL_TURN_TIMEOUT_MS 12000U
#define MANUAL_TURN_ASSIST_DELAY_MS 250U
#define MANUAL_TURN_RELATIVE_FLAG 4
static uint32_t manual_turn_request;
#define MAP_FLAGS_BYTES ((MAP_W * MAP_H + 7) / 8)

enum {
    MISSION_IDLE, MISSION_MAPPING, MISSION_EXPLORE_OUT, MISSION_TO_GOAL,
    MISSION_EXPLORE_BACK, MISSION_TO_START, MISSION_COMPLETE, MISSION_STOPPED,
    MISSION_NO_ROUTE, MISSION_BAD_ORIGIN, MISSION_BLOCKED, MISSION_INVALID,
    MISSION_TURN_STALLED,
};

static osMutexId_t map_mutex;
static uint32_t map_lidar_tick;
static uint8_t map_lidar_ready;
static unsigned map_front_mm;
static uint32_t mission_lease_tick;
static uint8_t mission_lease_seen;
static uint8_t mission_free_only;
static struct {
    uint16_t id;
    uint16_t config;
    uint8_t status;
    uint8_t returning;
    uint8_t active;
    uint8_t turn_stalled;
    int16_t min_x, min_y, max_x, max_y;
    WorldPoint goal;
    AStarNode frontier;
    uint8_t has_frontier;
    uint8_t visited[MAP_FLAGS_BYTES];
    WorldPoint trail[MISSION_TRAIL_POINTS];
    uint16_t trail_count;
    int16_t trail_index;
    uint8_t follow_trail;
} mission;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM4_Init(void);
static void MX_I2C1_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void MX_UART4_Init(void);
static void MX_ADC1_Init(void);
static void MX_I2C2_Init(void);
static void MX_UART5_Init(void);
void StartBaseUpdateTask(void *argument);
void StartUartUpdateTask(void *argument);
void StartOledUpdateTask(void *argument);
void StartControlUpdate(void *argument);
void StartMappingTask(void *argument);
void StartNavigationTsak(void *argument);
void StartICPTask(void *argument);

/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

//以下是功能函数

//状态机初始化 更新循环 发送循环 屏幕刷新 控制循环 建图循环 导航循环 ICP循环
void Tick_Init(int loop, int uart, int oled, int ctrl, int map, int navi, int icp)
{
	loop_delay = loop;
	uart_delay = uart;
	oled_delay = oled;
	ctrl_delay = ctrl;
	map_delay = map;
	navi_delay = navi;
	icp_delay = icp;
}

//ADC映射更新函数，主要处理电位器在电脑和电池供电和每次开机供电后读数不一致的问题，测试后电池为0~94，电脑为6~100
//adcData_map[i]
void ADC_Mapping_Update(void)
{
    for(int i = 0; i < 3; i++)
    {
        if(adc_calibrated == 0)
        {
            adc_min[i] = adcData[i];
        }

        if(adcData[i] > adc_max[i])
        {
            adc_max[i] = adcData[i];
        }

        uint16_t range = adc_max[i] - adc_min[i];

        if(range < 50)
        {
            adcData_map[i] = 0;
        }
        else
        {
            if(adcData[i] <= adc_min[i])
            {
                adcData_map[i] = 0;
            }
            else if(adcData[i] >= adc_max[i])
            {
                adcData_map[i] = 100;
            }
            else
            {
                adcData_map[i] = (uint16_t)(((uint32_t)(adcData[i] - adc_min[i]) * 100) / range);
            }
        }
    }

    adc_calibrated = 1;
}

static inline int clamp(int v, int vmin, int vmax)
{
    if(v < vmin) return vmin;
    if(v > vmax) return vmax;
    return v;
}

static inline int Position_IsMoveMode(int mode)
{
    return mode == POSITION_MODE || mode == POSITION_RELATIVE_MODE || mode == POSITION_RETURN_MODE;
}

// TIM3/TIM4 的周期均为 100 计数，比较值等于占空比百分数。
#define MOTOR_PWM_MIN 25
#define MOTOR_PWM_MAX 55
#define MOTOR_TURN_PWM_MAX 70

static void Motor_SetWheel(TIM_HandleTypeDef *timer, uint32_t forward_channel,
                           uint32_t reverse_channel, int command, int max_duty)
{
    command = clamp(command, -100, 100);
    if(command == 0)
    {
        __HAL_TIM_SET_COMPARE(timer, forward_channel, 0);
        __HAL_TIM_SET_COMPARE(timer, reverse_channel, 0);
        return;
    }

    int magnitude = abs(command);
    uint32_t duty = MOTOR_PWM_MIN + magnitude * (max_duty - MOTOR_PWM_MIN) / 100;
    uint32_t active_channel = command > 0 ? forward_channel : reverse_channel;
    uint32_t inactive_channel = command > 0 ? reverse_channel : forward_channel;
    __HAL_TIM_SET_COMPARE(timer, inactive_channel, 0);
    __HAL_TIM_SET_COMPARE(timer, active_channel, duty);
}

// 车头方向为正。实车右转测试确认右轮 TIM3_CH1 驱动向前。
void Motor_Move(int l, int r)
{
    Motor_SetWheel(&htim4, TIM_CHANNEL_4, TIM_CHANNEL_3, l, MOTOR_PWM_MAX);
    Motor_SetWheel(&htim3, TIM_CHANNEL_1, TIM_CHANNEL_2, r, MOTOR_PWM_MAX);
}

static void Motor_Turn(int command)
{
    Motor_SetWheel(&htim4, TIM_CHANNEL_4, TIM_CHANNEL_3, command, MOTOR_TURN_PWM_MAX);
    Motor_SetWheel(&htim3, TIM_CHANNEL_1, TIM_CHANNEL_2, -command, MOTOR_TURN_PWM_MAX);
}

//电机刹车
void Motor_Brake()
{
	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2,90);
	__HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3,90);
	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1,90);
	__HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_4,90);
}

//编码器获取两次循环读数的差值
int Encoder_GetDelta(int now, int *last)
{
    int delta = now - *last;

    if(delta > TIMER_MAX / 2)
    {
        delta -= (TIMER_MAX + 1);
    }
    else if(delta < -TIMER_MAX / 2)
    {
        delta += (TIMER_MAX + 1);
    }

    *last = now;
    return delta;
}

//编码器更新函数
//count_L, count_R, speed_L, speed_R
void Encoder_Update()
{
	count_L = __HAL_TIM_GET_COUNTER(&htim1);
	count_R = __HAL_TIM_GET_COUNTER(&htim2);
	// 地面向前手推时 TIM1 加计数、TIM2 减计数。
	speed_L = Encoder_GetDelta(count_L, &last_count_L);
	speed_R = -Encoder_GetDelta(count_R, &last_count_R);
	float left_speed = speed_L * (DIST_PER_TICK_L / SPEED_REFERENCE_DIST_PER_TICK);
	float right_speed = speed_R * (DIST_PER_TICK_R / SPEED_REFERENCE_DIST_PER_TICK);
	speed_L_f = SPEED_ALPHA * left_speed + (1.0f - SPEED_ALPHA) * speed_L_f;
	speed_R_f = SPEED_ALPHA * right_speed + (1.0f - SPEED_ALPHA) * speed_R_f;
}

//PID初始化
void PID_Init(PID *pid, float p, float i, float d, float maxI, float maxOut)
{
    pid->kp = p;
    pid->ki = i;
    pid->kd = d;
    pid->maxIntegral = maxI;
    pid->maxOutput = maxOut;
}

//位置式PID计算更新
void PID_Calc(PID *pid, int reference, int feedback)
{

    pid->lastError = pid->error;
    pid->error = reference - feedback;

    float dout = (pid->error - pid->lastError) * pid->kd;

    float pout = pid->error * pid->kp;

    pid->integral += pid->error * pid->ki;

    if(pid->integral > pid->maxIntegral) pid->integral = pid->maxIntegral;
    else if(pid->integral < -pid->maxIntegral) pid->integral = -pid->maxIntegral;

    pid->output = pout+dout + pid->integral;

    if(pid->output > pid->maxOutput) pid->output =   pid->maxOutput;
    else if(pid->output < -pid->maxOutput) pid->output = -pid->maxOutput;
}

//增量式PID计算更新
void PID_Calc2(PID *pid, float reference, float feedback)
{
    float e = reference - feedback;

    float du = pid->kp * (e - pid->lastError)
             + pid->ki * e
             + pid->kd * (e - 2.0f * pid->lastError + pid->prevError);

    pid->output += du;

    if(pid->output > pid->maxOutput) pid->output = pid->maxOutput;
    if(pid->output < -pid->maxOutput) pid->output = -pid->maxOutput;

    pid->prevError = pid->lastError;
    pid->lastError = e;
}

//PID全部清零
void PID_Reset(PID *pid)
{
    pid->error = 0.0f;
    pid->lastError = 0.0f;
    pid->prevError = 0.0f;
    pid->integral = 0.0f;
    pid->output = 0.0f;
}

//PID陀螺仪辅助前进 前进目标速度 实际左轮速度 实际右轮速度 目标沿的角度 实际角度
static void PID_Move_Gyro_WithAssist(PID *pid_yaw, PID *pid_speed_L, PID *pid_speed_R,
                                   int speed, float speed_L, float speed_R, float target_yaw,
                                   float current_yaw, int assist, int position_mode)
{
	const int in_position = position_mode != 0;
	int base_speed = speed * 40 / 100;		//此处需要用轮速进行PID计算，100占空比时对应的10ms一次循环的轮速大约是40

    float yaw_error = target_yaw - current_yaw;
    if (yaw_error > 180.0f) yaw_error -= 360.0f;
    if (yaw_error < -180.0f) yaw_error += 360.0f;

    PID_Calc(pid_yaw, 0.0f, yaw_error);

    float diff = pid_yaw->output;

    float diff_limit = base_speed * 0.6f;

    if(diff_limit < 3.0f) diff_limit = 3.0f;
    if(diff_limit > 15.0f) diff_limit = 15.0f;

    if (in_position)
    {
        // 小角度用有限的轮速差修正，角速度反馈用于压住摆头。
        yaw_error = remainderf(target_yaw - current_yaw, 360.0f);
        diff = -0.32f * yaw_error + 0.06f * filtered_gyro_z;
        diff_limit = 0.25f * base_speed;
    }

    if(diff > diff_limit) diff = diff_limit;
    if(diff < -diff_limit) diff = -diff_limit;

    float target_speed_L = base_speed - diff;
    float target_speed_R = base_speed + diff;
    if (!in_position)
    {
        target_speed_L = (int)target_speed_L;
        target_speed_R = (int)target_speed_R;
    }

    PID_Calc2(pid_speed_L, target_speed_L, speed_L);
    PID_Calc2(pid_speed_R, target_speed_R, speed_R);

    // 前进调速用减小驱动力来降速，避免超调时反向驱动车轮。
    if (speed > 0)
    {
        if (pid_speed_L->output < 0.0f) pid_speed_L->output = 0.0f;
        if (pid_speed_R->output < 0.0f) pid_speed_R->output = 0.0f;
    }

    int left_pwm  = (int)(pid_speed_L->output);
    int right_pwm = (int)(pid_speed_R->output);

    if(left_pwm > 100) left_pwm = 100;
    if(left_pwm < -100) left_pwm = -100;
    if(right_pwm > 100) right_pwm = 100;
    if(right_pwm < -100) right_pwm = -100;

    if(fabsf(yaw_error) < 1.0f)
    {
        yaw_error = 0.0f;
        pid_yaw->integral = 0.0f;
    }

    if (assist > 0)
    {
        if (target_speed_L > 0 && speed_L < target_speed_L && left_pwm < assist) left_pwm = assist;
        if (target_speed_R > 0 && speed_R < target_speed_R && right_pwm < assist) right_pwm = assist;
    }
    if ((position_mode == POSITION_RELATIVE_MODE || position_mode == POSITION_RETURN_MODE) && base_speed > 0)
    {
        // 起步时两轮克服静摩擦的时刻可能不同。轮速差反馈放在助力之后，
        // 这样助力不会盖住平衡修正，同时保留航向控制所要求的差速。
        float error = (target_speed_L - target_speed_R) - (speed_L - speed_R);
        int balance = clamp((int)(error * POSITION_WHEEL_SYNC_GAIN),
                            -POSITION_WHEEL_SYNC_MAX, POSITION_WHEEL_SYNC_MAX);
        left_pwm = clamp(left_pwm + balance, 0, 100);
        right_pwm = clamp(right_pwm - balance, 0, 100);
    }
    Motor_Move(left_pwm, right_pwm);
}

void PID_Move_Gyro(PID *pid_yaw, PID *pid_speed_L, PID *pid_speed_R, int speed,
                   int speed_L, int speed_R, float target_yaw, float current_yaw)
{
    PID_Move_Gyro_WithAssist(pid_yaw, pid_speed_L, pid_speed_R, speed,
                            speed_L, speed_R, target_yaw, current_yaw, 0, 0);
}

//PID陀螺仪绝对角度 目标转向角度 实际角度
void PID_Steer_Abs(PID *pid, float target_yaw, float current_yaw)
{
    float error = target_yaw - current_yaw;
    if (error > 180.0f) error -= 360.0f;
    if (error < -180.0f) error += 360.0f;

    PID_Calc(pid, 0.0f, error);

    if (fabsf(error) < 0.5f)
    {
        pid->integral = 0;
    }
    else
    {
    	Motor_Move(-(int)(pid->output), (int)(pid->output));
    }
}

//PID陀螺仪绝对角度 目标转向角度 实际角度 限速版
void PID_Steer_Abs2(PID *pid, int speed, float target_yaw, float current_yaw)
{
    float error = target_yaw - current_yaw;
    if (error > 180.0f) error -= 360.0f;
    if (error < -180.0f) error += 360.0f;

    PID_Calc(pid, 0.0f, error);

    if (fabsf(error) < 0.5f)
    {
        pid->integral = 0;
    }
    else
    {
        int out = (int)(pid->output);
        if(out > speed) out = speed;
        if(out < -speed) out = -speed;

    	Motor_Move(-out, out);
    }
}

static void Manual_Turn_Update(int speed, float angle, int relative, float heading)
{
    static uint32_t request;
    static uint32_t start_tick;
    static uint32_t progress_tick;
    static float progress_heading;
    static float previous_heading;
    static float remaining;
    static uint8_t finished = 1;
    static int turn_direction = 1;
    static int turn_assist;

    uint32_t now = osKernelGetTickCount();
    if (request != manual_turn_request)
    {
        request = manual_turn_request;
        start_tick = progress_tick = now;
        progress_heading = heading;
        previous_heading = heading;
        float turn = relative ? angle : remainderf(angle - heading, 360.0f);
        turn_direction = turn >= 0.0f ? 1 : -1;
        remaining = fabsf(turn);
        finished = relative && remaining > 180.0f;
        turn_assist = 0;
    }
    else if (!finished)
    {
        // 累计实际转角。跨过 0/360° 时只计两次采样间的角度变化。
        remaining -= turn_direction * remainderf(heading - previous_heading, 360.0f);
        previous_heading = heading;
    }

    if (turn_direction * remainderf(heading - progress_heading, 360.0f) >= MISSION_TURN_PROGRESS_DEG)
    {
        progress_heading = heading;
        progress_tick = now;
    }
    uint32_t no_progress_ms = now - progress_tick;
    float stop_lead = MANUAL_TURN_TOLERANCE_DEG +
                      fabsf(filtered_gyro_z) * MANUAL_TURN_COAST_TIME_S;
    if (stop_lead > MANUAL_TURN_STOP_LEAD_MAX_DEG)
        stop_lead = MANUAL_TURN_STOP_LEAD_MAX_DEG;
    if (speed <= 0 || remaining <= stop_lead ||
        no_progress_ms >= MISSION_TURN_STALL_MS || now - start_tick >= MANUAL_TURN_TIMEOUT_MS)
        finished = 1;

    if (finished)
    {
        Motor_Move(0, 0);
        return;
    }

    int limit = clamp(speed, 0, 100);
    if (no_progress_ms >= MANUAL_TURN_ASSIST_DELAY_MS)
    {
        uint32_t elapsed = no_progress_ms - MANUAL_TURN_ASSIST_DELAY_MS;
        int assist = MISSION_TURN_START_PER + (int)(elapsed / MISSION_TURN_STEP_MS) * MISSION_TURN_STEP_PER;
        assist = clamp(assist, 0, MISSION_TURN_MAX_PER);
        // 本次转向保留已经用到的助力，避免起转后掉回无法带动电机的输出。
        if (assist > turn_assist) turn_assist = assist;
    }
    if (turn_assist > limit) limit = turn_assist;
    // 起步加速按本次转向的持续时间计算，转角进展只刷新停转保护。
    int power = MISSION_TURN_START_PER + (int)((now - start_tick) / MISSION_TURN_STEP_MS) * MISSION_TURN_STEP_PER;
    int command = turn_direction * clamp(power, 0, limit);
    Motor_Turn(command);
}

//陀螺仪写入
static void MPU6500_WriteReg(I2C_HandleTypeDef *hi2c, uint8_t reg, uint8_t value)
{
    uint8_t data[2] = {reg, value};
    HAL_I2C_Master_Transmit(hi2c, MPU6500_I2C_ADDR, data, 2, MPU6500_IO_TIMEOUT_MS);
}

//陀螺仪读取
static uint8_t MPU6500_ReadReg(I2C_HandleTypeDef *hi2c, uint8_t reg)
{
    uint8_t value = 0;
    if (HAL_I2C_Mem_Read(hi2c, MPU6500_I2C_ADDR, reg, I2C_MEMADD_SIZE_8BIT,
                         &value, 1, MPU6500_IO_TIMEOUT_MS) != HAL_OK)
        return 0;
    return value;
}

//陀螺仪初始化 一次循环的时间
uint8_t MPU6500_Init(I2C_HandleTypeDef *hi2c, float loop_t)
{
    MPU6500_WriteReg(hi2c, PWR_MGMT_1, 0x00);
    HAL_Delay(100);
    MPU6500_WriteReg(hi2c, GYRO_CONFIG, 0x08);

    dt_gyro = loop_t;

    yaw_deg = 0.0f;
    filtered_gyro_z = 0.0f;

    return (MPU6500_ReadReg(hi2c, WHO_AM_I) == 0x70) ? 1 : 0;
}

//陀螺仪读取原始角速度 不使用DMA是因为100hz读取6字节性能消耗不大
static uint8_t MPU6500_ReadRawGyro(I2C_HandleTypeDef *hi2c, int16_t *gyro)
{
    uint8_t buf[6];

    if (HAL_I2C_Mem_Read(hi2c, MPU6500_I2C_ADDR, GYRO_XOUT_H, I2C_MEMADD_SIZE_8BIT,
                         buf, sizeof(buf), MPU6500_IO_TIMEOUT_MS) != HAL_OK)
        return 0;

    gyro[0] = (int16_t)((buf[0] << 8) | buf[1]);
    gyro[1] = (int16_t)((buf[2] << 8) | buf[3]);
    gyro[2] = (int16_t)((buf[4] << 8) | buf[5]);
    return 1;
}

//陀螺仪校准，取前600次作为校准从而减小零漂
void MPU6500_Calibrate(I2C_HandleTypeDef *hi2c, MPU6500_Calib *calib, uint16_t samples){
    int32_t gyro_sum[3] = {0};
    uint16_t valid_samples = 0;
    uint32_t previous_left = __HAL_TIM_GET_COUNTER(&htim1);
    uint32_t previous_right = __HAL_TIM_GET_COUNTER(&htim2);
    calib->valid = 0;

    for(uint16_t i = 0; i < samples; i++)
    {
        uint8_t read_ok = MPU6500_ReadRawGyro(hi2c, gyro_raw);
        uint32_t left = __HAL_TIM_GET_COUNTER(&htim1);
        uint32_t right = __HAL_TIM_GET_COUNTER(&htim2);
        // 车轮移动或陀螺仪转动时，重新收集连续静止样本。
        if (!read_ok || left != previous_left || right != previous_right ||
            abs(gyro_raw[0]) > MPU6500_CAL_MAX_RAW ||
            abs(gyro_raw[1]) > MPU6500_CAL_MAX_RAW ||
            abs(gyro_raw[2]) > MPU6500_CAL_MAX_RAW)
        {
            gyro_sum[0] = gyro_sum[1] = gyro_sum[2] = 0;
            valid_samples = 0;
        }
        else
        {
            gyro_sum[0] += gyro_raw[0];
            gyro_sum[1] += gyro_raw[1];
            gyro_sum[2] += gyro_raw[2];
            valid_samples++;
        }
        previous_left = left;
        previous_right = right;

        HAL_Delay(5);
    }

    if (valid_samples >= MPU6500_CAL_MIN_SAMPLES)
    {
        calib->gyro_bias[0] = (int16_t)(gyro_sum[0] / valid_samples);
        calib->gyro_bias[1] = (int16_t)(gyro_sum[1] / valid_samples);
        calib->gyro_bias[2] = (int16_t)(gyro_sum[2] / valid_samples);
        calib->valid = 1;
    }
}

//陀螺仪更新函数 初始为0度，顺时针从0到360度，跳变在执行时处理
//yaw_deg, yaw_int, yaw_dec
uint8_t MPU6500_YawUpdate(I2C_HandleTypeDef *hi2c, const MPU6500_Calib *calib)
{
    if (!calib->valid || !MPU6500_ReadRawGyro(hi2c, gyro_raw))
        return 0;

    int16_t gyro_z = gyro_raw[2] - calib->gyro_bias[2];

    float gyro_z_dps = ((float)gyro_z / MPU6500_GYRO_LSB_PER_DPS) * GYRO_Z_GAIN;

    filtered_gyro_z = GYRO_ALPHA * gyro_z_dps + (1.0f - GYRO_ALPHA) * filtered_gyro_z;
    if (fabsf(filtered_gyro_z) < GYRO_Z_DEADBAND_DPS)
        filtered_gyro_z = 0.0f;

    yaw_deg += filtered_gyro_z * dt_gyro;

    if(yaw_deg > 360.0f) yaw_deg -= 360.0f;
    if(yaw_deg < 0.0f) yaw_deg += 360.0f;

    int temp_int = (int)yaw_deg;
    int temp_dec = (int)((yaw_deg - temp_int) * 100.0f);

    if(temp_dec < 0) temp_dec = -temp_dec;

    yaw_int = temp_int;
    yaw_dec = temp_dec;
    return 1;
}

//雷达初始化
void RPLIDAR_Init(void)
{
	HAL_UART_Receive_DMA(&huart4, uart4_rx_dma_buf, UART4_RX_BUF_LEN);
}

//雷达密实扫描启动 现在用的是密实模式
void RPLIDAR_Start_MS(void)
{
    uint8_t cmd[9] = {0xA5, 0x82, 0x05, 0x00, 0x00, 0x00, 0x00, 0x00, 0x22};
    HAL_Delay(100);
    HAL_UART_Transmit(&huart4, cmd, sizeof(cmd), 100);
    HAL_Delay(100);
}

//雷达停止
void RPLIDAR_Stop(void)
{
    uint8_t cmd[2] = {0xA5, 0x25};
    HAL_UART_Transmit(&huart4, cmd, sizeof(cmd), 100);
}

//按真实的一整圈累计测距，避免固定包数只覆盖雷达的一侧。
void LS_DataHandle(void)
{
    static float previous_angle = 0.0f;
    static uint16_t previous_ranges[LS_SAMPLED_POINTS];
    static uint8_t previous_ready = 0;
    static LaserPointTypeDef scan[LS_SCAN_POINTS];

    float angle = (((uint16_t)(uart4_rx_buf[3] & 0x7F) << 8) | uart4_rx_buf[2]) / 64.0f;
    if (angle >= 360.0f) return;
    if (previous_ready)
    {
        // Dense 距离属于上一包，在上一包与本包的起始角之间插值。
        float delta = angle - previous_angle;
        if (delta < 0.0f) delta += 360.0f;
        float angle_step = delta / LS_SAMPLED_POINTS;
        for (unsigned i = 0; i < LS_SAMPLED_POINTS; i++)
        {
            float sample_angle = previous_angle + angle_step * i;
            if (sample_angle >= 360.0f) sample_angle -= 360.0f;
            uint16_t raw_distance = previous_ranges[i];
            if (raw_distance < LS_MIN_MAP_RANGE_MM) continue;
            uint16_t distance = raw_distance > LS_RANGE_BIAS_MM + LS_MIN_MAP_RANGE_MM
                              ? raw_distance - LS_RANGE_BIAS_MM : LS_MIN_MAP_RANGE_MM;
            unsigned bin = (unsigned)(sample_angle / 2.0f + 0.5f) % RADAR_BINS;
            if (scan[bin].distance == 0U || distance < scan[bin].distance)
            {
                scan[bin].angle = (uint16_t)(bin * 200U);
                scan[bin].distance = distance;
            }
        }
        // 角度跨过零点时发布完整一圈；小幅乱序不算新的扫描。
        if (angle + 180.0f < previous_angle)
        {
            memcpy(ax_ls_point, scan, sizeof(ax_ls_point));
            radar_scan_number++;
            memset(scan, 0, sizeof(scan));
        }
    }

    for (unsigned i = 0; i < LS_SAMPLED_POINTS; i++)
    {
        // Dense 帧的 40 个 uint16_t 距离紧接 4 字节帧头，全部参与识别。
        unsigned offset = 4U + i * 2U;
        previous_ranges[i] = (uint16_t)uart4_rx_buf[offset] |
                             ((uint16_t)uart4_rx_buf[offset + 1U] << 8);
    }
    previous_angle = angle;
    previous_ready = 1;
}

//雷达处理整个帧的内容，检验帧头或调用内容处理函数
void LS_ParseByte(uint8_t Res)
{
    uint8_t temp;

    if (uart4_rx_con < 3)
    {
        if(uart4_rx_con == 0)
        {
            if((Res>>4) == LS_HEADER1)
            {
                uart4_rx_buf[uart4_rx_con] = Res;
                uart4_rx_con = 1;
            }
        }
        else if(uart4_rx_con == 1)
        {
            if((Res>>4) == LS_HEADER2)
            {
                uart4_rx_buf[uart4_rx_con] = Res;
                uart4_rx_con = 2;
            }
            else
            {
                uart4_rx_con = 0;
            }
        }
        else
        {
            uart4_rx_buf[uart4_rx_con] = Res;
            uart4_rx_con = 3;
            uart4_rx_chksum = Res;
        }
    }
    else
    {
        if(uart4_rx_con < (LS_F_LEN-1))
        {
            uart4_rx_buf[uart4_rx_con] = Res;
            uart4_rx_chksum ^= Res;
            uart4_rx_con++;
        }
        else
        {
            uart4_rx_buf[uart4_rx_con] = Res;
            uart4_rx_chksum ^= Res;
            uart4_rx_con = 0;

            temp = ((uint8_t)(uart4_rx_buf[1]<<4)) + (uint8_t)(uart4_rx_buf[0]&0x0F);

            if(uart4_rx_chksum == temp)
            {
                LS_DataHandle();
            }
        }
    }
}

// 按角度缓存测距值。Dense 距离直接以毫米表示，0 表示无效。
void AX_LASER_UpdateAngleMap(void)
{
    memset(angle_map, 0, sizeof(angle_map));
    for (unsigned i = 0; i < LS_SCAN_POINTS; i++)
    {
        if (ax_ls_point[i].distance == 0U) continue;
        unsigned angle_deg = (ax_ls_point[i].angle + 50U) / 100U;
        if (angle_deg >= 360U) angle_deg -= 360U;
        angle_map[angle_deg] = ax_ls_point[i].distance;
    }
}

//雷达数据更新函数
void AX_LASER_Update(void)
{
    static uint16_t old_pos = 0;
    uint16_t pos;

    pos = UART4_RX_BUF_LEN - __HAL_DMA_GET_COUNTER(huart4.hdmarx);

    while(old_pos != pos)
    {
        uint8_t Res = uart4_rx_dma_buf[old_pos];

        LS_ParseByte(Res);

        old_pos++;
        if(old_pos >= UART4_RX_BUF_LEN) old_pos = 0;
    }

    AX_LASER_UpdateAngleMap();
}

//蓝牙控制更新函数
void BLE_DataHandle(uint8_t *data)
{
    char *endptr1, *endptr2, *endptr3, *endptr4;

    data[sizeof(bleData) - 1] = '\0';

    if (strlen((char *)data) == 0) return;

    int val1 = strtol((char *)data, &endptr1, 10);
    if (endptr1 == (char *)data || !isspace((unsigned char)*endptr1)) return;

    int val2 = strtol(endptr1, &endptr2, 10);
    if (endptr2 == endptr1 || !isspace((unsigned char)*endptr2)) return;

    int val3 = strtof(endptr2, &endptr3);
    if (endptr3 == endptr2 || !isspace((unsigned char)*endptr3)) return;

    int val4 = strtol(endptr3, &endptr4, 10);
    if (endptr4 == endptr3) return;

    if (val1 < 0 || val1 > 10) return;
    if (val2 < -10000 || val2 > 10000) return;
    if (val3 < -10000 || val3 > 10000) return;
    if (val4 < -10000 || val4 > 10000) return;
    if (val1 == POSITION_RETURN_MODE && (val3 != 0 || val4 != 0)) return;

    if (val1 == 7)
    {
        uint32_t now = osKernelGetTickCount();
        if (ble_val1 == MISSION_MODE && val4 == ble_val4 && now - mission_lease_tick < MISSION_LEASE_MS)
        {
            mission_lease_tick = now;
            mission_lease_seen = 1;
        }
    }
    else
    {
        if (val1 == MISSION_MODE && (ble_val1 != MISSION_MODE || val4 != ble_val4))
        {
            mission_lease_tick = osKernelGetTickCount();
            mission_lease_seen = 0;
        }
        ble_val1 = val1;
        ble_val2 = val2;
        ble_val3 = val3;
        ble_val4 = val4;
        if (val1 == 2) ++manual_turn_request;
        if (Position_IsMoveMode(val1)) ++position_request;
    }

    memset(bleData, 0, sizeof(bleData));
}

//里程计初始化 一次循环的时间
void Odom_Init(float loop_t)
{
	dt_odom = loop_t;
}

//纯编码器里程计更新函数
//odom_x, odom_y, odom_deg, odom_int, odom_dec
void Odom_Update(int speed_L, int speed_R)
{
    float dL = speed_L * DIST_PER_TICK_L;
    float dR = speed_R * DIST_PER_TICK_R;

    float d_center = (dL + dR) / 2.0f;
    float d_theta  = (dR - dL) / WHEEL_BASE;

    odom_theta += d_theta;

    if (odom_theta > M_PI)       odom_theta -= 2.0f * M_PI;
    else if (odom_theta < -M_PI) odom_theta += 2.0f * M_PI;

    odom_cx += d_center * cosf(odom_theta);
    odom_cy += d_center * sinf(odom_theta);

    odom_x = (int)(-odom_cy * 1000);
    odom_y = (int)(odom_cx * 1000);

    odom_deg = odom_theta * 180.0f / 3.14159265358979f;

    odom_deg = -odom_deg;

    if (odom_deg > 360.0f)    odom_deg -= 360.0f;
    else if (odom_deg < 0.0f) odom_deg += 360.0f;

    int temp_int = (int)odom_deg;
    int temp_dec = (int)((odom_deg - temp_int) * 100.0f);

    if(temp_dec < 0) temp_dec = -temp_dec;

    odom_int = temp_int;
    odom_dec = temp_dec;
}

//陀螺仪+编码器里程计更新函数
//odom_x, odom_y, fused_deg, odom_int, odom_dec
void Odom_Fusion_Update(int speed_L, int speed_R, float gyro_z_dps, uint8_t gyro_valid)
{
    float dL = speed_L * DIST_PER_TICK_L;
    float dR = speed_R * DIST_PER_TICK_R;
    float d_center = (dL + dR) / 2.0f;
    // 融合角度以顺时针为正，左轮前进、右轮后退时角度增加。
    float d_theta_enc = (dL - dR) / WHEEL_BASE;

    float gyro_z_rads = gyro_z_dps * (3.14159265358979f / 180.0f);
    float d_theta_gyro = gyro_z_rads * dt_odom;
    float theta_pred = fused_theta + d_theta_gyro;
    float theta_enc = fused_theta + d_theta_enc;
    fused_theta = gyro_valid ? FUSE_ALPHA * theta_pred + (1.0f - FUSE_ALPHA) * theta_enc : theta_enc;

    if (fused_theta > M_PI) fused_theta -= 2.0f * M_PI;
    if (fused_theta < -M_PI) fused_theta += 2.0f * M_PI;

    odom_cx += d_center * cosf(fused_theta);
    odom_cy += d_center * sinf(fused_theta);

    odom_x = (int)(odom_cy * 1000);
    odom_y = (int)(odom_cx * 1000);

    fused_deg = fused_theta * 180.0f / 3.14159265358979f;

    if (fused_deg > 360.0f) fused_deg -= 360.0f;
    if (fused_deg < 0.0f) fused_deg += 360.0f;

    odom_int = (int)fused_deg;
    odom_dec = (int)((fused_deg - odom_int) * 100.0f);
}

static int Mission_FrontNear(void)
{
    return map_front_mm && map_front_mm < MISSION_FRONT_STOP_MM;
}

// 回程先原地对准。计时分别用于加速、无进展保护，以及停转后确认航向。
// 返回 1 表示可以直行，0 表示还在对准，-1 表示本次不能对准。
static int Position_ReturnAlign(int reset, float error, float heading)
{
    static uint32_t started, ramp_tick, progress_tick, settle_tick;
    static float progress_heading;
    static unsigned trims;
    static int direction;
    static uint8_t settling;
    uint32_t now = osKernelGetTickCount();

    if (reset)
    {
        started = ramp_tick = progress_tick = now;
        progress_heading = heading;
        direction = error >= 0.0f ? 1 : -1;
        settling = 0;
        trims = 0;
    }

    if (now - started >= RETURN_ALIGN_TIMEOUT_MS) return -1;
    if (settling)
    {
        Motor_Move(0, 0);
        if (now - settle_tick < RETURN_ALIGN_SETTLE_MS || fabsf(filtered_gyro_z) > RETURN_ALIGN_SETTLE_DPS)
            return 0;
        if (fabsf(error) <= RETURN_ALIGN_TOL_DEG) return 1;
        if (trims >= RETURN_ALIGN_MAX_TRIMS) return -1;

        ++trims;
        settling = 0;
        ramp_tick = progress_tick = now;
        progress_heading = heading;
        direction = error >= 0.0f ? 1 : -1;
    }

    // 接近 180° 时保持选定的掉头方向，即使角度回绕到另一侧。
    float remaining = direction * error;
    if (remaining < -90.0f) remaining += 360.0f;
    float projected_rate = fmaxf(0.0f, direction * filtered_gyro_z);
    float coast_time = trims ? 0.10f : MANUAL_TURN_COAST_TIME_S;
    float lead = fminf(MANUAL_TURN_STOP_LEAD_MAX_DEG,
                       RETURN_ALIGN_TOL_DEG + projected_rate * coast_time);
    if (remaining <= lead)
    {
        settling = 1;
        settle_tick = now;
        Motor_Move(0, 0);
        return 0;
    }

    if (direction * remainderf(heading - progress_heading, 360.0f) >= POSITION_PROGRESS_DEG)
    {
        progress_heading = heading;
        progress_tick = now;
    }
    if (now - progress_tick >= POSITION_STALL_MS) return -1;

    int limit = trims ? RETURN_ALIGN_TRIM_POWER : MISSION_TURN_MAX_PER;
    if (!trims && remaining < MISSION_TURN_SLOW_DEG)
        limit = MISSION_TURN_SLOW_MIN_PER + (int)(remaining *
            (MISSION_TURN_MAX_PER - MISSION_TURN_SLOW_MIN_PER) / MISSION_TURN_SLOW_DEG);
    // 加速按这次掉头持续时间计算，角度进展只刷新停转保护。
    int power = MISSION_TURN_START_PER + (int)((now - ramp_tick) / MISSION_TURN_STEP_MS) * MISSION_TURN_STEP_PER;
    Motor_Turn(direction * clamp(power, MISSION_TURN_START_PER, limit));
    return 0;
}

//走到对应里程计位置 前进目标速度 X坐标 Y坐标
void Odom_Move(int per, float tar_x, float tar_y)
{
    static float last_tar_x = 0.0f;
    static float last_tar_y = 0.0f;
    static uint8_t has_last_target = 0;

    static uint8_t last_branch = ODOM_BRANCH_NONE;

    static int turn_ramp_power = ODOM_RAMP_START_PER;
    static int move_ramp_power = ODOM_RAMP_START_PER;

    static int turn_ramp_tick = 0;
    static int move_ramp_tick = 0;
    static uint32_t last_turn_tick = 0;
    static uint32_t turn_start_tick = 0;
    static uint32_t turn_progress_tick = 0;
    static float turn_progress_heading = 0.0f;
    static int mission_turn_direction = 0;

    static int pre_turn_decel_power = 0;
    static int pre_turn_decel_tick = 0;

    static int last_move_cmd_power = 0;
    static uint32_t last_position_request;
    static uint32_t position_progress_tick;
    static float position_best_dist;
    static float position_best_angle;
    static float position_axis_x;
    static float position_axis_y;
    static float relative_target_x;
    static float relative_target_y;
    static int relative_start_x;
    static int relative_start_y;
    static uint8_t relative_start_valid;
    static uint8_t position_finished;
    static uint8_t return_aligned;
    static int position_assist;

    const int mode = ble_val1;
    const int in_position = Position_IsMoveMode(mode);
    const int new_position = in_position && position_request != last_position_request;
    if (mode == POSITION_RELATIVE_MODE)
    {
        if (new_position)
        {
            // 第一拍把车体右向/前向位移换成世界坐标，后续保持同一个终点。
            int x = odom_x;
            int y = odom_y;
            float yaw = fused_deg * 0.0174532925f;
            float c = cosf(yaw);
            float s = sinf(yaw);
            if (per > 0 && (tar_x != 0.0f || tar_y != 0.0f))
            {
                relative_start_x = x;
                relative_start_y = y;
                relative_start_valid = 1;
            }
            relative_target_x = x + tar_x * c + tar_y * s;
            relative_target_y = y - tar_x * s + tar_y * c;
        }
        tar_x = relative_target_x;
        tar_y = relative_target_y;
    }
    else if (mode == POSITION_RETURN_MODE)
    {
        if (!relative_start_valid)
        {
            Motor_Move(0, 0);
            return;
        }
        tar_x = relative_start_x;
        tar_y = relative_start_y;
    }
    if (new_position)
    {
        last_position_request = position_request;
        position_finished = 0;
        return_aligned = 0;
        has_last_target = 0;

        float dx = tar_x - odom_x;
        float dy = tar_y - odom_y;
        float length = hypotf(dx, dy);
        position_axis_x = length > 0.0f ? dx / length : 0.0f;
        position_axis_y = length > 0.0f ? dy / length : 0.0f;
    }
    if (in_position && position_finished)
    {
        Motor_Move(0, 0);
        return;
    }

    if(per < 0)
        per = 0;

    if(per > 100)
        per = 100;

    // 提高低速定点指令的目标轮速，速度参数 40 以上沿用原换算。
    if (in_position && per < 40) per = clamp(per * 3 / 2, 0, 40);

    if(per == 0)
    {
        PID_Reset(&pid_steer_yaw);
        PID_Reset(&pid_move_yaw);
        PID_Reset(&pid_move_L);
        PID_Reset(&pid_move_R);

        Motor_Brake();

        has_last_target = 0;
        last_branch = ODOM_BRANCH_NONE;
        mission_turn_direction = 0;

        turn_ramp_power = 0;
        move_ramp_power = 0;
        turn_ramp_tick = 0;
        move_ramp_tick = 0;

        pre_turn_decel_power = 0;
        pre_turn_decel_tick = 0;
        last_move_cmd_power = 0;

        return;
    }

    float target_dx = tar_x - last_tar_x;
    float target_dy = tar_y - last_tar_y;
    float target_shift = sqrtf(target_dx * target_dx + target_dy * target_dy);

    uint8_t target_changed = 0;

    if(!has_last_target)
    {
        target_changed = 1;
    }
    else
    {
        float old_dx = last_tar_x - odom_x;
        float old_dy = last_tar_y - odom_y;

        float new_dx = tar_x - odom_x;
        float new_dy = tar_y - odom_y;

        float old_dist = sqrtf(old_dx * old_dx + old_dy * old_dy);
        float new_dist = sqrtf(new_dx * new_dx + new_dy * new_dy);

        float target_angle_diff = 0.0f;

        if(old_dist > 1.0f && new_dist > 1.0f)
        {
            float old_deg = atan2f(old_dx, old_dy) * 180.0f / 3.14159265358979f;
            float new_deg = atan2f(new_dx, new_dy) * 180.0f / 3.14159265358979f;

            target_angle_diff = new_deg - old_deg;

            if (target_angle_diff > 180.0f) target_angle_diff -= 360.0f;
            if (target_angle_diff < -180.0f) target_angle_diff += 360.0f;
        }

        if(target_shift > ODOM_TARGET_CHANGE_MM && fabsf(target_angle_diff) > ODOM_TARGET_CHANGE_DEG)
        {
            target_changed = 1;
        }
    }

    if(target_changed)
    {
        last_tar_x = tar_x;
        last_tar_y = tar_y;
        has_last_target = 1;

        last_branch = ODOM_BRANCH_NONE;
        mission_turn_direction = 0;

        turn_ramp_power = ODOM_RAMP_START_PER;
        move_ramp_power = ODOM_RAMP_START_PER;
        turn_ramp_tick = 0;
        move_ramp_tick = 0;

        pre_turn_decel_power = 0;
        pre_turn_decel_tick = 0;
        last_move_cmd_power = 0;

        PID_Reset(&pid_steer_yaw);
        PID_Reset(&pid_move_yaw);
        PID_Reset(&pid_move_L);
        PID_Reset(&pid_move_R);
    }

    float dx = tar_x - odom_x;
    float dy = tar_y - odom_y;
    float dist = sqrtf(dx * dx + dy * dy);

    float tar_deg_pos = atan2f(dx, dy) * 180.0f / 3.14159265358979f;

    if (in_position)
    {
        // 用起点到终点的直线作为参考，按沿线余量减速和停车。
        // 横向误差沿途修正，避免临近终点时突然朝侧面转向。
        dist = dx * position_axis_x + dy * position_axis_y;
        float lateral_error = dx * position_axis_y - dy * position_axis_x;
        float lookahead = mode == POSITION_RETURN_MODE ? RETURN_LOOKAHEAD_MM : POSITION_LOOKAHEAD_MM;
        float correction_limit = mode == POSITION_RETURN_MODE ? RETURN_MAX_CORRECTION_DEG : POSITION_MAX_CORRECTION;
        float correction = atan2f(lateral_error, lookahead) * 57.29578f;
        correction = fmaxf(-correction_limit, fminf(correction_limit, correction));
        tar_deg_pos = atan2f(position_axis_x, position_axis_y) * 57.29578f + correction;
    }

    float heading = fused_deg;
    float diff_ang = tar_deg_pos - heading;
    if(diff_ang > 180.0f) diff_ang -= 360.0f;
    else if(diff_ang < -180.0f) diff_ang += 360.0f;
    if (in_position) diff_ang = remainderf(tar_deg_pos - heading, 360.0f);

    if(dist <= DIST_TOLERANCE)
    {
        if (in_position) position_finished = 1;
        PID_Reset(&pid_steer_yaw);
        PID_Reset(&pid_move_yaw);
        PID_Reset(&pid_move_L);
        PID_Reset(&pid_move_R);

        Motor_Brake();

        last_branch = ODOM_BRANCH_NONE;

        turn_ramp_power = ODOM_RAMP_START_PER;
        move_ramp_power = ODOM_RAMP_START_PER;
        turn_ramp_tick = 0;
        move_ramp_tick = 0;

        pre_turn_decel_power = 0;
        pre_turn_decel_tick = 0;
        last_move_cmd_power = 0;

        return;
    }

    if (mode == POSITION_RETURN_MODE && !return_aligned)
    {
        int alignment = Position_ReturnAlign(new_position, diff_ang, heading);
        if (alignment <= 0)
        {
            if (alignment < 0)
            {
                position_finished = 1;
                Motor_Move(0, 0);
            }
            return;
        }
        return_aligned = 1;
        position_best_dist = dist;
        position_best_angle = fabsf(diff_ang);
        position_progress_tick = osKernelGetTickCount();
    }

    const int in_mission = ble_val1 == MISSION_MODE;
    const int front_near = in_mission && Mission_FrontNear();
    uint32_t position_wait_ms = 0;
    if (in_position)
    {
        uint32_t now = osKernelGetTickCount();
        float angle = fabsf(diff_ang);
        if (new_position || dist <= position_best_dist - POSITION_PROGRESS_MM ||
            (last_branch == ODOM_BRANCH_TURN && angle <= position_best_angle - POSITION_PROGRESS_DEG))
        {
            position_best_dist = dist;
            position_best_angle = angle;
            position_progress_tick = now;
        }
        position_wait_ms = now - position_progress_tick;
        if (position_wait_ms >= POSITION_STALL_MS)
        {
            position_finished = 1;
            Motor_Move(0, 0);
            return;
        }
    }
    if(last_branch == ODOM_BRANCH_PRE_TURN)
    {
        if (front_near) pre_turn_decel_power = 0;
        pre_turn_decel_tick++;

        if(pre_turn_decel_tick >= ODOM_DECEL_STEP_TICKS)
        {
            pre_turn_decel_tick = 0;

            if(pre_turn_decel_power > 0)
            {
                pre_turn_decel_power -= ODOM_DECEL_STEP_PER;

                if(pre_turn_decel_power < 0)
                    pre_turn_decel_power = 0;
            }
        }

        if(pre_turn_decel_power > 0)
        {
            PID_Move_Gyro(&pid_move_yaw, &pid_move_L, &pid_move_R, pre_turn_decel_power, speed_L_f, speed_R_f, fused_deg, fused_deg);

            last_move_cmd_power = pre_turn_decel_power;
            return;
        }
        else
        {
            PID_Reset(&pid_move_yaw);
            PID_Reset(&pid_move_L);
            PID_Reset(&pid_move_R);

            Motor_Brake();

            last_branch = ODOM_BRANCH_NONE;
            pre_turn_decel_tick = 0;
            last_move_cmd_power = 0;
        }
    }

    float turn_threshold = TURN_THRESHOLD;
    if (in_mission)
        turn_threshold = last_branch == ODOM_BRANCH_MOVE ? MISSION_REALIGN_DEG : MISSION_ALIGN_DEG;
    if (in_position)
    {
        turn_threshold = POSITION_ALIGN_DEG;
        if (last_branch == ODOM_BRANCH_MOVE) turn_threshold = POSITION_REALIGN_DEG;
        if (last_branch == ODOM_BRANCH_TURN) turn_threshold = POSITION_TURN_RESUME_DEG;
    }
    // 到角度后允许少量惯性过冲，先直行修正，避免立即反转并原地摆头。
    const int mission_turn_overshot = in_mission && last_branch == ODOM_BRANCH_TURN &&
        mission_turn_direction != 0 && diff_ang * mission_turn_direction < 0.0f &&
        fabsf(diff_ang) <= MISSION_REALIGN_DEG;
    if(fabsf(diff_ang) > turn_threshold && !mission_turn_overshot)
    {
        if(last_branch == ODOM_BRANCH_MOVE && !front_near)
        {
            last_branch = ODOM_BRANCH_PRE_TURN;

            if(last_move_cmd_power > 0)
                pre_turn_decel_power = last_move_cmd_power;
            else
                pre_turn_decel_power = move_ramp_power;

            if(pre_turn_decel_power > per)
                pre_turn_decel_power = per;

            if(pre_turn_decel_power < 0)
                pre_turn_decel_power = 0;

            pre_turn_decel_tick = 0;

            PID_Reset(&pid_move_yaw);
            PID_Reset(&pid_move_L);
            PID_Reset(&pid_move_R);

            return;
        }

        uint8_t starting_turn = last_branch != ODOM_BRANCH_TURN;
        if (starting_turn)
        {
            turn_ramp_power = ODOM_RAMP_START_PER;
            turn_ramp_tick = 0;
            PID_Reset(&pid_steer_yaw);
        }
        last_branch = ODOM_BRANCH_TURN;

        if (in_mission)
        {
            // 转向起步直接控制电机，直到朝目标方向转过可测的角度。
            uint32_t now = osKernelGetTickCount();
            int direction = diff_ang > 0.0f ? 1 : -1;
            if (starting_turn) mission_turn_direction = direction;
            if (starting_turn || now - last_turn_tick > MISSION_TURN_SAMPLE_GAP_MS)
            {
                turn_start_tick = now;
                turn_progress_heading = heading;
                turn_progress_tick = now;
            }
            if (direction * remainderf(heading - turn_progress_heading, 360.0f) >= MISSION_TURN_PROGRESS_DEG)
            {
                turn_progress_heading = heading;
                turn_progress_tick = now;
            }
            last_turn_tick = now;
            uint32_t no_progress_ms = now - turn_progress_tick;
            if (no_progress_ms >= MISSION_TURN_STALL_MS)
            {
                mission.turn_stalled = 1;
                mission.active = 0;
                nav_target_valid = 0;
                last_branch = ODOM_BRANCH_NONE;
                Motor_Move(0, 0);
                return;
            }

            uint32_t ramp_ms = now - turn_start_tick;
            if (ramp_ms > MISSION_TURN_STALL_MS) ramp_ms = MISSION_TURN_STALL_MS;
            int power = MISSION_TURN_START_PER + (int)(ramp_ms / MISSION_TURN_STEP_MS) * MISSION_TURN_STEP_PER;
            int limit = MISSION_TURN_MAX_PER;
            if (fabsf(diff_ang) < MISSION_TURN_SLOW_DEG)
                limit = MISSION_TURN_SLOW_MIN_PER + (int)(fabsf(diff_ang) *
                    (MISSION_TURN_MAX_PER - MISSION_TURN_SLOW_MIN_PER) / MISSION_TURN_SLOW_DEG);
            int command = direction * clamp(power, MISSION_TURN_START_PER, limit);
            Motor_Turn(command);
        }
        else if (in_position)
        {
            int direction = diff_ang > 0.0f ? 1 : -1;
            int power = MISSION_TURN_START_PER +
                (int)(position_wait_ms / MISSION_TURN_STEP_MS) * MISSION_TURN_STEP_PER;
            Motor_Turn(direction * clamp(power, MISSION_TURN_START_PER, MISSION_TURN_MAX_PER));
        }
        else
        {
            int turn_limit = per < ODOM_STEER_PER_MAX ? per : ODOM_STEER_PER_MAX;
            turn_ramp_tick++;
            if (turn_ramp_tick >= ODOM_RAMP_STEP_TICKS)
            {
                turn_ramp_tick = 0;
                if (turn_ramp_power < turn_limit)
                    turn_ramp_power = clamp(turn_ramp_power + ODOM_RAMP_STEP_PER, 0, turn_limit);
            }
            int steer_power = clamp(turn_ramp_power, 0, turn_limit);
            PID_Steer_Abs2(&pid_steer_yaw, steer_power, tar_deg_pos, fused_deg);
        }

        last_move_cmd_power = 0;

        return;
    }

    if(dist > DIST_TOLERANCE)
    {
        if(last_branch != ODOM_BRANCH_MOVE)
        {
            position_assist = 0;
            move_ramp_power = ODOM_RAMP_START_PER;
            move_ramp_tick = 0;

            pre_turn_decel_power = 0;
            pre_turn_decel_tick = 0;

            PID_Reset(&pid_move_yaw);
            PID_Reset(&pid_move_L);
            PID_Reset(&pid_move_R);
        }

        last_branch = ODOM_BRANCH_MOVE;

        move_ramp_tick++;

        if(move_ramp_tick >= ODOM_RAMP_STEP_TICKS)
        {
            move_ramp_tick = 0;

            if(move_ramp_power < per)
            {
                move_ramp_power += ODOM_RAMP_STEP_PER;

                if(move_ramp_power > per)
                    move_ramp_power = per;
            }
        }

        float slow_dist = in_mission ? MISSION_SLOW_DIST_MM : per * ODOM_SLOW_K;
        if (in_position) slow_dist = POSITION_SLOW_DIST_MM;
        float slow_power;

        if(slow_dist <= 1.0f)
        {
            slow_power = per;
        }
        else if(dist >= slow_dist)
        {
            slow_power = per;
        }
        else
        {
            slow_power = per * dist / slow_dist;
        }

        int minimum = in_position ? POSITION_SLOW_MIN_PER : ODOM_MOVE_PER_MIN;
        if(slow_power < minimum)
            slow_power = minimum;

        float final_power = slow_power;

        if(final_power > move_ramp_power)
            final_power = move_ramp_power;

        if(final_power > per)
            final_power = per;

        if(final_power < 0.0f)
            final_power = 0.0f;

        if (in_position)
        {
            // 有进展后逐渐撤掉助力，避免到达采样点时直接降输出。
            position_assist = clamp(position_assist - 2, 0, POSITION_ASSIST_MAX);
            if (position_wait_ms >= POSITION_ASSIST_DELAY_MS)
            {
                unsigned steps = (position_wait_ms - POSITION_ASSIST_DELAY_MS) / POSITION_ASSIST_STEP_MS;
                int assist = clamp(POSITION_ASSIST_START + (int)steps * POSITION_ASSIST_STEP,
                                   0, POSITION_ASSIST_MAX);
                if (assist > position_assist) position_assist = assist;
            }
            PID_Move_Gyro_WithAssist(&pid_move_yaw, &pid_move_L, &pid_move_R, (int)final_power,
                                     speed_L_f, speed_R_f, tar_deg_pos, fused_deg, position_assist,
                                     mode);
        }
        else
            PID_Move_Gyro(&pid_move_yaw, &pid_move_L, &pid_move_R, (int)final_power,
                          speed_L_f, speed_R_f, tar_deg_pos, fused_deg);

        last_move_cmd_power = (int)final_power;

        return;
    }

    Motor_Brake();
}

//以下是SLAM工具函数

//二分函数
static inline int div_floor(int a, int b)
{
    if(a >= 0)
        return a / b;
    else
        return - ((-a + b - 1) / b);
}

//X毫米坐标转为格坐标
static inline int WorldToMapX(int x_mm)
{
    return MAP_ORIGIN_X + div_floor(x_mm + MAP_RES_MM / 2, MAP_RES_MM);
}

//Y毫米坐标转为格坐标
static inline int WorldToMapY(int y_mm)
{
    return MAP_ORIGIN_Y + div_floor(y_mm + MAP_RES_MM / 2, MAP_RES_MM);
}

//X格坐标转为毫米坐标
static inline int MapToWorldX(int mx)
{
    return (mx - MAP_ORIGIN_X) * MAP_RES_MM;
}

//Y格坐标转为毫米坐标
static inline int MapToWorldY(int my)
{
    return (my - MAP_ORIGIN_Y) * MAP_RES_MM;
}

//判断格坐标是否在地图范围内
static inline int InMap(int mx, int my)
{
    return (mx >= 0 && mx < MAP_W && my >= 0 && my < MAP_H);
}

static inline int MapBit(const uint8_t *bits, int x, int y)
{
    unsigned index = (unsigned)(y * MAP_W + x);
    return (bits[index / 8] >> (index % 8)) & 1U;
}

static inline void MapSetBit(uint8_t *bits, int x, int y)
{
    unsigned index = (unsigned)(y * MAP_W + x);
    bits[index / 8] |= 1U << (index % 8);
}

static inline int Mission_InBounds(int x, int y)
{
    return x >= mission.min_x && x <= mission.max_x &&
           y >= mission.min_y && y <= mission.max_y;
}

// 只使用新采集的测距，避免把上一圈的距离投影到新的车身位姿。
static unsigned OGM_Generate_PointCloud(const LaserPointTypeDef *points, size_t count)
{
    static uint16_t ranges[RADAR_BINS];
    unsigned valid = 0;
    memset(ranges, 0, sizeof(ranges));
    for (size_t i = 0; i < count; ++i)
    {
        if (points[i].distance < LS_MIN_MAP_RANGE_MM) continue;
        uint16_t distance = points[i].distance;
        unsigned bin = ((unsigned)points[i].angle + 100U) / 200U % RADAR_BINS;
        if (ranges[bin] == 0U || distance < ranges[bin])
        {
            if (ranges[bin] == 0U) ++valid;
            ranges[bin] = distance;
        }
    }
    for (unsigned bin = 0; bin < RADAR_BINS; ++bin)
    {
        float angle = bin * 0.034906585f;
        ogm_cloud[bin][0] = (int)(ranges[bin] * sinf(angle));
        ogm_cloud[bin][1] = (int)(ranges[bin] * cosf(angle));
    }
    return valid;
}

//OGM初始化 将所有格的内容设置为未知
void OGM_Init(void)
{
    for(int y = 0; y < MAP_H; y++)
    {
        for(int x = 0; x < MAP_W; x++)
        {
            ogm_score[x][y] = 0;
            ogm_map[x][y] = CELL_UNKNOWN;
            ogm_astar[x][y] = CELL_FREE;
        }
    }
}

//OGM叠加雷达小车坐标系和里程计世界坐标系
static inline void OGM_LocalToWorld(int xl, int yl, float yaw_deg, int ox, int oy, int *xw, int *yw)
{
    float yaw = yaw_deg * 0.0174532925f;
    float c = cosf(yaw);
    float s = sinf(yaw);

    float wx = ox + xl * c + yl * s;
    float wy = oy - xl * s + yl * c;

    *xw = (int)wx;
    *yw = (int)wy;
}

//OGM置信度最小值限幅
static inline void OGM_MarkFree(int x, int y)
{
    if(!InMap(x, y)) return;

    ogm_score[x][y] += OGM_FREE;

    if(ogm_score[x][y] < OGM_SCORE_MIN)
        ogm_score[x][y] = OGM_SCORE_MIN;
}

//OGM置信度最大值限幅
static inline void OGM_MarkOccupied(int x, int y)
{
    if(!InMap(x, y)) return;

    ogm_score[x][y] += OGM_OCC;

    if(ogm_score[x][y] > OGM_SCORE_MAX)
        ogm_score[x][y] = OGM_SCORE_MAX;
}

//OGM更新置信度
void OGM_UpdateCellState(int x, int y)
{
    if(!InMap(x, y)) return;

    if(ogm_score[x][y] >= OGM_OCC_TH)
    {
        ogm_map[x][y] = CELL_OCCUPIED;
    }
    else if(ogm_score[x][y] <= OGM_FREE_TH)
    {
        ogm_map[x][y] = CELL_FREE;
    }
    else
    {
        ogm_map[x][y] = CELL_UNKNOWN;
    }
}

// 一次扫描中每格只计一次，命中优先于射线穿过。
static uint8_t ogm_scan_free[MAP_FLAGS_BYTES];
static uint8_t ogm_scan_hit[MAP_FLAGS_BYTES];

// 雷达装在车身中心后方。落在椭圆车身内的近距回波来自车体或安装件，
// 不应在地图上形成障碍；额外 10 mm 覆盖安装位置和测距误差。
static int OGM_IsSelfReturn(int x, int y)
{
    const float half_width = ROBOT_WIDTH_MM / 2.0f + 10.0f;
    const float half_length = ROBOT_LENGTH_MM / 2.0f + 10.0f;
    float body_x = x / half_width;
    float body_y = (y - LIDAR_REAR_OFFSET_MM) / half_length;
    return body_x * body_x + body_y * body_y <= 1.0f;
}

// 单个角度格的回波不足以在 10 cm 地图上确认为墙。
// 邻近 4 度内至少还要有两个位置接近的点；距离越远，允许的间距越大。
// 只用于建图，原始雷达显示和前方停车测距仍保留全部回波。
static int OGM_HasNeighbourSupport(unsigned bin)
{
    int x = ogm_cloud[bin][0];
    int y = ogm_cloud[bin][1];
    int range = abs(x) > abs(y) ? abs(x) : abs(y);
    int max_gap = 160 + range / 25;
    if (max_gap > 750) max_gap = 750;
    int supporters = 0;

    for (int offset = -2; offset <= 2; ++offset)
    {
        if (offset == 0) continue;
        int neighbour = (int)bin + offset;
        if (neighbour < 0) neighbour += RADAR_BINS;
        if (neighbour >= RADAR_BINS) neighbour -= RADAR_BINS;
        int nx = ogm_cloud[neighbour][0];
        int ny = ogm_cloud[neighbour][1];
        if ((nx == 0 && ny == 0) || OGM_IsSelfReturn(nx, ny)) continue;
        int dx = nx - x;
        int dy = ny - y;
        if (abs(dx) > max_gap || abs(dy) > max_gap) continue;
        if (dx * dx + dy * dy <= max_gap * max_gap && ++supporters >= 2)
            return 1;
    }
    return 0;
}

static void OGM_RayCast(int x0, int y0, int x1, int y1)
{
    int dx = abs(x1 - x0);
    int dy = abs(y1 - y0);

    int sx = (x0 < x1) ? 1 : -1;
    int sy = (y0 < y1) ? 1 : -1;

    int err = dx - dy;

    int x = x0;
    int y = y0;

    while(1)
    {
        if(x == x1 && y == y1)
            break;

        if (!InMap(x, y)) return;
        MapSetBit(ogm_scan_free, x, y);

        int e2 = 2 * err;

        if(e2 > -dy)
        {
            err -= dy;
            x += sx;
        }
        if(e2 < dx)
        {
            err += dx;
            y += sy;
        }
    }

    if (InMap(x1, y1) && (x1 != x0 || y1 != y0)) MapSetBit(ogm_scan_hit, x1, y1);
}

//OGM更新函数
//ogm_map[x][y]
void OGM_Update(int robot_x_mm, int robot_y_mm, float robot_deg)
{
    int lidar_x_mm, lidar_y_mm;
    OGM_LocalToWorld(0, -LIDAR_REAR_OFFSET_MM, robot_deg,
                     robot_x_mm, robot_y_mm, &lidar_x_mm, &lidar_y_mm);
    int x0 = WorldToMapX(lidar_x_mm);
    int y0 = WorldToMapY(lidar_y_mm);

    if(!InMap(x0, y0))
        return;

    memset(ogm_scan_free, 0, sizeof(ogm_scan_free));
    memset(ogm_scan_hit, 0, sizeof(ogm_scan_hit));
    for (unsigned i = 0; i < RADAR_BINS; ++i)
    {
        int xl = ogm_cloud[i][0];
        int yl = ogm_cloud[i][1];

        if(xl == 0 && yl == 0)
            continue;

        if (OGM_IsSelfReturn(xl, yl) || !OGM_HasNeighbourSupport(i))
            continue;

        int xw, yw;
        OGM_LocalToWorld(xl, yl, robot_deg, lidar_x_mm, lidar_y_mm, &xw, &yw);

        int x1 = WorldToMapX(xw);
        int y1 = WorldToMapY(yw);

        OGM_RayCast(x0, y0, x1, y1);
    }
    for (int y = 0; y < MAP_H; ++y)
    {
        for (int x = 0; x < MAP_W; ++x)
        {
            if (MapBit(ogm_scan_hit, x, y)) OGM_MarkOccupied(x, y);
            else if (MapBit(ogm_scan_free, x, y)) OGM_MarkFree(x, y);
            else continue;
            OGM_UpdateCellState(x, y);
        }
    }
}

//以下是A星部分

//A星判断是否是occupied
static inline int AStar_IsRawObstacle(int x, int y)
{
    if(!InMap(x, y))
        return 1;

    if(ogm_map[x][y] == CELL_OCCUPIED)
        return 1;

    if(!mission_free_only && !astar_allow_unknown)
    {
        if(ogm_map[x][y] != CELL_FREE)
            return 1;
    }

    return 0;
}

//A星判断是否是occupied周围的膨胀半径内
static int AStar_IsBlockedInflated(int x, int y)
{
    if(!InMap(x, y))
        return 1;
    if (mission_free_only && (!Mission_InBounds(x, y) || ogm_map[x][y] != CELL_FREE))
        return 1;

    for(int dy = -ASTAR_INFLATE_RADIUS; dy <= ASTAR_INFLATE_RADIUS; dy++)
    {
        for(int dx = -ASTAR_INFLATE_RADIUS; dx <= ASTAR_INFLATE_RADIUS; dx++)
        {
            //if(dx * dx + dy * dy > ASTAR_INFLATE_RADIUS * ASTAR_INFLATE_RADIUS)
                //continue;

            int nx = x + dx;
            int ny = y + dy;

            if(!InMap(nx, ny))
                continue;

            if(AStar_IsRawObstacle(nx, ny))
                return 1;
        }
    }

    return 0;
}

//A星启发函数计算
static inline uint16_t AStar_Heuristic(int x, int y, int gx, int gy)
{
    int dx = x - gx;
    int dy = y - gy;

    if(dx < 0) dx = -dx;
    if(dy < 0) dy = -dy;

    return (uint16_t)((dx + dy) * ASTAR_COST_STRAIGHT);
}

//A星重新规划新路径时的清空路径
static void AStar_Clear(void)
{
    for(int y = 0; y < ASTAR_H; y++)
    {
        for(int x = 0; x < ASTAR_W; x++)
        {
            astar_g[x][y] = ASTAR_G_INF;
            astar_state[x][y] = ASTAR_STATE_NONE;
            astar_parent_dir[x][y] = -1;
        }
    }

    astar_open_count = 0;
    astar_path_len = 0;
}

//A星将坐标加入list
static int AStar_OpenPush(uint8_t x, uint8_t y)
{
    if(astar_open_count >= ASTAR_OPEN_MAX)
        return 0;

    astar_open[astar_open_count].x = x;
    astar_open[astar_open_count].y = y;
    astar_open_count++;

    astar_state[x][y] = ASTAR_STATE_OPEN;

    return 1;
}

//A星选最优节点加入list
static int AStar_OpenPopBest(int gx, int gy, AStarNode *out)
{
    if(astar_open_count == 0)
        return 0;

    uint16_t best_index = 0;
    uint32_t best_f = 0xFFFFFFFF;

    for(uint16_t i = 0; i < astar_open_count; i++)
    {
        int x = astar_open[i].x;
        int y = astar_open[i].y;

        uint32_t f = (uint32_t)astar_g[x][y] + AStar_Heuristic(x, y, gx, gy);

        if(f < best_f)
        {
            best_f = f;
            best_index = i;
        }
    }

    *out = astar_open[best_index];

    astar_open[best_index] = astar_open[astar_open_count - 1];
    astar_open_count--;

    return 1;
}

//A星回溯生成正向路径 并标记4邻域下的拐点
static int AStar_BuildCompressedWorldPath(int sx, int sy, int gx, int gy)
{
    int x = gx;
    int y = gy;

    uint16_t raw_len = 0;
    astar_raw_path_len = 0;

    // parent_dir 存的是：从父节点走到当前节点的方向
    // 方向定义在 AStar_FindPathMap() 里：
    // 0: +x
    // 1: -x
    // 2: +y
    // 3: -y
    const int dx4[4] = { 1, -1,  0,  0 };
    const int dy4[4] = { 0,  0,  1, -1 };

    while(!(x == sx && y == sy))
    {
        if(raw_len >= ASTAR_MAX_PATH)
            return 0;

        astar_raw_path[raw_len].x = (uint8_t)x;
        astar_raw_path[raw_len].y = (uint8_t)y;
        raw_len++;

        int dir = astar_parent_dir[x][y];

        if(dir < 0 || dir > 3)
            return 0;

        x -= dx4[dir];
        y -= dy4[dir];

        if(!InMap(x, y))
            return 0;
    }

    if(raw_len >= ASTAR_MAX_PATH)
        return 0;

    astar_raw_path[raw_len].x = (uint8_t)sx;
    astar_raw_path[raw_len].y = (uint8_t)sy;
    raw_len++;

    astar_raw_path_len = raw_len;

    astar_path_len = 0;

    if(raw_len == 0)
        return 0;

    AStarNode prev = astar_raw_path[raw_len - 1];

    astar_world_path[astar_path_len].x_mm = (int16_t)MapToWorldX(prev.x);
    astar_world_path[astar_path_len].y_mm = (int16_t)MapToWorldY(prev.y);
    astar_path_len++;

    int last_dx = 0;
    int last_dy = 0;

    for(int i = raw_len - 2; i >= 0; i--)
    {
        AStarNode cur = astar_raw_path[i];

        int step_dx = (int)cur.x - (int)prev.x;
        int step_dy = (int)cur.y - (int)prev.y;

        if(last_dx == 0 && last_dy == 0)
        {
            last_dx = step_dx;
            last_dy = step_dy;
        }
        else
        {
            // 方向发生变化，说明 prev 是转折点
            if(step_dx != last_dx || step_dy != last_dy)
            {
                if(astar_path_len >= ASTAR_MAX_PATH)
                    return 0;

                astar_world_path[astar_path_len].x_mm = (int16_t)MapToWorldX(prev.x);
                astar_world_path[astar_path_len].y_mm = (int16_t)MapToWorldY(prev.y);
                astar_path_len++;

                last_dx = step_dx;
                last_dy = step_dy;
            }
        }

        prev = cur;
    }

    if(astar_path_len >= ASTAR_MAX_PATH)
        return 0;

    astar_world_path[astar_path_len].x_mm = (int16_t)MapToWorldX(gx);
    astar_world_path[astar_path_len].y_mm = (int16_t)MapToWorldY(gy);
    astar_path_len++;

    return 1;
}

//寻找最近可走点 防止目标点卡在错误的墙里
int AStar_FindNearestFreeGoal(int gx, int gy, int *out_gx, int *out_gy)
{
    if(!InMap(gx, gy))
        return 0;

    if(!AStar_IsBlockedInflated(gx, gy))
    {
        *out_gx = gx;
        *out_gy = gy;
        return 1;
    }

    for(int r = 1; r <= NAV_GOAL_SEARCH_RADIUS; r++)
    {
        for(int dy = -r; dy <= r; dy++)
        {
            for(int dx = -r; dx <= r; dx++)
            {
                if(abs(dx) != r && abs(dy) != r)
                    continue;

                int nx = gx + dx;
                int ny = gy + dy;

                if(!InMap(nx, ny))
                    continue;

                if(!AStar_IsBlockedInflated(nx, ny))
                {
                    *out_gx = nx;
                    *out_gy = ny;
                    return 1;
                }
            }
        }
    }

    return 0;
}

//A星格坐标更新函数
int AStar_FindPathMap(int sx, int sy, int gx, int gy)
{
    if(!InMap(sx, sy) || !InMap(gx, gy))
        return 0;

    int final_gx = gx;
    int final_gy = gy;

    if(AStar_IsBlockedInflated(gx, gy))
    {
        return 0;
    }

    gx = final_gx;
    gy = final_gy;

    AStar_Clear();

    astar_g[sx][sy] = 0;

    if(!AStar_OpenPush((uint8_t)sx, (uint8_t)sy))
        return 0;

    const int dx4[4] = { 1, -1,  0,  0 };
    const int dy4[4] = { 0,  0,  1, -1 };

    while(astar_open_count > 0)
    {
        AStarNode current;

        if(!AStar_OpenPopBest(gx, gy, &current))
            return 0;

        int cx = current.x;
        int cy = current.y;

        astar_state[cx][cy] = ASTAR_STATE_CLOSED;

        if(cx == gx && cy == gy)
        {
            return AStar_BuildCompressedWorldPath(sx, sy, gx, gy);
        }

        for(int dir = 0; dir < 4; dir++)
        {
            int nx = cx + dx4[dir];
            int ny = cy + dy4[dir];

            if(!InMap(nx, ny))
                continue;

            if(astar_state[nx][ny] == ASTAR_STATE_CLOSED)
                continue;

            if(AStar_IsBlockedInflated(nx, ny))
                continue;

            uint16_t new_g = astar_g[cx][cy] + ASTAR_COST_STRAIGHT;

            if(astar_state[nx][ny] != ASTAR_STATE_OPEN)
            {
                astar_g[nx][ny] = new_g;
                astar_parent_dir[nx][ny] = dir;

                if(!AStar_OpenPush((uint8_t)nx, (uint8_t)ny))
                    return 0;
            }
            else
            {
                if(new_g < astar_g[nx][ny])
                {
                    astar_g[nx][ny] = new_g;
                    astar_parent_dir[nx][ny] = dir;
                }
            }
        }
    }

    return 0;
}

//A星毫米坐标更新函数
int AStar_FindPathWorld(int start_x_mm, int start_y_mm, int goal_x_mm, int goal_y_mm)
{
    int sx = WorldToMapX(start_x_mm);
    int sy = WorldToMapY(start_y_mm);

    int gx = WorldToMapX(goal_x_mm);
    int gy = WorldToMapY(goal_y_mm);

    sx = clamp(sx, 0, MAP_W - 1);
    sy = clamp(sy, 0, MAP_H - 1);
    gx = clamp(gx, 0, MAP_W - 1);
    gy = clamp(gy, 0, MAP_H - 1);

    int dx_goal = goal_x_mm - start_x_mm;
    int dy_goal = goal_y_mm - start_y_mm;
    int goal_dist_mm = (int)sqrtf((float)(dx_goal * dx_goal + dy_goal * dy_goal));

    int final_gx = gx;
    int final_gy = gy;

    if(AStar_IsBlockedInflated(gx, gy))
    {
        if(goal_dist_mm < ASTAR_NEAREST_GOAL_ENABLE_DIST_MM)
        {
            return 0;
        }
        if(!AStar_FindNearestFreeGoal(gx, gy, &final_gx, &final_gy))
        {
            return 0;
        }
    }

    return AStar_FindPathMap(sx, sy, gx, gy);
}

//路径显示清空
void OGM_AStar_Overlay_Clear(void)
{
    for(int y = 0; y < MAP_H; y++)
    {
        for(int x = 0; x < MAP_W; x++)
        {
            ogm_astar[x][y] = CELL_FREE;
        }
    }
}

//路径显示更新函数 输出完整路径
void OGM_AStar_Overlay_DrawRawPath(void)
{
	OGM_AStar_Overlay_Clear();

    for(uint16_t i = 0; i < astar_raw_path_len; i++)
    {
        int x = astar_raw_path[i].x;
        int y = astar_raw_path[i].y;

        if(!InMap(x, y))
            continue;

        if(ogm_map[x][y] != CELL_OCCUPIED)
        {
            ogm_astar[x][y] = CELL_XXX;
        }
    }
}

//以下是导航部分

//导航清零
void Navigation_SmoothPath_Clear(void)
{
    nav_smooth_path_len = 0;
}

//导航判断某两点之间是否直接可走
int Navigation_LineFree(int x0, int y0, int x1, int y1)
{
    int dx = abs(x1 - x0);
    int dy = abs(y1 - y0);

    int sx = (x0 < x1) ? 1 : -1;
    int sy = (y0 < y1) ? 1 : -1;

    int err = dx - dy;

    int x = x0;
    int y = y0;

    uint8_t first_cell = 1;

    while(1)
    {
        if(!InMap(x, y))
            return 0;

        if(!first_cell)
        {
            if(AStar_IsBlockedInflated(x, y))
                return 0;
        }

        first_cell = 0;

        if(x == x1 && y == y1)
            break;

        int e2 = 2 * err;

        if(e2 > -dy)
        {
            err -= dy;
            x += sx;
        }

        if(e2 < dx)
        {
            err += dx;
            y += sy;
        }
    }

    return 1;
}

////导航判断某两点之间是否直接可走 增强小车宽度判断 避免切角
int Navigation_LineFree_Supercover(int x0, int y0, int x1, int y1)
{
    int dx = x1 - x0;
    int dy = y1 - y0;

    int sx = (dx > 0) ? 1 : -1;
    int sy = (dy > 0) ? 1 : -1;

    dx = abs(dx);
    dy = abs(dy);

    int x = x0;
    int y = y0;

    int first_cell = 1;

    if(dx >= dy)
    {
        int err = dx / 2;

        for(int i = 0; i <= dx; i++)
        {
            if(!InMap(x, y))
                return 0;

            if(!first_cell)
            {
                if(AStar_IsBlockedInflated(x, y))
                    return 0;
            }

            first_cell = 0;

            if(x == x1 && y == y1)
                break;

            err -= dy;

            if(err < 0)
            {
                if(InMap(x + sx, y) && AStar_IsBlockedInflated(x + sx, y))
                    return 0;

                if(InMap(x, y + sy) && AStar_IsBlockedInflated(x, y + sy))
                    return 0;

                y += sy;
                err += dx;
            }

            x += sx;
        }
    }
    else
    {
        int err = dy / 2;

        for(int i = 0; i <= dy; i++)
        {
            if(!InMap(x, y))
                return 0;

            if(!first_cell)
            {
                if(AStar_IsBlockedInflated(x, y))
                    return 0;
            }

            first_cell = 0;

            if(x == x1 && y == y1)
                break;

            err -= dx;

            if(err < 0)
            {
                if(InMap(x + sx, y) && AStar_IsBlockedInflated(x + sx, y))
                    return 0;

                if(InMap(x, y + sy) && AStar_IsBlockedInflated(x, y + sy))
                    return 0;

                x += sx;
                err += dy;
            }

            y += sy;
        }
    }

    return 1;
}

//导航处理4邻域变为8邻域的斜线路径
int Navigation_BuildSmoothPathFromRawPath(void)
{
    Navigation_SmoothPath_Clear();

    if(astar_raw_path_len == 0)
        return 0;

    int cur_idx = astar_raw_path_len - 1;

    AStarNode start = astar_raw_path[cur_idx];

    if(nav_smooth_path_len >= NAV_SMOOTH_PATH_MAX)
        return 0;

    nav_smooth_path[nav_smooth_path_len].x_mm = (int16_t)MapToWorldX(start.x);
    nav_smooth_path[nav_smooth_path_len].y_mm = (int16_t)MapToWorldY(start.y);
    nav_smooth_path_len++;

    while(cur_idx > 0)
    {
        int found_idx = -1;

        for(int j = 0; j < cur_idx; j++)
        {
            int x0 = astar_raw_path[cur_idx].x;
            int y0 = astar_raw_path[cur_idx].y;

            int x1 = astar_raw_path[j].x;
            int y1 = astar_raw_path[j].y;

            if(Navigation_LineFree_Supercover(x0, y0, x1, y1))
            {
                found_idx = j;
                break;
            }
        }

        if(found_idx < 0)
        {
            found_idx = cur_idx - 1;
        }

        if(nav_smooth_path_len >= NAV_SMOOTH_PATH_MAX)
            return 0;

        AStarNode p = astar_raw_path[found_idx];

        nav_smooth_path[nav_smooth_path_len].x_mm = (int16_t)MapToWorldX(p.x);
        nav_smooth_path[nav_smooth_path_len].y_mm = (int16_t)MapToWorldY(p.y);
        nav_smooth_path_len++;


        cur_idx = found_idx;
    }

    return 1;
}

//导航更新函数 计算最远可走的目标点
//nav_smooth_path[1].x_mm, nav_smooth_path[1].y_mm;
uint8_t Navigation_Update(void)
{
	nav_target_valid = 0;

    int dx_goal = (int)nav_goal_x_mm - odom_x;
    int dy_goal = (int)nav_goal_y_mm - odom_y;
    int goal_dist = (int)sqrtf((float)(dx_goal * dx_goal + dy_goal * dy_goal));

    if(goal_dist < NAV_REACH_DIST_MM)
    {
        nav_target_valid = 0;

        Navigation_SmoothPath_Clear();
        OGM_AStar_Overlay_Clear();

        return NAV_UPDATE_REACHED;
    }

    int ok = AStar_FindPathWorld(odom_x, odom_y, nav_goal_x_mm, nav_goal_y_mm);

    if(!ok || astar_raw_path_len == 0)
    {
        nav_target_valid = 0;

        Navigation_SmoothPath_Clear();
        OGM_AStar_Overlay_Clear();

        return NAV_UPDATE_FAILED;
    }

    int smooth_ok = Navigation_BuildSmoothPathFromRawPath();

    if(!smooth_ok || nav_smooth_path_len == 0)
    {
        nav_target_valid = 0;

        Navigation_SmoothPath_Clear();
        OGM_AStar_Overlay_Clear();

        return NAV_UPDATE_FAILED;
    }

    if(nav_smooth_path_len >= 2)
    {
        nav_target_x_mm = nav_smooth_path[1].x_mm;
        nav_target_y_mm = nav_smooth_path[1].y_mm;
        nav_target_valid = 1;
    }
    else
    {
        nav_target_x_mm = nav_goal_x_mm;
        nav_target_y_mm = nav_goal_y_mm;
        nav_target_valid = 1;
    }

    return NAV_UPDATE_OK;
}

static int Mission_LidarReady(uint32_t now)
{
    return map_lidar_ready && now - map_lidar_tick < MISSION_LIDAR_TIMEOUT_MS;
}

static int Mission_CloseTo(int x, int y)
{
    int dx = odom_x - x;
    int dy = odom_y - y;
    return dx * dx + dy * dy <= MISSION_REACH_MM * MISSION_REACH_MM;
}

// 记录实际走过的中心线，返程时优先按反序跟随。容量满时抽稀旧点，
// 每段仍会经过地图的车体膨胀碰撞检查，不能安全直达就交给 A*。
static void Mission_RecordTrail(void)
{
    WorldPoint last = mission.trail[mission.trail_count - 1];
    int dx = odom_x - last.x_mm;
    int dy = odom_y - last.y_mm;
    if (dx * dx + dy * dy < MISSION_TRAIL_STEP_MM * MISSION_TRAIL_STEP_MM) return;
    if (mission.trail_count == MISSION_TRAIL_POINTS)
    {
        uint16_t next = 1;
        for (uint16_t i = 2; i < mission.trail_count; i += 2)
            mission.trail[next++] = mission.trail[i];
        mission.trail_count = next;
    }
    mission.trail[mission.trail_count++] = (WorldPoint){odom_x, odom_y};
}

static void Mission_Begin(int id, int config)
{
    memset(&mission, 0, sizeof(mission));
    mission.id = (uint16_t)id;
    mission.status = MISSION_INVALID;
    if (id < 1 || id > 10000 || config < 0 || config >= 2500) return;
    mission.config = (uint16_t)config;

    unsigned start = config % 25;
    unsigned goal = (config / 25) % 25;
    if (start == goal) return;
    if (abs(odom_x) > 150 || abs(odom_y) > 150 ||
        fabsf(remainderf(fused_deg, 360.0f)) > 20.0f)
    {
        mission.status = MISSION_BAD_ORIGIN;
        return;
    }

    const int forward_x[4] = {0, 1, 0, -1};
    const int forward_y[4] = {1, 0, -1, 0};
    unsigned heading = config / 625;
    int fx = forward_x[heading];
    int fy = forward_y[heading];
    int gx = (int)(goal % 5) - (int)(start % 5);
    int gy = (int)(goal / 5) - (int)(start / 5);
    mission.goal.x_mm = MISSION_CELL_MM * (gx * fy - gy * fx);
    mission.goal.y_mm = MISSION_CELL_MM * (gx * fx + gy * fy);

    int dx0 = -(int)(start % 5) * MISSION_CELL_MM - MISSION_CELL_MM / 2;
    int dy0 = -(int)(start / 5) * MISSION_CELL_MM - MISSION_CELL_MM / 2;
    int dx1 = dx0 + MISSION_GRID * MISSION_CELL_MM;
    int dy1 = dy0 + MISSION_GRID * MISSION_CELL_MM;
    int x0 = dx0 * fy - dy0 * fx;
    int y0 = dx0 * fx + dy0 * fy;
    int x1 = dx1 * fy - dy1 * fx;
    int y1 = dx1 * fx + dy1 * fy;

    // 赛道尺寸用于限定行驶区域，里面的各格仍由雷达来确认。
    int margin = 2 * MAP_RES_MM + MAP_RES_MM / 2;
    mission.min_x = WorldToMapX((x0 < x1 ? x0 : x1) + margin);
    mission.max_x = WorldToMapX((x0 > x1 ? x0 : x1) - margin);
    mission.min_y = WorldToMapY((y0 < y1 ? y0 : y1) + margin);
    mission.max_y = WorldToMapY((y0 > y1 ? y0 : y1) - margin);

    OGM_Init();
    map_lidar_ready = 0;
    mission.trail[0] = (WorldPoint){0, 0};
    mission.trail_count = 1;
    mission.active = 1;
    mission.status = MISSION_MAPPING;
}

// 从当前位置搜索可达的已知空地，接近未知格的空地可用作下一处观察点。
static int Mission_PlanFrontier(int sx, int sy, int gx, int gy)
{
    static AStarNode queue[MISSION_WIDTH * MISSION_WIDTH];
    const int dx[4] = {1, -1, 0, 0};
    const int dy[4] = {0, 0, 1, -1};
    unsigned tail = 1;
    int best = -1;
    unsigned best_cost = UINT16_MAX;
    AStar_Clear();
    queue[0] = (AStarNode){sx, sy};
    astar_g[sx][sy] = 0;
    astar_state[sx][sy] = ASTAR_STATE_CLOSED;

    for (unsigned head = 0; head < tail; ++head)
    {
        int x = queue[head].x;
        int y = queue[head].y;
        int sees_unknown = 0;
        for (int direction = 0; direction < 4; ++direction)
        {
            int nx = x + dx[direction];
            int ny = y + dy[direction];
            if (!Mission_InBounds(nx, ny)) continue;
            if (ogm_map[nx][ny] == CELL_UNKNOWN) sees_unknown = 1;
            if (astar_state[nx][ny] != ASTAR_STATE_NONE || AStar_IsBlockedInflated(nx, ny)) continue;
            astar_state[nx][ny] = ASTAR_STATE_CLOSED;
            astar_g[nx][ny] = astar_g[x][y] + ASTAR_COST_STRAIGHT;
            astar_parent_dir[nx][ny] = direction;
            queue[tail++] = (AStarNode){nx, ny};
        }

        if (!head || Mission_CloseTo(MapToWorldX(x), MapToWorldY(y)) ||
            !sees_unknown || MapBit(mission.visited, x, y)) continue;
        if (mission.has_frontier && x == mission.frontier.x && y == mission.frontier.y)
        {
            best = (int)head;
            break;
        }

        unsigned cost = astar_g[x][y] + 2U * AStar_Heuristic(x, y, gx, gy);
        if (cost < best_cost)
        {
            best = (int)head;
            best_cost = cost;
        }
    }
    mission.has_frontier = best >= 0;
    if (best < 0) return 0;
    mission.frontier = queue[best];
    return AStar_BuildCompressedWorldPath(sx, sy, mission.frontier.x, mission.frontier.y);
}

static int Mission_FrontStops(void)
{
    if (!Mission_FrontNear()) return 0;

    float direction = atan2f(nav_target_x_mm - odom_x, nav_target_y_mm - odom_y) * 57.29578f;
    return fabsf(remainderf(direction - fused_deg, 360.0f)) <= 25.0f;
}

static int Mission_DrivePower(void)
{
    if (map_front_mm > MISSION_FRONT_STOP_MM && map_front_mm < MISSION_FRONT_SLOW_MM)
    {
        float direction = atan2f(nav_target_x_mm - odom_x, nav_target_y_mm - odom_y) * 57.29578f;
        if (fabsf(remainderf(direction - fused_deg, 360.0f)) <= 25.0f)
        {
            unsigned clearance = map_front_mm - MISSION_FRONT_STOP_MM;
            return MISSION_MIN_DRIVE_PER + (int)(clearance *
                (MISSION_DRIVE_PER - MISSION_MIN_DRIVE_PER) /
                (MISSION_FRONT_SLOW_MM - MISSION_FRONT_STOP_MM));
        }
    }
    return MISSION_DRIVE_PER;
}

static void Mission_Update(uint32_t now)
{
    if (ble_val4 != mission.id)
    {
        nav_target_valid = 0;
        Mission_Begin(ble_val4, ble_val3);
    }
    if (!mission.active)
    {
        nav_target_valid = 0;
        return;
    }
    if (now - mission_lease_tick >= MISSION_LEASE_MS)
    {
        nav_target_valid = 0;
        mission.active = 0;
        mission.status = MISSION_STOPPED;
        return;
    }
    if (!Mission_LidarReady(now))
    {
        nav_target_valid = 0;
        mission.status = MISSION_MAPPING;
        return;
    }

    int sx = WorldToMapX(odom_x);
    int sy = WorldToMapY(odom_y);
    if (!Mission_InBounds(sx, sy))
    {
        nav_target_valid = 0;
        mission.active = 0;
        mission.status = MISSION_BLOCKED;
        return;
    }
    if (!mission.returning) Mission_RecordTrail();
    if (mission.has_frontier &&
        Mission_CloseTo(MapToWorldX(mission.frontier.x), MapToWorldY(mission.frontier.y)))
    {
        MapSetBit(mission.visited, mission.frontier.x, mission.frontier.y);
        mission.has_frontier = 0;
    }

    if (!mission.returning && Mission_CloseTo(mission.goal.x_mm, mission.goal.y_mm))
    {
        nav_target_valid = 0;
        mission.returning = 1;
        mission.trail_index = (int16_t)mission.trail_count - 2;
        mission.follow_trail = 1;
        mission.has_frontier = 0;
        memset(mission.visited, 0, sizeof(mission.visited));
    }
    if (mission.returning && Mission_CloseTo(0, 0))
    {
        nav_target_valid = 0;
        mission.active = 0;
        mission.status = MISSION_COMPLETE;
        return;
    }

    int gx = mission.returning ? MAP_ORIGIN_X : WorldToMapX(mission.goal.x_mm);
    int gy = mission.returning ? MAP_ORIGIN_Y : WorldToMapY(mission.goal.y_mm);
    mission_free_only = 1;
    if (mission.returning && mission.follow_trail)
    {
        while (mission.trail_index >= 0 &&
               Mission_CloseTo(mission.trail[mission.trail_index].x_mm,
                               mission.trail[mission.trail_index].y_mm))
            --mission.trail_index;
        if (mission.trail_index >= 0)
        {
            int16_t target_index = mission.trail_index;
            WorldPoint waypoint = mission.trail[target_index];
            int tx = WorldToMapX(waypoint.x_mm);
            int ty = WorldToMapY(waypoint.y_mm);
            if (!AStar_IsBlockedInflated(tx, ty) &&
                Navigation_LineFree_Supercover(sx, sy, tx, ty))
            {
                // 沿已走过的安全直线向前看，避免每 10 cm 路点都减速停顿。
                for (int16_t i = target_index - 1; i >= 0; --i)
                {
                    WorldPoint ahead = mission.trail[i];
                    int dx = ahead.x_mm - odom_x;
                    int dy = ahead.y_mm - odom_y;
                    if (dx * dx + dy * dy >
                        MISSION_TRAIL_LOOKAHEAD_MM * MISSION_TRAIL_LOOKAHEAD_MM) break;
                    int ax = WorldToMapX(ahead.x_mm);
                    int ay = WorldToMapY(ahead.y_mm);
                    if (AStar_IsBlockedInflated(ax, ay) ||
                        !Navigation_LineFree_Supercover(sx, sy, ax, ay)) break;
                    target_index = i;
                    waypoint = ahead;
                }
                mission.trail_index = target_index;
                nav_target_x_mm = waypoint.x_mm;
                nav_target_y_mm = waypoint.y_mm;
                nav_target_valid = 1;
                mission.status = MISSION_TO_START;
                nav_smooth_path[0] = (WorldPoint){odom_x, odom_y};
                nav_smooth_path[1] = waypoint;
                nav_smooth_path_len = 2;
                mission_free_only = 0;
                return;
            }
        }
        mission.follow_trail = 0;
        nav_target_valid = 0;
    }
    if (nav_target_valid)
    {
        int dx = nav_target_x_mm - odom_x;
        int dy = nav_target_y_mm - odom_y;
        int tx = WorldToMapX(nav_target_x_mm);
        int ty = WorldToMapY(nav_target_y_mm);
        // 近距回波由 Mission_CanDrive() 暂停电机；单次测距波动不丢弃当前路点。
        // 只有路点到达或地图确认路段受阻时才重新规划。
        if (dx * dx + dy * dy > DIST_TOLERANCE * DIST_TOLERANCE &&
            !AStar_IsBlockedInflated(tx, ty) && Navigation_LineFree_Supercover(sx, sy, tx, ty))
        {
            mission_free_only = 0;
            return;
        }
        nav_target_valid = 0;
    }

    int direct = AStar_FindPathMap(sx, sy, gx, gy);
    int planned = direct || Mission_PlanFrontier(sx, sy, gx, gy);
    if (planned) planned = Navigation_BuildSmoothPathFromRawPath();
    mission_free_only = 0;

    if (!planned)
    {
        mission.status = MISSION_NO_ROUTE;
        return;
    }
    if (direct && nav_smooth_path_len == 1)
    {
        nav_smooth_path[1] = (WorldPoint){MapToWorldX(gx), MapToWorldY(gy)};
        nav_smooth_path_len = 2;
    }
    if (nav_smooth_path_len < 2)
    {
        mission.status = MISSION_NO_ROUTE;
        return;
    }
    if (direct) mission.has_frontier = 0;
    mission.status = mission.returning
        ? (direct ? MISSION_TO_START : MISSION_EXPLORE_BACK)
        : (direct ? MISSION_TO_GOAL : MISSION_EXPLORE_OUT);
    nav_target_x_mm = nav_smooth_path[1].x_mm;
    nav_target_y_mm = nav_smooth_path[1].y_mm;
    nav_target_valid = 1;
}

static int Mission_CanDrive(uint32_t now)
{
    if (!mission.active || mission.id != ble_val4 || !mission_lease_seen || !nav_target_valid ||
        now - mission_lease_tick >= MISSION_LEASE_MS || !Mission_LidarReady(now))
        return 0;

    return !Mission_FrontStops();
}

//以下是屏幕刷新部分

//本次使用的屏幕为128*64像素 竖列0~127均可用 横行0~15坐标为黄色 中间有一段非像素区域 横行16~63为蓝色

//显示基本数据
void OLED_Update(void)
{
	OLED_NewFrame();

	memset(oledData, 0, sizeof(oledData));
	sprintf(oledData, "X=%5d Y=%5d", odom_x, odom_y);
	OLED_PrintASCIIString(0, 0, oledData, &afont8x6, OLED_COLOR_NORMAL);

	memset(oledData, 0, sizeof(oledData));
	sprintf(oledData, "Deg=%3d.%03d Oled=%3d", odom_int, odom_dec, oled_tick);
	OLED_PrintASCIIString(0, 8, oledData, &afont8x6, OLED_COLOR_NORMAL);

	memset(oledData, 0, sizeof(oledData));
	sprintf(oledData, "Yaw=%3d.%03d Uart=%3d", yaw_int, yaw_dec, map_total_cost_tick);
	OLED_PrintASCIIString(0, 16, oledData, &afont8x6, OLED_COLOR_NORMAL);

	memset(oledData, 0, sizeof(oledData));
	//sprintf(oledData, "L=%5d R=%5d", count_L, count_R);
	sprintf(oledData, "LS=%3d RS=%3d Mo=%3d", speed_L, speed_R, keymode);
	OLED_PrintASCIIString(0, 24, oledData, &afont8x6, OLED_COLOR_NORMAL);

	memset(oledData, 0, sizeof(oledData));
	sprintf(oledData, "R1=%3d R2=%3d R3=%3d", adcData_map[0], adcData_map[1], adcData_map[2]);
	OLED_PrintASCIIString(0, 32, oledData, &afont8x6, OLED_COLOR_NORMAL);

	memset(oledData, 0, sizeof(oledData));
	sprintf(oledData, "N=%4d", angle_map[0]);
	OLED_PrintASCIIString(42, 40, oledData, &afont8x6, OLED_COLOR_NORMAL);

	memset(oledData, 0, sizeof(oledData));
	sprintf(oledData, "W=%4d        E=%4d", angle_map[270], angle_map[90]);
	OLED_PrintASCIIString(0, 48, oledData, &afont8x6, OLED_COLOR_NORMAL);

	memset(oledData, 0, sizeof(oledData));
	sprintf(oledData, "S=%4d", angle_map[180]);
	OLED_PrintASCIIString(42, 56, oledData, &afont8x6, OLED_COLOR_NORMAL);

	OLED_ShowFrame();
}

//画瞬时雷达图
void OLED_Update_Radar(void)
{
	OLED_NewFrame();

	memset(oledData, 0, sizeof(oledData));
	sprintf(oledData, "X=%5d Y=%5d", odom_x, odom_y);
	OLED_PrintASCIIString(0, 0, oledData, &afont8x6, OLED_COLOR_NORMAL);

	memset(oledData, 0, sizeof(oledData));
	sprintf(oledData, "Deg=%3d.%03d Oled=%3d", odom_int, odom_dec, oled_tick);
	OLED_PrintASCIIString(0, 8, oledData, &afont8x6, OLED_COLOR_NORMAL);

    for(int i = 0; i < 180; i++)
    {
    	//屏幕中使用时需要把y变负
        float x = ogm_cloud[i][0];
        float y = -ogm_cloud[i][1];

        if(x == 0.0f && y == 0.0f)
            continue;

        int px = (int)(OLED_PC_CENTER_X + (x / OLED_PC_SCALE_MM_PER_PIXEL))+2;
        int py = (int)(OLED_PC_CENTER_Y + (y / OLED_PC_SCALE_MM_PER_PIXEL));

        if(px < OLED_PC_X_MIN || px > OLED_PC_X_MAX)
            continue;
        if(py < OLED_PC_Y_MIN || py > OLED_PC_Y_MAX)
            continue;

        OLED_SetPixel((uint8_t)px, (uint8_t)py, OLED_COLOR_NORMAL);
    }

    OLED_SetPixel(64,   38,   OLED_COLOR_NORMAL);
    OLED_SetPixel(64+1, 38,   OLED_COLOR_NORMAL);
    OLED_SetPixel(64,   38+1, OLED_COLOR_NORMAL);
    OLED_SetPixel(64+1, 38+1, OLED_COLOR_NORMAL);

    OLED_ShowFrame();
}

//画OGM局部地图
void OLED_Update_OGM_Map_1(void)
{
    OLED_NewFrame();

    memset(oledData, 0, sizeof(oledData));
    sprintf(oledData, "X=%5d Y=%5d", odom_x, odom_y);
    OLED_PrintASCIIString(0, 0, oledData, &afont8x6, OLED_COLOR_NORMAL);

    memset(oledData, 0, sizeof(oledData));
    sprintf(oledData, "Deg=%3d.%03d Oled=%3d", odom_int, odom_dec, oled_tick);
    OLED_PrintASCIIString(0, 8, oledData, &afont8x6, OLED_COLOR_NORMAL);

    int win_w = OLED_PC_X_MAX - OLED_PC_X_MIN + 1;
    int win_h = OLED_PC_Y_MAX - OLED_PC_Y_MIN + 1;

    int robot_mx = WorldToMapX(odom_x);
    int robot_my = WorldToMapY(odom_y);

    int start_mx = robot_mx - win_w / 2;
    int start_my = robot_my - win_h / 2;

    for(int sy = 0; sy < win_h; sy++)
    {
        for(int sx = 0; sx < win_w; sx++)
        {
            int mx = start_mx + sx;

            // 屏幕y向下，但地图y向上，所以取反
            int my = start_my + (win_h - 1 - sy);

            int px = OLED_PC_X_MIN + sx;
            int py = OLED_PC_Y_MIN + sy;

            if(mx < 0 || mx >= MAP_W || my < 0 || my >= MAP_H)
                continue;

            int8_t cell = ogm_map[mx][my];

            if(cell == CELL_OCCUPIED)
            {
                OLED_SetPixel(px,     py,     OLED_COLOR_NORMAL);
            }
            else
            {
                OLED_SetPixel(px,     py,     OLED_COLOR_REVERSED);
            }
        }
    }

    OLED_SetPixel(64,   38,   OLED_COLOR_NORMAL);
    OLED_SetPixel(64+1, 38,   OLED_COLOR_NORMAL);
    OLED_SetPixel(64,   38+1, OLED_COLOR_NORMAL);
    OLED_SetPixel(64+1, 38+1, OLED_COLOR_NORMAL);

    OLED_ShowFrame();
}

//画OGM局部地图 放大版
void OLED_Update_OGM_Map_2(void)
{
    OLED_NewFrame();

    memset(oledData, 0, sizeof(oledData));
    sprintf(oledData, "X=%5d Y=%5d", odom_x, odom_y);
    OLED_PrintASCIIString(0, 0, oledData, &afont8x6, OLED_COLOR_NORMAL);

    memset(oledData, 0, sizeof(oledData));
    sprintf(oledData, "Deg=%3d.%03d Oled=%3d", odom_int, odom_dec, oled_tick);
    OLED_PrintASCIIString(0, 8, oledData, &afont8x6, OLED_COLOR_NORMAL);

    int win_w = (OLED_PC_X_MAX - OLED_PC_X_MIN + 1) / 2;
    int win_h = (OLED_PC_Y_MAX - OLED_PC_Y_MIN + 1) / 2;

    int robot_mx = WorldToMapX(odom_x);
    int robot_my = WorldToMapY(odom_y);

    int start_mx = robot_mx - win_w / 2;
    int start_my = robot_my - win_h / 2;

    for(int sy = 0; sy < win_h; sy++)
    {
        for(int sx = 0; sx < win_w; sx++)
        {
            int mx = start_mx + sx;

            // 屏幕y向下，但地图y向上，所以取反
            int my = start_my + (win_h - 1 - sy);

            int px = OLED_PC_X_MIN + sx * 2;
            int py = OLED_PC_Y_MIN + sy * 2;

            if(mx < 0 || mx >= MAP_W || my < 0 || my >= MAP_H)
                continue;

            int8_t cell = ogm_map[mx][my];

            if(cell == CELL_OCCUPIED)
            {
                OLED_SetPixel(px,     py,     OLED_COLOR_NORMAL);
                OLED_SetPixel(px + 1, py,     OLED_COLOR_NORMAL);
                OLED_SetPixel(px,     py + 1, OLED_COLOR_NORMAL);
                OLED_SetPixel(px + 1, py + 1, OLED_COLOR_NORMAL);
            }
            else
            {
                OLED_SetPixel(px,     py,     OLED_COLOR_REVERSED);
                OLED_SetPixel(px + 1, py,     OLED_COLOR_REVERSED);
                OLED_SetPixel(px,     py + 1, OLED_COLOR_REVERSED);
                OLED_SetPixel(px + 1, py + 1, OLED_COLOR_REVERSED);
            }
        }
    }

    OLED_SetPixel(64,   38,   OLED_COLOR_NORMAL);
    OLED_SetPixel(64+1, 38,   OLED_COLOR_NORMAL);
    OLED_SetPixel(64,   38+1, OLED_COLOR_NORMAL);
    OLED_SetPixel(64+1, 38+1, OLED_COLOR_NORMAL);

    OLED_ShowFrame();
}

//画OGM整体地图
void OLED_Update_OGM_Map_3(void)
{
    OLED_NewFrame();

    memset(oledData, 0, sizeof(oledData));
    sprintf(oledData, "X=%5d Y=%5d", odom_x, odom_y);
    OLED_PrintASCIIString(0, 0, oledData, &afont8x6, OLED_COLOR_NORMAL);

    memset(oledData, 0, sizeof(oledData));
    sprintf(oledData, "Deg=%3d.%03d Oled=%3d", odom_int, odom_dec, oled_tick);
    OLED_PrintASCIIString(0, 8, oledData, &afont8x6, OLED_COLOR_NORMAL);

    const int OLED_X0 = 0;
    const int OLED_Y0 = 16;
    const int OLED_W  = 128;
    const int OLED_H  = 48;

    const int center_px = OLED_X0 + OLED_W / 2;
    const int center_py = OLED_Y0 + OLED_H / 2;

    const int map_cx = 50;
    const int map_cy = 50;

    for(int py = OLED_Y0; py < OLED_Y0 + OLED_H; py++)
    {
        for(int px = OLED_X0; px < OLED_X0 + OLED_W; px++)
        {
            int mx = map_cx + (px - center_px);
            int my = map_cy + (center_py - py); // y翻转

            if(mx < 0 || mx >= 100 || my < 0 || my >= 100)
                continue;

            int8_t cell = ogm_map[mx][my];

            if(cell == CELL_OCCUPIED)
                OLED_SetPixel(px, py, OLED_COLOR_NORMAL);
            else
                OLED_SetPixel(px, py, OLED_COLOR_REVERSED);
        }
    }

    OLED_ShowFrame();
}

//画A星路线
void OLED_Update_AStar(void)
{
    OLED_NewFrame();

    memset(oledData, 0, sizeof(oledData));
    sprintf(oledData, "X=%5d Y=%5d", odom_x, odom_y);
    OLED_PrintASCIIString(0, 0, oledData, &afont8x6, OLED_COLOR_NORMAL);

    memset(oledData, 0, sizeof(oledData));
    sprintf(oledData, "Deg=%3d.%03d Oled=%3d", odom_int, odom_dec, oled_tick);
    OLED_PrintASCIIString(0, 8, oledData, &afont8x6, OLED_COLOR_NORMAL);

    const int OLED_X0 = 0;
    const int OLED_Y0 = 16;
    const int OLED_W  = 128;
    const int OLED_H  = 48;

    const int center_px = OLED_X0 + OLED_W / 2;
    const int center_py = OLED_Y0 + OLED_H / 2;

    const int map_cx = 50;
    const int map_cy = 50;

    for(int py = OLED_Y0; py < OLED_Y0 + OLED_H; py++)
    {
        for(int px = OLED_X0; px < OLED_X0 + OLED_W; px++)
        {
            int mx = map_cx + (px - center_px);
            int my = map_cy + (center_py - py); // y翻转

            if(mx < 0 || mx >= 100 || my < 0 || my >= 100)
                continue;

            int8_t cell = ogm_map[mx][my];

            if(cell == CELL_OCCUPIED)
                OLED_SetPixel(px, py, OLED_COLOR_NORMAL);
            else
                OLED_SetPixel(px, py, OLED_COLOR_REVERSED);
        }
    }

    for(int py = OLED_Y0; py < OLED_Y0 + OLED_H; py++)
    {
        for(int px = OLED_X0; px < OLED_X0 + OLED_W; px++)
        {
            int mx = map_cx + (px - center_px);
            int my = map_cy + (center_py - py); // y翻转

            if(mx < 0 || mx >= 100 || my < 0 || my >= 100)
                continue;

            int8_t cell = ogm_astar[mx][my];

            if(cell == CELL_XXX)
                OLED_SetPixel(px, py, OLED_COLOR_NORMAL);
        }
    }

    OLED_ShowFrame();
}

//显示每个task所花费的时间
void OLED_Update_Delay(void)
{
	OLED_NewFrame();

	memset(oledData, 0, sizeof(oledData));
	sprintf(oledData, "TASK Delays # Stacks");
	OLED_PrintASCIIString(0, 0, oledData, &afont8x6, OLED_COLOR_NORMAL);

	memset(oledData, 0, sizeof(oledData));
	sprintf(oledData, "loop %3d/%3d# %3d/256", loop_tick, loop_delay, 256-(int)osThreadGetStackSpace(BaseUpdateTaskHandle)/4);
	OLED_PrintASCIIString(0, 8, oledData, &afont8x6, OLED_COLOR_NORMAL);

	memset(oledData, 0, sizeof(oledData));
	sprintf(oledData, "ctrl %3d/%3d# %3d/256", ctrl_tick, ctrl_delay, 256-(int)osThreadGetStackSpace(ControlUpdateHandle)/4);
	OLED_PrintASCIIString(0, 16, oledData, &afont8x6, OLED_COLOR_NORMAL);

	memset(oledData, 0, sizeof(oledData));
	sprintf(oledData, "mapp %3d/%3d# %3d/512", map_tick, map_delay, 512-(int)osThreadGetStackSpace(MappingTaskHandle)/4);
	OLED_PrintASCIIString(0, 24, oledData, &afont8x6, OLED_COLOR_NORMAL);

	memset(oledData, 0, sizeof(oledData));
	sprintf(oledData, "navi %3d/%3d# %3d/512", navi_tick, navi_delay, 512-(int)osThreadGetStackSpace(NavigationTsakHandle)/4);
	OLED_PrintASCIIString(0, 32, oledData, &afont8x6, OLED_COLOR_NORMAL);

	memset(oledData, 0, sizeof(oledData));
	sprintf(oledData, "oled %3d/%3d# %3d/512", oled_tick, oled_delay, 512-(int)osThreadGetStackSpace(OledUpdateTaskHandle)/4);
	OLED_PrintASCIIString(0, 40, oledData, &afont8x6, OLED_COLOR_NORMAL);

	memset(oledData, 0, sizeof(oledData));
	sprintf(oledData, "uart %3d/%3d# %3d/512", map_total_cost_tick, uart_delay, 512-(int)osThreadGetStackSpace(UartUpdateTaskHandle)/4);
	OLED_PrintASCIIString(0, 48, oledData, &afont8x6, OLED_COLOR_NORMAL);

	memset(oledData, 0, sizeof(oledData));
	sprintf(oledData, "icpa %3d/%3d# %3d/512", icp_tick, icp_delay, 512-(int)osThreadGetStackSpace(ICPTaskHandle)/4);
	OLED_PrintASCIIString(0, 56, oledData, &afont8x6, OLED_COLOR_NORMAL);

	OLED_ShowFrame();
}

//以下是数据发送部分

//发送基本数据
void Data_Send(void)
{
	  sprintf(showData, "L: %5d | R: %5d\n"
			  "R1: %3d | R2: %3d | R3: %3d\n"
			  "X: %5d | Y: %5d\n"
			  "Deg: %3d.%03d\n"
			  "Yaw: %3d.%03d | Mode: %1d\n"
			  "0: %4d | 90: %4d | 180: %4d | 270: %4d\n",
			  count_L, count_R,
			  adcData_map[0], adcData_map[1], adcData_map[2],
			  odom_x, odom_y,
			  odom_int, odom_dec,
			  yaw_int, yaw_dec, keymode,
			  angle_map[0], angle_map[90], angle_map[180], angle_map[270]);

	  HAL_UART_Transmit_DMA(&huart2, (unsigned char *)showData, strlen(showData));
	  //HAL_UART_Transmit_DMA(&huart5, (unsigned char *)showData, strlen(showData));
}

//发送OGM建图结果 全图
void Map_Send(void)
{
	int cnt = 0;

	showMapData[cnt] = 0xAB;
	cnt++;

	for(int i=0; i<100; i++)
	{
		for(int j=0; j<100; j+=4)
		{
			showMapData[cnt] = (ogm_map[i][j] << 6) | (ogm_map[i][j+1] << 4) | (ogm_map[i][j+2] << 2) | (ogm_map[i][j+3]);
			cnt++;
		}
	}

	showMapData[cnt] = 0xCD;
	cnt++;

	HAL_UART_Transmit_DMA(&huart5, (unsigned char *)showMapData, cnt);
}

static void Telemetry_WriteCRC(uint8_t *frame, size_t size)
{
    uint16_t crc = 0xFFFFU;
    for (size_t i = 0; i < size - 2U; ++i)
    {
        crc ^= (uint16_t)frame[i] << 8;
        for (uint8_t bit = 0; bit < 8; ++bit)
            crc = (uint16_t)((crc << 1) ^ ((crc & 0x8000U) ? 0x1021U : 0U));
    }
    frame[size - 2U] = (uint8_t)(crc >> 8);
    frame[size - 1U] = (uint8_t)crc;
}

static void Telemetry_Write16(uint8_t *output, uint16_t value)
{
    output[0] = (uint8_t)value;
    output[1] = (uint8_t)(value >> 8);
}

static void Mission_WriteFrame(uint8_t *frame)
{
    memset(frame, 0, MISSION_FRAME_BYTES);
    frame[0] = 0xAD;
    frame[1] = 0x01;
    frame[2] = mission.turn_stalled ? MISSION_TURN_STALLED : mission.status;
    frame[3] = Mission_LidarReady(osKernelGetTickCount());
    Telemetry_Write16(frame + 4, mission.id);
    Telemetry_Write16(frame + 6, (uint16_t)odom_x);
    Telemetry_Write16(frame + 8, (uint16_t)odom_y);
    Telemetry_Write16(frame + 10, (uint16_t)(int16_t)(remainderf(fused_deg, 360.0f) * 100.0f));
    if (mission.active && ble_val1 == MISSION_MODE && nav_target_valid)
    {
        unsigned count = nav_smooth_path_len - 1U;
        if (count > MISSION_PATH_TELEMETRY) count = MISSION_PATH_TELEMETRY;
        frame[12] = (uint8_t)count;
        for (unsigned i = 0; i < count; ++i)
        {
            Telemetry_Write16(frame + 14 + 4 * i, (uint16_t)nav_smooth_path[i + 1].x_mm);
            Telemetry_Write16(frame + 16 + 4 * i, (uint16_t)nav_smooth_path[i + 1].y_mm);
        }
    }
    frame[13] = mission.returning;
    Telemetry_Write16(frame + MISSION_FRAME_BYTES - 4, mission.config);
    Telemetry_WriteCRC(frame, MISSION_FRAME_BYTES);
}

// AC 01 + 180 路 2° 测距（小端 mm，0 表示无返回）+ CRC-16/CCITT-FALSE（大端）。
static void Radar_WriteFrame(uint8_t *frame)
{
    frame[0] = 0xAC;
    frame[1] = 0x01;
    memset(frame + 2, 0, 2U * RADAR_BINS);

    for (size_t i = 0; i < sizeof(ax_ls_point) / sizeof(ax_ls_point[0]); i++)
    {
        LaserPointTypeDef point = ax_ls_point[i];
        if (point.distance == 0U) continue;

        uint16_t distance = point.distance;
        uint16_t bin = ((uint32_t)point.angle + 100U) / 200U;
        if (bin >= RADAR_BINS) bin = 0;

        uint8_t *sample = frame + 2U + 2U * bin;
        uint16_t current = (uint16_t)(sample[0] | (sample[1] << 8));
        if (current == 0U || distance < current)
        {
            sample[0] = (uint8_t)distance;
            sample[1] = (uint8_t)(distance >> 8);
        }
    }

    Telemetry_WriteCRC(frame, RADAR_FRAME_BYTES);
}

// 发送 50x50 OGM，若有新扫描则在同一次 DMA 传输中附加雷达帧。
void Map_Send2(void)
{
	static uint32_t sent_radar_scan;
	if (huart5.gState != HAL_UART_STATE_READY) return;
	map_send_start_tick = osKernelGetTickCount();

    int cnt = 0;

    int mx = WorldToMapX(odom_x);
    int my = WorldToMapY(odom_y);

    int tx, ty;

    if(nav_smooth_path_len >= 2)
    {
        tx = WorldToMapX(nav_smooth_path[1].x_mm);
        ty = WorldToMapY(nav_smooth_path[1].y_mm);
    }
    else
    {
        tx = WorldToMapX(nav_goal_x_mm);
        ty = WorldToMapY(nav_goal_y_mm);
    }

    mx = clamp(mx, 0, MAP_W - 1);
    my = clamp(my, 0, MAP_H - 1);

    int sx = mx - 25;
    int sy = my - 25;

    sx = clamp(sx, 0, MAP_W - 50);
    sy = clamp(sy, 0, MAP_H - 50);

    showMapData[cnt++] = 0xAB;

    //小车坐标
    showMapData[cnt++] = (uint8_t)((mx >> 8) & 0xFF);
    showMapData[cnt++] = (uint8_t)(mx & 0xFF);

    showMapData[cnt++] = (uint8_t)((my >> 8) & 0xFF);
    showMapData[cnt++] = (uint8_t)(my & 0xFF);

    //下一个目标点坐标
    showMapData[cnt++] = (uint8_t)((tx >> 8) & 0xFF);
    showMapData[cnt++] = (uint8_t)(tx & 0xFF);

    showMapData[cnt++] = (uint8_t)((ty >> 8) & 0xFF);
    showMapData[cnt++] = (uint8_t)(ty & 0xFF);

    //50x50窗口左下角坐标
    showMapData[cnt++] = (uint8_t)((sx >> 8) & 0xFF);
    showMapData[cnt++] = (uint8_t)(sx & 0xFF);

    showMapData[cnt++] = (uint8_t)((sy >> 8) & 0xFF);
    showMapData[cnt++] = (uint8_t)(sy & 0xFF);

    //50x50地图
    for(int y = sy + 49; y >= sy; y--)
    {
        int x = sx;

        for(int k = 0; k < 12; k++)
        {
        	uint8_t b0, b1, b2, b3;

        	if(ble_val1 != MISSION_MODE && ogm_astar[x][y] == CELL_XXX)
        	{
        		b0 = ogm_astar[x][y] & 0x03;
        	}
        	else
        	{
        		b0 = ogm_map[x][y] & 0x03;
        	}

        	if(ble_val1 != MISSION_MODE && ogm_astar[x+1][y] == CELL_XXX)
        	{
        		b1 = ogm_astar[x+1][y] & 0x03;
        	}
        	else
        	{
        		b1 = ogm_map[x+1][y] & 0x03;
        	}

        	if(ble_val1 != MISSION_MODE && ogm_astar[x+2][y] == CELL_XXX)
        	{
        		b2 = ogm_astar[x+2][y] & 0x03;
        	}
        	else
        	{
        		b2 = ogm_map[x+2][y] & 0x03;
        	}

        	if(ble_val1 != MISSION_MODE && ogm_astar[x+3][y] == CELL_XXX)
        	{
        		b3 = ogm_astar[x+3][y] & 0x03;
        	}
        	else
        	{
        		b3 = ogm_map[x+3][y] & 0x03;
        	}

            showMapData[cnt++] = (uint8_t)((b0 << 6) | (b1 << 4) | (b2 << 2) | b3);

            x += 4;
        }

        uint8_t b4, b5;

    	if(ble_val1 != MISSION_MODE && ogm_astar[x][y] == CELL_XXX)
    	{
    		b4 = ogm_astar[x][y] & 0x03;
    	}
    	else
    	{
    		b4 = ogm_map[x][y] & 0x03;
    	}

    	if(ble_val1 != MISSION_MODE && ogm_astar[x+1][y] == CELL_XXX)
    	{
    		b5 = ogm_astar[x+1][y] & 0x03;
    	}
    	else
    	{
    		b5 = ogm_map[x+1][y] & 0x03;
    	}

        showMapData[cnt++] = (uint8_t)((b4 << 6) | (b5 << 4));
    }

    showMapData[cnt++] = 0xCD;

    Mission_WriteFrame(showMapData + cnt);
    cnt += MISSION_FRAME_BYTES;
    const uint32_t scan = radar_scan_number;
    int has_radar = 0;
    if (scan != sent_radar_scan)
    {
        Radar_WriteFrame(showMapData + cnt);
        // 若更高优先级的雷达任务在编码期间更新了数组，下次再发完整扫描。
        if (scan == radar_scan_number)
        {
            cnt += RADAR_FRAME_BYTES;
            has_radar = 1;
        }
    }
    if (HAL_UART_Transmit_DMA(&huart5, showMapData, cnt) == HAL_OK && has_radar)
        sent_radar_scan = scan;
}

//以下是回调函数部分

//按键的回调函数
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    uint32_t now = osKernelGetTickCount();

	if(GPIO_Pin == GPIO_PIN_3){//上
	    if(now - key_last_tick[0] < 100){return;}
	    key_last_tick[0] = now;

		keymode = 0;
	}
	if(GPIO_Pin == GPIO_PIN_0){//下
	    if(now - key_last_tick[1] < 100){return;}
	    key_last_tick[1] = now;

		keymode = 1;
	}
	if(GPIO_Pin == GPIO_PIN_2){//井
	    if(now - key_last_tick[2] < 100){return;}
	    key_last_tick[2] = now;

	    keymode = 2;
	}
	if(GPIO_Pin == GPIO_PIN_1){//星
	    if(now - key_last_tick[3] < 100){return;}
	    key_last_tick[3] = now;

	    //keymode = 3;
		offmode_flag = 1;
	}
	if(GPIO_Pin == GPIO_PIN_13){//主板蓝色按键
	    if(now - key_last_tick[4] < 100){return;}
	    key_last_tick[4] = now;

	    mfdmode_flag = 1;
	}

	//上
	//if(HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_3) == GPIO_PIN_RESET){HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_SET);}else{HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);}
	//下
	//if(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_0) == GPIO_PIN_RESET){HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_SET);}else{HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);}
	//井
	//if(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_2) == GPIO_PIN_RESET){HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_SET);}else{HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);}
	//星
	//if(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_1) == GPIO_PIN_RESET){HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_SET);}else{HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);}

}

//串口和蓝牙的回调函数
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
	if(huart == &huart2){
        uart2_rx_size = Size;
        uart2_rx_flag = 1;
		HAL_UARTEx_ReceiveToIdle_IT(&huart2, uartData, sizeof(uartData));
	}
	if(huart == &huart5){
        uart5_rx_size = Size;
        uart5_rx_flag = 1;
		HAL_UARTEx_ReceiveToIdle_IT(&huart5, bleData, sizeof(bleData));
	}
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if(huart == &huart5)
    {
        map_total_cost_tick = osKernelGetTickCount() - map_send_start_tick;
    }
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_I2C1_Init();
  MX_USART2_UART_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_UART4_Init();
  MX_ADC1_Init();
  MX_I2C2_Init();
  MX_UART5_Init();
  /* USER CODE BEGIN 2 */

  //以下为初始化相关内容

  //时钟初始化 更新循环 发送循环 屏幕刷新 控制循环 建图循环 导航循环 ICP循环
  Tick_Init(10, 150, 100, 10, 150, 150, 900);

  //里程计初始化 一次循环的时间
  Odom_Init(0.01f);

  //陀螺仪初始化 一次循环的时间
  uint8_t imu_ready = MPU6500_Init(&hi2c1, 0.01f);

  //雷达初始化
  RPLIDAR_Init();

  //串口接收中断初始化
  HAL_UARTEx_ReceiveToIdle_IT(&huart2, uartData, sizeof(uartData));
  HAL_UARTEx_ReceiveToIdle_IT(&huart5, bleData, sizeof(bleData));

  //ADC初始化
  HAL_ADC_Start_DMA(&hadc1, (uint32_t*)adcData, sizeof(adcData)/sizeof(uint16_t));

  //电机PWM初始化
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_4);

  //编码器初始化
  HAL_TIM_Encoder_Start(&htim1, TIM_CHANNEL_ALL);
  HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);

  //PID初始化 P I D maxI maxOut
  //这里陀螺仪使用位置PID，电机使用增量PID
  PID_Init(&pid_steer_yaw, 0.2, 0.1, 0.8, 0.6, 100);
  PID_Init(&pid_move_yaw, 1.4, 0.02, 0.2, 0.2, 100);
  PID_Init(&pid_move_L, 1.2, 0.02, 0, 0, 100);
  PID_Init(&pid_move_R, 1.2, 0.02, 0, 0, 100);

  //屏幕初始化 这里屏幕选择了直接移植写好的程序库和字体库作为基础函数
  OLED_Init();

  //以下为启动相关内容

  //陀螺仪校准 零漂校准次数
  if (imu_ready)
    MPU6500_Calibrate(&hi2c1, &calib, 600);

  //雷达启动
  RPLIDAR_Start_MS();

  //OGM地图初始化
  OGM_Init();

  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();
  const osMutexAttr_t map_lock_attributes = { .attr_bits = osMutexPrioInherit };
  map_mutex = osMutexNew(&map_lock_attributes);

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
  /* creation of BaseUpdateTask */
  BaseUpdateTaskHandle = osThreadNew(StartBaseUpdateTask, NULL, &BaseUpdateTask_attributes);

  /* creation of UartUpdateTask */
  UartUpdateTaskHandle = osThreadNew(StartUartUpdateTask, NULL, &UartUpdateTask_attributes);

  /* creation of OledUpdateTask */
  OledUpdateTaskHandle = osThreadNew(StartOledUpdateTask, NULL, &OledUpdateTask_attributes);

  /* creation of ControlUpdate */
  ControlUpdateHandle = osThreadNew(StartControlUpdate, NULL, &ControlUpdate_attributes);

  /* creation of MappingTask */
  MappingTaskHandle = osThreadNew(StartMappingTask, NULL, &MappingTask_attributes);

  /* creation of NavigationTsak */
  NavigationTsakHandle = osThreadNew(StartNavigationTsak, NULL, &NavigationTsak_attributes);

  /* creation of ICPTask */
  ICPTaskHandle = osThreadNew(StartICPTask, NULL, &ICPTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

	//HAL_Delay(1);
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 180;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Activate the Over-Drive mode
  */
  if (HAL_PWREx_EnableOverDrive() != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV4;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = ENABLE;
  hadc1.Init.ContinuousConvMode = ENABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 3;
  hadc1.Init.DMAContinuousRequests = ENABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_10;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_144CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_11;
  sConfig.Rank = 2;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_12;
  sConfig.Rank = 3;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 400000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief I2C2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C2_Init(void)
{

  /* USER CODE BEGIN I2C2_Init 0 */

  /* USER CODE END I2C2_Init 0 */

  /* USER CODE BEGIN I2C2_Init 1 */

  /* USER CODE END I2C2_Init 1 */
  hi2c2.Instance = I2C2;
  hi2c2.Init.ClockSpeed = 400000;
  hi2c2.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c2.Init.OwnAddress1 = 0;
  hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2 = 0;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C2_Init 2 */

  /* USER CODE END I2C2_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 65535;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI1;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 15;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 15;
  if (HAL_TIM_Encoder_Init(&htim1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 65535;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI1;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 15;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 15;
  if (HAL_TIM_Encoder_Init(&htim2, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 90-1;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 100-1;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 90-1;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 100-1;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim4, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */
  HAL_TIM_MspPostInit(&htim4);

}

/**
  * @brief UART4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_UART4_Init(void)
{

  /* USER CODE BEGIN UART4_Init 0 */

  /* USER CODE END UART4_Init 0 */

  /* USER CODE BEGIN UART4_Init 1 */

  /* USER CODE END UART4_Init 1 */
  huart4.Instance = UART4;
  huart4.Init.BaudRate = 460800;
  huart4.Init.WordLength = UART_WORDLENGTH_8B;
  huart4.Init.StopBits = UART_STOPBITS_1;
  huart4.Init.Parity = UART_PARITY_NONE;
  huart4.Init.Mode = UART_MODE_TX_RX;
  huart4.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart4.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN UART4_Init 2 */

  /* USER CODE END UART4_Init 2 */

}

/**
  * @brief UART5 Initialization Function
  * @param None
  * @retval None
  */
static void MX_UART5_Init(void)
{

  /* USER CODE BEGIN UART5_Init 0 */

  /* USER CODE END UART5_Init 0 */

  /* USER CODE BEGIN UART5_Init 1 */

  /* USER CODE END UART5_Init 1 */
  huart5.Instance = UART5;
  huart5.Init.BaudRate = 115200;
  huart5.Init.WordLength = UART_WORDLENGTH_8B;
  huart5.Init.StopBits = UART_STOPBITS_1;
  huart5.Init.Parity = UART_PARITY_NONE;
  huart5.Init.Mode = UART_MODE_TX_RX;
  huart5.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart5.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart5) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN UART5_Init 2 */

  /* USER CODE END UART5_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();
  __HAL_RCC_DMA2_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Stream2_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream2_IRQn, 6, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream2_IRQn);
  /* DMA1_Stream6_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream6_IRQn, 6, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream6_IRQn);
  /* DMA1_Stream7_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream7_IRQn, 6, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream7_IRQn);
  /* DMA2_Stream0_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream0_IRQn, 6, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream0_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);

  /*Configure GPIO pins : PC13 PC3 */
  GPIO_InitStruct.Pin = GPIO_PIN_13|GPIO_PIN_3;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : PA5 */
  GPIO_InitStruct.Pin = GPIO_PIN_5;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : PB0 PB1 PB2 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_2;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI0_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI0_IRQn);

  HAL_NVIC_SetPriority(EXTI1_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI1_IRQn);

  HAL_NVIC_SetPriority(EXTI2_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI2_IRQn);

  HAL_NVIC_SetPriority(EXTI3_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI3_IRQn);

  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/* USER CODE BEGIN Header_StartBaseUpdateTask */
/**
  * @brief  Function implementing the BaseUpdateTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartBaseUpdateTask */
void StartBaseUpdateTask(void *argument)
{
  /* USER CODE BEGIN 5 */
    uint32_t tick = osKernelGetTickCount();
  /* Infinite loop */
  for(;;)
  {
	  loop_tick_l = osKernelGetTickCount();

	  //编码器更新
	  //count_L, count_R, speed_L, speed_R
	  Encoder_Update();

	  //ADC映射更新
	  //adcData_map[i]
	  ADC_Mapping_Update();

	  //陀螺仪更新
	  //yaw_deg, yaw_int, yaw_dec
	  //初始为0度，顺时针从0到360度，跳变在执行时处理
	  uint8_t gyro_valid = MPU6500_YawUpdate(&hi2c1, &calib);

	  //雷达更新
	  //angle_map[i]
	  AX_LASER_Update();

	  //纯编码器里程计更新
	  //odom_x, odom_y, odom_deg, odom_int, odom_dec
	  //Odom_Update(speed_L, speed_R);

	  //编码器+陀螺仪里程计更新
	  //odom_x, odom_y, fused_deg, odom_int, odom_dec
	  Odom_Fusion_Update(speed_L, speed_R, filtered_gyro_z, gyro_valid);

	  loop_tick = osKernelGetTickCount() - loop_tick_l;

      tick += loop_delay;
      if (osDelayUntil(tick) != osOK)
      {
          // 超期时让出 CPU，并从当前时刻重新安排周期。
          osDelay(2);
          tick = osKernelGetTickCount();
      }
  }
  /* USER CODE END 5 */
}

/* USER CODE BEGIN Header_StartUartUpdateTask */
/**
* @brief Function implementing the UartUpdateTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartUartUpdateTask */
void StartNavigationTsak(void *argument)
{
  /* USER CODE BEGIN StartNavigationTsak */
	uint32_t tick = osKernelGetTickCount();
  /* Infinite loop */
  for(;;)
  {
	  navi_tick_l = osKernelGetTickCount();

      if (osMutexAcquire(map_mutex, osWaitForever) == osOK)
      {
          if (ble_val1 == MISSION_MODE)
          {
              Mission_Update(osKernelGetTickCount());
              if (!nav_target_valid)
              {
                  Navigation_SmoothPath_Clear();
                  astar_raw_path_len = 0;
              }
          }
          else
          {
              if (mission.active)
              {
                  mission.active = 0;
                  mission.status = MISSION_STOPPED;
              }
              if (ble_val1 == 4 || ble_val1 == 5) Navigation_Update();
              else
              {
                  nav_target_valid = 0;
                  Navigation_SmoothPath_Clear();
                  astar_raw_path_len = 0;
              }
          }
          OGM_AStar_Overlay_DrawRawPath();
          osMutexRelease(map_mutex);
      }

	  navi_tick = osKernelGetTickCount() - navi_tick_l;

      tick += navi_delay;
      osDelayUntil(tick);
  }
  /* USER CODE END StartNavigationTsak */
}

void StartUartUpdateTask(void *argument)
{
  /* USER CODE BEGIN StartUartUpdateTask */
    uint32_t tick = osKernelGetTickCount();
  /* Infinite loop */
  for(;;)
  {
	  uart_tick_l = osKernelGetTickCount();

	  //Data_Send();

      if (osMutexAcquire(map_mutex, 0) == osOK)
      {
          Map_Send2();
          osMutexRelease(map_mutex);
      }

	  uart_tick = osKernelGetTickCount() - uart_tick_l;

      tick += uart_delay;
      osDelayUntil(tick);
  }
  /* USER CODE END StartUartUpdateTask */
}

/* USER CODE BEGIN Header_StartOledUpdateTask */
/**
* @brief Function implementing the OledUpdateTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartOledUpdateTask */
void StartOledUpdateTask(void *argument)
{
  /* USER CODE BEGIN StartOledUpdateTask */
    uint32_t tick = osKernelGetTickCount();
  /* Infinite loop */
  for(;;)
  {
	  oled_tick_l = osKernelGetTickCount();

	  if(offmode == 1)
	  {
		  if(mfdmode == 1)
		  {
			  OLED_Update();
		  }
		  else if(mfdmode == 2)
		  {
			  OLED_Update_Radar();
		  }
		  else if(mfdmode == 3)
		  {
			  OLED_Update_OGM_Map_2();
		  }
		  else if(mfdmode == 4)
		  {
			  OLED_Update_AStar();
		  }
		  else if(mfdmode == 5)
		  {
			  OLED_Update_Delay();
		  }
	  }

	  oled_tick = osKernelGetTickCount() - oled_tick_l;

      tick += oled_delay;
      osDelayUntil(tick);
  }
  /* USER CODE END StartOledUpdateTask */
}

/* USER CODE BEGIN Header_StartControlUpdate */
/**
* @brief Function implementing the ControlUpdate thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartControlUpdate */
void StartControlUpdate(void *argument)
{
  /* USER CODE BEGIN StartControlUpdate */
	uint32_t tick = osKernelGetTickCount();
  /* Infinite loop */
  for(;;)
  {
	  ctrl_tick_l = osKernelGetTickCount();

	  /*//按键一直执行任务更新 配合中断
	  if(keymode == 1)
	  {
		  //PID陀螺仪辅助前进 前进目标速度 实际左轮速度 实际右轮速度 目标沿的角度 实际角度
	      PID_Move_Gyro(&pid_move_yaw, &pid_move_L, &pid_move_R, 15, speed_L_f, speed_R_f, 0, fused_deg);
	  }
	  else if(keymode == 2)
	  {
		  //PID陀螺仪绝对角度 目标转向角度 实际角度
	      PID_Steer_Abs(&pid_steer_yaw, 90, fused_deg);

	      //走到对应里程计位置 前进目标速度 X坐标 Y坐标
	      //Odom_Move(15, 0, 500);
	  }
	  else if(keymode == 0)
	  {
		  //蓝牙控制
		  if(ble_val1 == 1)
		  {
			  PID_Move_Gyro(&pid_move_yaw, &pid_move_L, &pid_move_R, ble_val2, speed_L_f, speed_R_f, ble_val3, fused_deg);
		  }
		  else if(ble_val1 == 2)
		  {
			  PID_Steer_Abs(&pid_steer_yaw, ble_val3, fused_deg);
		  }
		  else if(ble_val1 == 3)
		  {
			  Odom_Move(ble_val2, ble_val3, ble_val4);
		  }
		  else
		  {
			  //电机停止
			  Motor_Move(0,0);
		  }

	  }*/

	  //蓝牙控制
	  if(ble_val1 == 1)
	  {
		  PID_Move_Gyro(&pid_move_yaw, &pid_move_L, &pid_move_R, ble_val2, speed_L_f, speed_R_f, ble_val3, fused_deg);
	  }
	  else if(ble_val1 == 2)
	  {
		  Manual_Turn_Update(ble_val2, ble_val3, ble_val4 == MANUAL_TURN_RELATIVE_FLAG, fused_deg);
	  }
	  else if(Position_IsMoveMode(ble_val1))
	  {
		  Odom_Move(ble_val2, ble_val3, ble_val4);
	  }
	  else if(ble_val1 == 4)
	  {
		  nav_goal_x_mm = ble_val3;
		  nav_goal_y_mm = ble_val4;

		  astar_allow_unknown = 1;

		  if(nav_target_valid)
		  {
			  Odom_Move(ble_val2, nav_target_x_mm, nav_target_y_mm);
		  }
		  else
		  {
			  Motor_Move(0,0);
		  }
	  }
	  else if(ble_val1 == 5)
	  {
		  nav_goal_x_mm = ble_val3;
		  nav_goal_y_mm = ble_val4;

		  astar_allow_unknown = 0;

		  if(nav_target_valid)
		  {
			  Odom_Move(ble_val2, nav_target_x_mm, nav_target_y_mm);
		  }
		  else
		  {
			  Motor_Move(0,0);
		  }
	  }
      else if (ble_val1 == MISSION_MODE)
      {
          if (Mission_CanDrive(osKernelGetTickCount()))
              Odom_Move(Mission_DrivePower(), nav_target_x_mm, nav_target_y_mm);
          else if (mission.turn_stalled)
              Motor_Move(0, 0);
          else
              Motor_Brake();
      }
	  else if(ble_val1 == 9)
	  {
		  __disable_irq();
		  NVIC_SystemReset();
	  }
	  else
	  {
		  Motor_Move(0,0);
	  }

	  /*//按键星 执行一次任务更新 配合中断
      if(offmode_flag == 1)
      {
    	  offmode_flag = 0;

          if(offmode == 1)//1为正在显示，那么再按下就是关雷达关屏幕
          {
              RPLIDAR_Stop();
              OLED_DisPlay_Off();
              offmode = 0;
          }
          else if(offmode == 0)//0为关闭，那么再按下就是开雷达开屏幕
          {
              RPLIDAR_Start_MS();
              OLED_DisPlay_On();
              offmode = 1;
          }
      }*/

	  //蓝色按键 执行一次任务更新 配合中断
      if(mfdmode_flag == 1)
      {
    	  mfdmode_flag = 0;

          if(mfdmode == 1)//1为基本数据，那么再按下为2
          {
              mfdmode = 2;
          }
          else if(mfdmode == 2)//2为瞬时雷达，再按下为3
          {
              mfdmode = 3;
          }
          else if(mfdmode == 3)//3为OGM地图，再按下为4
          {
              mfdmode = 4;
          }
          else if(mfdmode == 4)//4为OGM地图叠加A星路径规划，再按下为5
          {
              mfdmode = 5;
          }
          else if(mfdmode == 5)//5为每个task所花费的时间，再按下为1
          {
              mfdmode = 1;
          }
      }

      //串口控制更新 配合中断
      if(uart2_rx_flag == 1)
      {
          uart2_rx_flag = 0;

          //检测回传用 我发什么 他发回来什么
          //HAL_UART_Transmit_DMA(&huart2, uartData, uart2_rx_size);
      }

      //蓝牙控制更新 配合中断
      if(uart5_rx_flag == 1)
      {
          uart5_rx_flag = 0;
          BLE_DataHandle(bleData);

          //检测回传用 我发什么 他发回来什么
          //HAL_UART_Transmit_DMA(&huart5, bleData, uart5_rx_size);
      }

	  ctrl_tick = osKernelGetTickCount() - ctrl_tick_l;

      tick += ctrl_delay;
      osDelayUntil(tick);
  }
  /* USER CODE END StartControlUpdate */
}

/* USER CODE BEGIN Header_StartMappingTask */
/**
* @brief Function implementing the MappingTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartMappingTask */
void StartMappingTask(void *argument)
{
  /* USER CODE BEGIN StartMappingTask */
	uint32_t tick = osKernelGetTickCount();
  /* Infinite loop */
  for(;;)
  {
	  map_tick_l = osKernelGetTickCount();

      static uint32_t last_scan;
      static LaserPointTypeDef points[sizeof(ax_ls_point) / sizeof(ax_ls_point[0])];
      if (radar_scan_number != last_scan && osMutexAcquire(map_mutex, osWaitForever) == osOK)
      {
          // BaseUpdateTask 负责发布测距和位姿，在复制时暂缓任务切换。
          int32_t lock = osKernelLock();
          last_scan = radar_scan_number;
          memcpy(points, ax_ls_point, sizeof(points));
          int robot_x_mm = odom_x;
          int robot_y_mm = odom_y;
          float robot_deg = fused_deg;
          osKernelRestoreLock(lock);

          if (OGM_Generate_PointCloud(points, sizeof(points) / sizeof(points[0])) >= 12)
          {
              // 返程沿已验证路线行驶，地图固定；实时近障检测仍在下方更新。
              if (!mission.returning) OGM_Update(robot_x_mm, robot_y_mm, robot_deg);
              unsigned nearest = 0;
              for (unsigned i = 0; i < RADAR_BINS; ++i)
              {
                  int x = ogm_cloud[i][0];
                  int y = ogm_cloud[i][1];
                   // 车体/安装件的自反射不能触发前方急停；车身外的近障仍照常停车。
                   if (y > 0 && !OGM_IsSelfReturn(x, y) &&
                       abs(x) <= ROBOT_WIDTH_MM / 2 + 20 &&
                       (!nearest || (unsigned)y < nearest))
                      nearest = (unsigned)y;
              }
              map_front_mm = nearest;
              map_lidar_tick = osKernelGetTickCount();
              map_lidar_ready = 1;
          }
          osMutexRelease(map_mutex);
      }

	  map_tick = osKernelGetTickCount() - map_tick_l;

      tick += map_delay;
      osDelayUntil(tick);
  }
  /* USER CODE END StartMappingTask */
}

/* USER CODE BEGIN Header_StartNavigationTsak */
/**
* @brief Function implementing the NavigationTsak thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartNavigationTsak */
/* USER CODE BEGIN Header_StartICPTask */
/**
* @brief Function implementing the ICPTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartICPTask */
void StartICPTask(void *argument)
{
  /* USER CODE BEGIN StartICPTask */
	uint32_t tick = osKernelGetTickCount();
  /* Infinite loop */
  for(;;)
  {
	  icp_tick_l = osKernelGetTickCount();

      //实际测试下来发现雷达的误差比较大
	  //甚至不如不用雷达的纯编码器和陀螺仪里程计
	  //同时实现A星后内存也不太够
	  //所以就不做ICP了

	  icp_tick = osKernelGetTickCount() - icp_tick_l;

      tick += icp_delay;
      osDelayUntil(tick);
  }
  /* USER CODE END StartICPTask */
}

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM5 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM5)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
