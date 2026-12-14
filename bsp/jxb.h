#ifndef __JXB_H__
#define __JXB_H__

#include "stm32f4xx.h"

/************************ 外部依赖声明 ************************/
// USART1 视觉数据
extern uint8_t  USART1_RX_BUF[];
extern uint16_t USART1_RX_CNT;
extern uint8_t  USART1_RX_FINISH;

// 热成像
extern uint8_t  stata;
extern uint8_t  CHeck(uint8_t *data);

// UART5 激光雷达
extern uint8_t  LIDAR_RX_BUF[];
extern uint16_t LIDAR_RX_CNT;
extern void     uart5_clear_buf(void);
extern void     UART5_printf(const char *format, ...);

// USART6 蓝牙
extern uint8_t  USART6_RX_BUF[];
extern uint16_t USART6_RX_CNT;
extern uint8_t  USART6_RX_FINISH;
extern unsigned char USART6_RX_BUFF[];
extern unsigned char USART6_RX_FLAG;
extern unsigned char USART6_RX_LEN;
extern void     uart6_clear_buf(void);
extern void     USART6_SendData(uint8_t *buf, uint16_t len);

/************************ 蓝牙手动控制配置 ************************/
#define MANUAL_DELAY           40
#define MANUAL_ANGLE_MAX_270   225
#define MANUAL_ANGLE_MIN_270   55
#define MANUAL_ANGLE_MAX_359   260
#define MANUAL_ANGLE_MIN_359   100

#define SERVO5_MANUAL_MAX      225
#define SERVO5_MANUAL_MIN      55
#define SERVO3_MANUAL_MAX      155
#define SERVO3_MANUAL_MIN      55

// 系统工作模式
#define MODE_AUTO   0
#define MODE_MANUAL 1

/************************ 机械臂自动模式配置 ************************/
#define DELAY_STEP         40
#define CENTER_DEAD        10
#define STABLE_CNT         6
#define POWER_ON_DELAY     1000
#define WAIT_BEFORE_TRACK  2000

// 舵机通道与角度定义
#define SERVO11_CH     11
#define SERVO11_INIT   110
#define SERVO11_LEFT   1
#define SERVO11_RIGHT  230

#define SERVO3_CH      3
#define SERVO3_INIT    160
#define SERVO3_UP      55
#define SERVO3_DOWN    225
#define SERVO3_TRACK   135

#define SERVO0_CH      0
#define SERVO0_INIT    105
#define SERVO0_TARGET  65
#define SERVO0_UP      50
#define SERVO0_DOWN    150
#define SERVO0_TRACK   45

#define SERVO5_CH      5
#define SERVO5_TARGET  225
#define SERVO5_SEARCH  80
#define SERVO5_TRACK   135
#define SERVO5_HOME    35

#define SERVO9_CH      9
#define SERVO9_INIT    0
#define SERVO9_TARGET  170

#define SERVO7_CH      7
#define SERVO7_INIT    130

#define AREA_MIN       10500
#define AREA_MAX       13500

// 系统状态枚举
typedef enum {
    STATE_IDLE,
    STATE_HOR_CENTER,
    STATE_VER_CENTER,
    STATE_AREA_ADJUST,
    STATE_GRAB,
    STATE_ACTION,
    STATE_SEARCH,
    STATE_TRACK_PREPARE,
    STATE_TRACK,
    STATE_FINISH_TRACK,
    STATE_FINISH
} SYSTEM_STATE;

/************************ 激光雷达配置 ************************/
#define LIDAR_BUF_LEN      512
#define LD14_FRAME_LEN     47
#define LD14_HEADER1       0x54
#define LD14_HEADER2       0x2C
#define LD14_POINT_NUM     12

#define MIN_ANGLE          135.0f
#define MAX_ANGLE          225.0f
#define MIN_DIST           100
#define MAX_DIST           1000
#define ANGLE_COUNT        91
#define ROBOT_WIDTH        300
#define ONE_CYCLE_FRAME    80   // 单圈帧数
#define LIDAR_3_CYCLE      3    // 累计3圈计算一次
#define GAP_FILTER_CNT     2
#define WARNING_DIST       300

/************************ 热成像配置 ************************/
#define IMAGE_WIDTH     32
#define IMAGE_HEIGHT    24
#define FRAME_DATA_START 4
#define TA_DATA_OFFSET  1540

#define HUMAN_TEMP_MIN      30.0f
#define HUMAN_TEMP_MAX      42.0f
#define HUMAN_PIXEL_THRESHOLD 15
#define LEFT_REGION_END     16

/************************ 全局变量声明 ************************/
extern uint8_t  sys_mode;
extern uint8_t  servo0_run, servo3_run, servo5_run, servo7_run, servo9_run, servo11_run;
extern uint16_t angle11, angle3, angle0, angle5, angle9, angle7;
extern uint8_t  track_init, search_init;
extern SYSTEM_STATE sys_state;
extern uint8_t  hor_stable_cnt, ver_stable_cnt;
extern uint16_t cx, cy, area;
extern uint8_t  data_buf[1544];

// 模块使能标志位声明
extern uint8_t sgp30_en;    // SGP30传感器使能标志
extern uint8_t thermal_en;   // 热成像模块使能标志
extern uint8_t lidar_en;     // 激光雷达模块使能标志

/************************ 函数声明 ************************/
void UART_Parse_Vision_Data(void);
void System_Run(void);
void LD14_Parse(void);
void mlx90640_send_cmd(uint8_t *cmd, uint8_t len);
void bluetooth_parse(void);
void manual_servo_process(void);

#endif
