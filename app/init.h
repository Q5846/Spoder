#ifndef _INIT_H_
#define _INIT_H_

#include "init.h"
#include "stm32f4xx.h"
#include "board.h"
#include "bsp_uart.h"
#include <stdio.h>
#include "pca9685.h"
#include "body.h"
#include "yun.h"
#include "yun2.h"
#include "spi_icm42688.h"
#include "bsp_sgp30.h"
#include "hex_core.h"
#include "hex_config.h"
#include "hex_ik.h"
#include "hex_gait.h"
#include "hex_types.h"
#include "hex_math.h"
#include "autonomous.h"
#define DEVICE_DELAY_US(x) 			delay_us(x)

extern uint8_t stop_run_flag;
extern uint8_t run_a_flag;

/* SGP30 气体数据 (init.c 中定义) */
extern uint32_t CO2Data;
extern uint32_t TVOCData;




void init();
// 热成像检测
void Thermal_Human_Detect();

// 雷达、蓝牙、机械臂控制
void Lidar_BT_Arm_Process();

// SGP30气体采集判断
void SGP30_Data_Read();
#endif
