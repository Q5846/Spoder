/**
 * @file    autonomous.h
 * @brief   六足蜘蛛机器人 - 自主行为引擎
 * @note    将热成像(MLX90640)、激光雷达(LD14)、气体传感器(SGP30)、
 *          视觉摄像头(K230)四路传感器融合，实现自主巡逻/避障/报警/追踪/抓取
 *
 * 优先级决策链:
 *   气体报警(生命安全) > 障碍避让 > 人体追踪 > 视觉抓取 > 巡逻前进
 */
#ifndef __AUTONOMOUS_H__
#define __AUTONOMOUS_H__

#include "stm32f4xx.h"

/* ===================== 自主状态机 ===================== */
typedef enum {
    AUTO_STATE_IDLE = 0,        /* 空闲等待 */
    AUTO_STATE_PATROL,          /* 巡逻前进 */
    AUTO_STATE_SCAN,            /* 原地扫描 */
    AUTO_STATE_AVOID,           /* 避障转向 */
    AUTO_STATE_GAS_ALERT,       /* 气体报警后撤 */
    AUTO_STATE_HUMAN_APPROACH,  /* 人体接近 */
    AUTO_STATE_VISION_TRACK,    /* 视觉追踪抓取 */
} auto_state_t;

/* ===================== 传感器融合数据 ===================== */
typedef struct {
    /* LD14 激光雷达 */
    uint8_t  front_obstacle;    /* 正前方禁止区有障碍 1=有 */
    uint8_t  side_obstacle;     /* 侧方有障碍 1=有 */
    float    gap_width;         /* 间隙宽度 mm */
    uint8_t  gap_passable;      /* 间隙可通过 1=可 */

    /* MLX90640 热成像 */
    uint8_t  human_detected;    /* 检测到人体 1=有 */
    uint8_t  human_dir;         /* 0=左 1=右 2=中间 */

    /* SGP30 气体传感器 */
    uint16_t co2_ppm;           /* CO2 浓度 ppm */
    uint16_t tvoc_ppb;          /* TVOC 浓度 ppb */
    uint8_t  gas_alert;         /* 气体超标 1=是 */

    /* K230 视觉摄像头 */
    uint8_t  vision_target;     /* 有视觉目标 1=有 */
    uint16_t vis_cx;            /* 目标中心X */
    uint16_t vis_cy;            /* 目标中心Y */
    uint16_t vis_area;          /* 目标面积 */
} sensor_data_t;

/* ===================== 全局变量声明 ===================== */
extern uint8_t        autonomous_en;        /* 自主模式使能 */
extern auto_state_t   auto_state;           /* 当前自主状态 */
extern sensor_data_t  sensors;              /* 传感器融合数据 */
extern uint8_t        auto_patrol_cmd;      /* 巡逻方向指令(1=前进 2=后退 5=右转 6=左转 ...) */

/* ===================== 接口函数 ===================== */

/**
 * @brief  自主引擎初始化 (在 init() 中调用)
 */
void Autonomous_Init(void);

/**
 * @brief  自主引擎主更新函数 (在主循环中调用)
 *         内部完成: 传感器采集 → 优先级决策 → 动作执行
 */
void Autonomous_Update(void);

/**
 * @brief  启用自主模式
 *         自动开启所有传感器使能标志
 */
void Autonomous_Enable(void);

/**
 * @brief  禁用自主模式
 *         停止运动, 恢复遥控模式, 保留传感器使能状态
 */
void Autonomous_Disable(void);

/**
 * @brief  获取当前状态名称字符串 (用于调试输出)
 */
const char *Autonomous_StateName(auto_state_t s);

#endif /* __AUTONOMOUS_H__ */
