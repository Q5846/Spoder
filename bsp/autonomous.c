/**
 * @file    autonomous.c
 * @brief   六足蜘蛛机器人 - 自主行为引擎实现
 *
 * 工作流程:
 *   1. Sensor_Update()  — 采集四路传感器数据, 填充 sensor_data_t
 *   2. 状态机决策       — 按优先级选择动作 (气体>障碍>人体>视觉>巡逻)
 *   3. 执行动作         — 调用步态函数 (x1/x2) 或机械臂状态机
 *
 * LoRa指令:
 *   'O' → 启动自主模式    'P' → 停止自主模式
 *   运动指令(a/b/g/z...) → 切换自主巡逻方向(持续生效, 传感器仍可中断)
 *   'x' → 重置巡逻方向为前进(不关闭自主模式)
 * 蓝牙指令:
 *   "AU" → 启动自主模式   "AT" → 停止自主模式
 */
#include "autonomous.h"
#include "init.h"
#include "yun2.h"
#include "bsp_uart.h"
#include "board.h"
#include <stdio.h>
#include <string.h>
#include <math.h>

/* ===================== 全局变量定义 ===================== */
uint8_t        autonomous_en      = 0;
auto_state_t   auto_state         = AUTO_STATE_IDLE;
sensor_data_t  sensors;
uint8_t        auto_patrol_cmd    = 1;  /* 巡逻方向: 默认1=前进 */

/* ===================== 内部变量 ===================== */
static uint16_t patrol_step_cnt   = 0;   /* 巡逻步数计数 */
static uint16_t scan_step_cnt     = 0;   /* 扫描步数计数 */
static uint16_t gas_retreat_cnt   = 0;   /* 气体后撤步数 */
static uint16_t human_lost_cnt    = 0;   /* 人体丢失计数 */
static uint8_t  avoid_turn_cnt    = 0;   /* 本轮避障已转向次数 */

/* ===================== 配置参数 ===================== */
#define LIDAR_MIN_FRAMES       3     /* 累计3帧即更新障碍判断(缓冲区仅约5帧) */
#define AVOID_MAX_TURNS        3     /* 单轮避障最多连续转向次数 */
#define PATROL_SCAN_INTERVAL   8     /* 每走8步扫描一次 */
#define SCAN_MAX_STEPS         4     /* 扫描最大步数(约180°) */
#define GAS_RETREAT_MAX        3     /* 气体报警后撤步数 */
#define GAS_CO2_THRESHOLD      600   /* CO2报警阈值 ppm */
#define HUMAN_LOST_MAX         12    /* 人体丢失容忍次数 (增大以延长原地寻找时长) */
#define VISION_AREA_THRESHOLD  5000  /* 视觉目标最小面积 */

/* ===================== 传感器采集 =====================
 * 自包含的 Sensor_Update(): 不依赖 yun2(3) 已删除的 front_obstacle_flag /
 * side_obstacle_flag / gap_calc_result, 而是直接复用 yun2.c 解析雷达时暴露
 * 的 LIDAR_RX_BUF / LIDAR_RX_CNT, 按与 LD14_Parse 相同的 LD14_* 宏帧格式自行
 * 解算前方最近距离 / 侧向障碍 / 间隙宽度, 并直接读取视觉(cx/cy/area)与气体
 * (CO2Data/TVOCData)。从而让 Autonomous_Update 状态机的视觉优先级与避障分支
 * 真正生效 —— 实现"行走中视觉识别 + 自动避障"。
 */

/* 本地累计的雷达距离数组 (与 yun2.c 的 dist_sum/dist_valid 同源, 但为 autonomous 私有) */
static uint32_t a_dist_sum[ANGLE_COUNT]  = {0};
static uint8_t  a_dist_valid[ANGLE_COUNT] = {0};
static uint16_t a_frame_cnt = 0;

/* 计算前方最近距离(mm): 取 180°±±一个小扇区(索引40~50)内最近的有效点 */
static float a_front_dist(void)
{
    int8_t center = 45;  /* 180° 正中心索引 (MIN_ANGLE=135, 每度1索引) */
    float best = 0.0f;
    for (int8_t i = center - 5; i <= center + 5; i++)
    {
        if (i < 0 || i >= ANGLE_COUNT) continue;
        if (a_dist_valid[i] > 0)
        {
            float d = (float)a_dist_sum[i] / a_dist_valid[i];
            if (best == 0.0f || d < best) best = d;
        }
    }
    return best;
}

/* 计算侧向障碍标志 + 间隙宽度(mm): 左右各找第一个有效点, 用三角投影求缝宽 */
static float a_calc_gap(uint8_t *side_flag)
{
    int8_t center = 45;
    int8_t L = -1, R = -1;
    float L_dist = 0, R_dist = 0, L_ang = 0, R_ang = 0;

    *side_flag = 0;
    for (int i = 0; i < ANGLE_COUNT; i++)
    {
        if (a_dist_valid[i] > 0) { *side_flag = 1; break; }
    }
    if (!*side_flag) return 0.0f;

    for (int i = center; i >= 0; i--)
    {
        if (a_dist_valid[i]) { L = i; L_dist = (float)a_dist_sum[i]/a_dist_valid[i]; L_ang = MIN_ANGLE + i; break; }
    }
    for (int i = center; i < ANGLE_COUNT; i++)
    {
        if (a_dist_valid[i]) { R = i; R_dist = (float)a_dist_sum[i]/a_dist_valid[i]; R_ang = MIN_ANGLE + i; break; }
    }
    if (L != -1 && R != -1)
    {
        float th1 = (L_ang - 180.0f) * 3.1415926f / 180.0f;
        float th2 = (R_ang - 180.0f) * 3.1415926f / 180.0f;
        float xL = L_dist * sinf(th1);
        float xR = R_dist * sinf(th2);
        return fabsf(xR - xL);
    }
    return 0.0f;
}

/* 解析 LIDAR_RX_BUF 中的全部帧, 累加到本地距离数组 (帧格式同 yun2.c 的 LD14_Parse)
 * 旧实现找到第一帧就 return, 缓冲区其余帧全部丢弃, 每轮主循环只吃 1 帧,
 * 导致 a_frame_cnt 要 240 轮才更新一次障碍判断(约2分钟) -> 避障实际失效。
 * 改为遍历整个缓冲区, 一轮吃完再清空 */
static void a_ld14_accumulate(void)
{
    if (!lidar_en) return;
    if (LIDAR_RX_CNT < LD14_FRAME_LEN) return;   /* 不足一帧, 留到下一轮 */

    for (uint16_t i = 0; i + LD14_FRAME_LEN <= LIDAR_RX_CNT; i++)
    {
        if (LIDAR_RX_BUF[i] == LD14_HEADER1 && LIDAR_RX_BUF[i+1] == LD14_HEADER2)
        {
            uint8_t *frame = &LIDAR_RX_BUF[i];
            uint16_t sa = (frame[5] << 8) | frame[4];
            uint16_t ea = (frame[43] << 8) | frame[42];
            float step = (ea - sa) / 11.0f;
            a_frame_cnt++;

            for (uint8_t j = 0; j < LD14_POINT_NUM; j++)
            {
                uint16_t d = frame[6 + j*3] | (frame[7 + j*3] << 8);
                float ang = (sa + step * j) / 100.0f;
                if (ang >= MIN_ANGLE && ang <= MAX_ANGLE)
                {
                    int8_t idx = (int8_t)(ang - MIN_ANGLE);
                    if (d >= MIN_DIST && d <= MAX_DIST)
                    {
                        a_dist_sum[idx]  += d;
                        a_dist_valid[idx]++;
                    }
                }
            }
            i += LD14_FRAME_LEN - 1;   /* 跳过本帧剩余字节, 防帧内误同步 */
        }
    }
    uart5_clear_buf();   /* 全部帧吃完再清空 */
}

static void Sensor_Update(void)
{
    /* ---- 1. 激光雷达: 累计解析, 满 LIDAR_MIN_FRAMES 帧算一次障碍/间隙 ---- */
    a_ld14_accumulate();
    if (a_frame_cnt >= LIDAR_MIN_FRAMES)
    {
        float front = a_front_dist();
        uint8_t side = 0;
        float gap = a_calc_gap(&side);

        sensors.front_obstacle = (front > 0 && front < WARNING_DIST) ? 1 : 0;
        sensors.side_obstacle  = side;
        sensors.gap_width      = gap;
        sensors.gap_passable   = (gap > ROBOT_WIDTH && gap > 0) ? 1 : 0;

        /* 清零, 准备下一轮累计 */
        memset(a_dist_sum, 0, sizeof(a_dist_sum));
        memset(a_dist_valid, 0, sizeof(a_dist_valid));
        a_frame_cnt = 0;
    }

    /* ---- 2. 热成像: 由 main.c 主循环 Thermal_Human_Detect() 刷新, 此处仅引用 ---- */

    /* ---- 3. 气体传感器 ---- */
    sensors.co2_ppm   = (uint16_t)CO2Data;
    sensors.tvoc_ppb  = (uint16_t)TVOCData;
    sensors.gas_alert = (CO2Data > GAS_CO2_THRESHOLD) ? 1 : 0;

    /* ---- 4. 视觉摄像头 (K230): 直接读取全局 cx/cy/area ---- */
    sensors.vision_target = (cx != 0 && cy != 0) ? 1 : 0;
    sensors.vis_cx   = cx;
    sensors.vis_cy   = cy;
    sensors.vis_area = area;
}

/* ===================== 状态名称 ===================== */

const char *Autonomous_StateName(auto_state_t s)
{
    switch (s)
    {
        case AUTO_STATE_IDLE:           return "IDLE";
        case AUTO_STATE_PATROL:         return "PATROL";
        case AUTO_STATE_SCAN:           return "SCAN";
        case AUTO_STATE_AVOID:          return "AVOID";
        case AUTO_STATE_GAS_ALERT:      return "GAS_ALERT";
        case AUTO_STATE_HUMAN_APPROACH: return "HUMAN_APPROACH";
        case AUTO_STATE_VISION_TRACK:   return "VISION_TRACK";
        default:                        return "UNKNOWN";
    }
}

/* ===================== 启停控制 ===================== */

void Autonomous_Enable(void)
{
    autonomous_en = 1;
    auto_state    = AUTO_STATE_IDLE;
    patrol_step_cnt = 0;
    scan_step_cnt   = 0;
    gas_retreat_cnt = 0;
    human_lost_cnt  = 0;
    auto_patrol_cmd = 1;  /* 默认巡逻方向: 前进 */

    /* 自动开启所有传感器 */
    lidar_en   = 1;
    thermal_en = 1;
    sgp30_en   = 1;

    /* 切换到自动模式(机械臂) */
    sys_mode = MODE_AUTO;

    UART6_printf("\r\n========== AUTONOMOUS MODE ON ==========\r\n");
    UART6_printf("Sensors: Lidar=ON Thermal=ON SGP30=ON\r\n");
    UART6_printf("State: IDLE -> PATROL\r\n");
    UART6_printf("=========================================\r\n");
}

void Autonomous_Disable(void)
{
    autonomous_en = 0;
    auto_state    = AUTO_STATE_IDLE;
    auto_patrol_cmd = 1;  /* 重置巡逻方向 */

    UART6_printf("\r\n========== AUTONOMOUS MODE OFF ==========\r\n");
    UART6_printf("Returning to remote control mode\r\n");
    UART6_printf("==========================================\r\n");
}

void Autonomous_Init(void)
{
    autonomous_en = 0;
    auto_state    = AUTO_STATE_IDLE;
    memset(&sensors, 0, sizeof(sensor_data_t));
}

/* ===================== 自主引擎主循环 ===================== */

void Autonomous_Update(void)
{
    /* 第一步: 采集传感器数据 (自包含, 不依赖 yun2(3) 已删的全局变量) */
    Sensor_Update();

    /* 第二步: 状态机决策与执行 */
    switch (auto_state)
    {
        /* =====================================================
         * IDLE: 等待启动
         * ===================================================== */
        case AUTO_STATE_IDLE:
            Posture1();
            UART6_printf("[AUTO] Starting patrol...\r\n");
            auto_state = AUTO_STATE_PATROL;
            break;

        /* =====================================================
         * PATROL: 巡逻前进, 持续监测所有传感器
         * ===================================================== */
        case AUTO_STATE_PATROL:
        {
            /* --- 优先级1: 气体报警 (生命安全最高优先) --- */
            if (sensors.gas_alert)
            {
                UART6_printf("[AUTO] !!! GAS ALERT: CO2=%d ppm TVOC=%d ppb !!!\r\n",
                             sensors.co2_ppm, sensors.tvoc_ppb);
                auto_state = AUTO_STATE_GAS_ALERT;
                gas_retreat_cnt = 0;
                break;
            }

            /* --- 优先级2: 正前方障碍 --- */
            if (sensors.front_obstacle)
            {
                UART6_printf("[AUTO] Front obstacle detected, avoiding...\r\n");
                avoid_turn_cnt = 0;
                auto_state = AUTO_STATE_AVOID;
                break;
            }

            /* --- 优先级3: 人体检测 --- */
            if (sensors.human_detected)
            {
                UART6_printf("[AUTO] Human detected (dir=%d), approaching...\r\n",
                             sensors.human_dir);
                auto_state = AUTO_STATE_HUMAN_APPROACH;
                human_lost_cnt = 0;
                break;
            }

            /* --- 优先级4: 视觉目标 --- */
            if (sensors.vision_target && sensors.vis_area > VISION_AREA_THRESHOLD)
            {
                UART6_printf("[AUTO] Vision target (cx=%d cy=%d area=%d), tracking...\r\n",
                             sensors.vis_cx, sensors.vis_cy, sensors.vis_area);
                auto_state = AUTO_STATE_VISION_TRACK;
                sys_state = STATE_IDLE;  /* 重置机械臂状态机 */
                break;
            }

            /* --- 默认: 按巡逻方向前进 --- */
            patrol_step_cnt++;
            if (patrol_step_cnt >= PATROL_SCAN_INTERVAL)
            {
                patrol_step_cnt = 0;
                scan_step_cnt = 0;
                auto_state = AUTO_STATE_SCAN;
                UART6_printf("[AUTO] Periodic scan...\r\n");
                break;
            }

            /* 根据 auto_patrol_cmd 选择步态 */
            switch (auto_patrol_cmd)
            {
                case 1:  x1(-20, 20, -20); break;             /* a: 前进 */
                case 2:  x1(20, 20, -20);  break;             /* b: 后退 */
                case 3:  x1(-40, 20, -20); break;             /* e: 快速前进 */
                case 4:  x1(40, 20, -20);  break;             /* f: 快速后退 */
                case 5:  x2(20, 20, -20);  break;             /* g: 右转 */
                case 6:  x2(-20, 20, -20); break;             /* z: 左转 */
                case 7:  x2(-40, 20, -20); break;             /* i: 快速左转 */
                case 8:  x2(40, 20, -20);  break;             /* j: 快速右转 */
                case 9:  x5(30, 20, -20);  break;             /* k: 抬升 */
                case 10: x5(-30, 20, -20); break;             /* h: 下降 */
                case 11: x1(-20, 50, -50); break;             /* l: 爬楼1 */
                case 12: x1(-20, 50, -40); break;             /* m: 爬楼2 */
                case 13: x1(20, 60, -80);  break;             /* n: 爬楼3 */
                case 14: Hexapod_Wave24(40, 10, 16);  break;  /* o: 波浪前进 */
                case 15: Hexapod_Wave24(-40, 10, 16); break;  /* p: 波浪后退 */
                case 22: x12(-20, 20, -20); break;            /* w: 左移 */
                case 23: x12(20, 20, -20);  break;            /* F: 右移 */
                default: x1(-20, 20, -20); break;             /* 默认前进 */
            }
            break;
        }

        /* =====================================================
         * SCAN: 原地旋转扫描, 寻找人体/目标/可通行方向
         * ===================================================== */
        case AUTO_STATE_SCAN:
        {
            /* 扫描中发现高优先目标, 立即退出 */
            if (sensors.gas_alert)
            {
                auto_state = AUTO_STATE_GAS_ALERT;
                gas_retreat_cnt = 0;
                break;
            }
            if (sensors.human_detected)
            {
                auto_state = AUTO_STATE_HUMAN_APPROACH;
                human_lost_cnt = 0;
                break;
            }
            if (sensors.vision_target && sensors.vis_area > VISION_AREA_THRESHOLD)
            {
                auto_state = AUTO_STATE_VISION_TRACK;
                sys_state = STATE_IDLE;
                break;
            }

            scan_step_cnt++;
            if (scan_step_cnt >= SCAN_MAX_STEPS)
            {
                scan_step_cnt = 0;
                auto_state = AUTO_STATE_PATROL;
                UART6_printf("[AUTO] Scan complete, resuming patrol\r\n");
                break;
            }

            /* 慢速右转扫描 */
            x2(10, 20, -20);
            break;
        }

        /* =====================================================
         * AVOID: 避障 — 降低姿态, 寻找可通行方向, 转向
         * ===================================================== */
        case AUTO_STATE_AVOID:
        {
            Posture2();  /* 降低姿态提高稳定性 */

            /* 连转 AVOID_MAX_TURNS 次仍被堵: 后退一步换位置, 避免原地打转 */
            if (avoid_turn_cnt >= AVOID_MAX_TURNS)
            {
                UART6_printf("[AUTO] Still blocked after %d turns, backing off\r\n",
                             avoid_turn_cnt);
                x1(20, 20, -20);   /* 后退 */
                avoid_turn_cnt = 0;
                Posture1();
                auto_state = AUTO_STATE_PATROL;
                patrol_step_cnt = 0;
                break;
            }

            if (sensors.gap_passable && sensors.gap_width > 0)
            {
                UART6_printf("[AUTO] Gap found: %.0f mm, turning right\r\n",
                             sensors.gap_width);
                x2(20, 20, -20);
            }
            else if (sensors.side_obstacle)
            {
                UART6_printf("[AUTO] Narrow space, turning right\r\n");
                x2(20, 20, -20);
            }
            else
            {
                UART6_printf("[AUTO] Turning to find clear path\r\n");
                x2(40, 20, -20);
            }
            avoid_turn_cnt++;

            Posture1();  /* 恢复正常姿态 */

            /* 转完重新采一次雷达: 还有障碍就留在 AVOID 继续转 */
            Sensor_Update();
            if (sensors.front_obstacle)
            {
                UART6_printf("[AUTO] Still blocked (%d/%d), turning again\r\n",
                             avoid_turn_cnt, AVOID_MAX_TURNS);
                break;   /* 保持 AUTO_STATE_AVOID */
            }

            UART6_printf("[AUTO] Path clear, resuming patrol\r\n");
            avoid_turn_cnt = 0;
            auto_state = AUTO_STATE_PATROL;
            patrol_step_cnt = 0;
            break;
        }

        /* =====================================================
         * GAS_ALERT: 气体超标 — 报警, 后撤, 转向逃离
         * ===================================================== */
        case AUTO_STATE_GAS_ALERT:
        {
            /* 报警输出 */
            UART6_printf("[AUTO] !!! GAS ALARM !!! CO2=%d TVOC=%d\r\n",
                         sensors.co2_ppm, sensors.tvoc_ppb);
            UART6_printf("YES2\r\n");  /* 兼容原有报警格式 */

            gas_retreat_cnt++;

            if (gas_retreat_cnt <= GAS_RETREAT_MAX)
            {
                /* 后撤 */
                UART6_printf("[AUTO] Retreating (%d/%d)\r\n",
                             gas_retreat_cnt, GAS_RETREAT_MAX);
                x1(20, 20, -20);  /* 后退 */
            }
            else if (gas_retreat_cnt <= GAS_RETREAT_MAX + 2)
            {
                /* 转向180°逃离 */
                UART6_printf("[AUTO] Turning away from hazard\r\n");
                x2(40, 20, -20);
            }
            else
            {
                /* 恢复巡逻 */
                UART6_printf("[AUTO] Gas retreat complete, resuming patrol\r\n");
                gas_retreat_cnt = 0;
                auto_state = AUTO_STATE_PATROL;
                patrol_step_cnt = 0;
            }
            break;
        }

        /* =====================================================
         * HUMAN_APPROACH: 人体追踪 — 转向人体方向, 靠近
         * ===================================================== */
        case AUTO_STATE_HUMAN_APPROACH:
        {
            /* 气体安全优先 */
            if (sensors.gas_alert)
            {
                auto_state = AUTO_STATE_GAS_ALERT;
                gas_retreat_cnt = 0;
                break;
            }

            if (sensors.human_detected)
            {
                human_lost_cnt = 0;

                if (sensors.human_dir == 0)
                {
                    /* 人体在左 — 左转 */
                    UART6_printf("[AUTO] Human on LEFT, turning left\r\n");
                    x2(-10, 20, -20);
                }
                else if (sensors.human_dir == 1)
                {
                    /* 人体在右 — 右转 */
                    UART6_printf("[AUTO] Human on RIGHT, turning right\r\n");
                    x2(10, 20, -20);
                }
                else
                {
                    /* 人体在正前方 — 检查障碍后前进 */
                    if (sensors.front_obstacle)
                    {
                        UART6_printf("[AUTO] Obstacle while approaching human, avoiding\r\n");
                        avoid_turn_cnt = 0;
                        auto_state = AUTO_STATE_AVOID;
                        break;
                    }
                    UART6_printf("[AUTO] Human centered, approaching\r\n");
                    x1(-20, 20, -20);
                }
            }
            else
            {
                /* 人体丢失 */
                human_lost_cnt++;
                UART6_printf("[AUTO] Human lost (%d/%d)\r\n",
                             human_lost_cnt, HUMAN_LOST_MAX);

                if (human_lost_cnt >= HUMAN_LOST_MAX)
                {
                    UART6_printf("[AUTO] Human lost completely, resuming patrol\r\n");
                    auto_state = AUTO_STATE_PATROL;
                    patrol_step_cnt = 0;
                    human_lost_cnt = 0;
                }
                else
                {
                    /* 原地微转寻找: 左右交替扫, 避免单向越转越偏 */
                    if (human_lost_cnt & 0x01)   /* 奇数次向右 */
                    {
                        x2(15, 20, -20);
                    }
                    else                        /* 偶数次向左 */
                    {
                        x2(-15, 20, -20);
                    }
                }
            }
            break;
        }

        /* =====================================================
         * VISION_TRACK: 视觉追踪抓取 — 使用机械臂状态机
         * ===================================================== */
        case AUTO_STATE_VISION_TRACK:
        {
            /* 气体安全优先 */
            if (sensors.gas_alert)
            {
                auto_state = AUTO_STATE_GAS_ALERT;
                gas_retreat_cnt = 0;
                break;
            }

            /* 障碍安全检查 */
            if (sensors.front_obstacle)
            {
                UART6_printf("[AUTO] Obstacle during vision track, avoiding\r\n");
                avoid_turn_cnt = 0;
                auto_state = AUTO_STATE_AVOID;
                break;
            }

            /* 机械臂状态机由 main.c 在自主模式下统一驱动 (UART_Parse_Vision_Data + System_Run)。
               此处仅保留气体/障碍安全检查与完成判定 */
            /* 检查是否完成 (状态机回到 IDLE 且无目标) */
            if (sys_state == STATE_IDLE && cx == 0 && cy == 0)
            {
                UART6_printf("[AUTO] Vision track complete, resuming patrol\r\n");
                auto_state = AUTO_STATE_PATROL;
                patrol_step_cnt = 0;
            }
            break;
        }

        /* =====================================================
         * 默认: 回到巡逻
         * ===================================================== */
        default:
            auto_state = AUTO_STATE_PATROL;
            patrol_step_cnt = 0;
            break;
    }
}
