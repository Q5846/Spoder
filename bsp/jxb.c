#include "board.h"
#include "bsp_uart.h"
#include "bsp_sgp30.h"
#include "pca9685.h"
#include "jxb.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <stdarg.h>
#include <math.h>

/************************ 全局变量定义 ************************/
uint8_t sys_mode = MODE_AUTO;

// 手动模式舵机运行标志
uint8_t servo0_run = 0;
uint8_t servo3_run = 0;
uint8_t servo5_run = 0;
uint8_t servo7_run = 0;
uint8_t servo9_run = 0;
uint8_t servo11_run = 0;

// 舵机角度变量
uint16_t angle11 = SERVO11_INIT;
uint16_t angle3  = SERVO3_INIT;
uint16_t angle0  = SERVO0_INIT;
uint16_t angle5  = SERVO5_HOME;
uint16_t angle9  = SERVO9_INIT;
uint16_t angle7  = SERVO7_INIT;

// 自动模式状态变量
uint8_t track_init = 0;
uint8_t search_init = 0;
SYSTEM_STATE sys_state = STATE_IDLE;
uint8_t hor_stable_cnt = 0;
uint8_t ver_stable_cnt = 0;
uint16_t cx = 0, cy = 0, area = 0;

// 热成像数据缓冲区
uint8_t data_buf[1544];

// 模块使能标志位
uint8_t sgp30_en = 0;   // SGP30传感器使能标志
uint8_t thermal_en = 0;  // 热成像模块使能标志
uint8_t lidar_en = 0;    // 激光雷达模块使能标志

/************************ 激光雷达内部静态变量/函数 ************************/
static uint32_t dist_sum[ANGLE_COUNT] = {0};
static uint8_t  dist_valid[ANGLE_COUNT] = {0};
static uint16_t frame_cnt = 0;
static float gap_history[GAP_FILTER_CNT] = {0};
static uint8_t gap_idx = 0;

static int8_t get_idx(float angle)
{
    if(angle >= MIN_ANGLE && angle <= MAX_ANGLE)
        return (int8_t)(angle - MIN_ANGLE);
    return -1;
}

static float calc_gap_raw(void)
{
    int8_t center = 45; // 180°正中心索引
    int8_t L = -1, R = -1;
    float L_dist=0, R_dist=0, L_angle=0, R_angle=0;

    // 180°正前方近距离报警
    if(dist_valid[center] > 0)
    {
        float center_dist = (float)dist_sum[center] / dist_valid[center];
        if(center_dist < WARNING_DIST)
        {
            UART6_printf("BZ0\r\n");
        }
    }

    // 从180°向左找第一个有效点
    for(int i=center; i>=0; i--)
    {
        if(dist_valid[i])
        {
            L = i;
            L_dist = (float)dist_sum[i]/dist_valid[i];
            L_angle = MIN_ANGLE + i;
            break;
        }
    }
    // 从180°向右找第一个有效点
    for(int i=center; i<ANGLE_COUNT; i++)
    {
        if(dist_valid[i])
        {
            R = i;
            R_dist = (float)dist_sum[i]/dist_valid[i];
            R_angle = MIN_ANGLE + i;
            break;
        }
    }

    if(L != -1 && R != -1)
    {
        float th1 = (L_angle - 180.0f) * 3.1415926f / 180.0f;
        float th2 = (R_angle - 180.0f) * 3.1415926f / 180.0f;
        float x1 = L_dist * sinf(th1);
        float x2 = R_dist * sinf(th2);
        return fabsf(x2 - x1);
    }
    return 0.0f;
}

static void gap_filter_output(float new_gap)
{
    gap_history[gap_idx] = new_gap;
    gap_idx++;
    if(gap_idx >= GAP_FILTER_CNT) gap_idx = 0;

    static uint8_t ready_cnt = 0;
    if(ready_cnt < GAP_FILTER_CNT)
    {
        ready_cnt++;
        return;
    }

    float avg = (gap_history[0] + gap_history[1] + gap_history[2]) / 2.0f;

    UART6_printf("\r\n===== GAP WIDTH =====\r\n");
    UART6_printf("Width: %.0f mm\r\n", avg);
    UART6_printf("%s\r\n", (avg > ROBOT_WIDTH && avg > 0) ? "ZB1" : "BZ1");
    UART6_printf("=====================\r\n");
}

static void reset_all(void)
{
    memset(dist_sum, 0, sizeof(dist_sum));
    memset(dist_valid, 0, sizeof(dist_valid));
    frame_cnt = 0;
}

/************************ 1. 视觉数据解析 ************************/
void UART_Parse_Vision_Data(void)
{
    if(sys_state == STATE_FINISH) return;
    if(USART1_RX_FINISH == 0) return;

    if(USART1_RX_CNT > 28) {
        USART1_RX_CNT = 0;
        USART1_RX_FINISH = 0;
        memset(USART1_RX_BUF, 0, 32);
        return;
    }

    USART1_RX_BUF[USART1_RX_CNT] = '\0';
    char *p = strstr((char*)USART1_RX_BUF, ",");
    if(p) {
        *p = '\0'; cx = atoi((char*)USART1_RX_BUF);
        p++; char *p2 = strstr(p, ",");
        if(p2) {
            *p2 = '\0'; cy = atoi(p); area = atoi(p2+1);
        }
    }

    USART1_RX_CNT = 0;
    USART1_RX_FINISH = 0;
    memset(USART1_RX_BUF, 0, 32);
}

/************************ 2. 机械臂自动状态机 ************************/
void System_Run(void)
{
    uint8_t hor_ok = 0, ver_ok = 0;

    switch(sys_state)
    {
        case STATE_HOR_CENTER:
            if(cx == 0) { hor_stable_cnt = 0; sys_state = STATE_IDLE; UART6_printf("Horizontal: Target lost\r\n"); break; }
            if(cx < 320 - CENTER_DEAD) {
                hor_stable_cnt = 0;
                angle11 = (angle11 > SERVO11_LEFT) ? angle11+1 : SERVO11_LEFT;
                setAngle359(SERVO11_CH, angle11);
                LD14_Parse();
                delay_ms(DELAY_STEP);
            } else if(cx > 320 + CENTER_DEAD) {
                hor_stable_cnt = 0;
                angle11 = (angle11 < SERVO11_RIGHT) ? angle11-1 : SERVO11_RIGHT;
                setAngle359(SERVO11_CH, angle11);
                LD14_Parse();
                delay_ms(DELAY_STEP);
            } else {
                hor_stable_cnt++;
                if(hor_stable_cnt >= STABLE_CNT) {
                    hor_stable_cnt = 0; sys_state = STATE_VER_CENTER;
                    UART6_printf("Horizontal: Centered\r\n");
                }
            }
            break;

        case STATE_VER_CENTER:
            if(cx == 0 || cy == 0) { ver_stable_cnt = 0; sys_state = STATE_IDLE; UART6_printf("Vertical: Target lost\r\n"); break; }
            if(cy < 240 - CENTER_DEAD) {
                ver_stable_cnt = 0;
                if(angle3 > SERVO3_UP) { angle3--; setAngle270(SERVO3_CH, angle3); }
                LD14_Parse();
                delay_ms(DELAY_STEP);
            } else if(cy > 240 + CENTER_DEAD) {
                ver_stable_cnt = 0;
                if(angle3 < SERVO3_DOWN) { angle3++; setAngle270(SERVO3_CH, angle3); }
                LD14_Parse();
                delay_ms(DELAY_STEP);
            } else {
                ver_stable_cnt++;
                if(ver_stable_cnt >= STABLE_CNT) {
                    ver_stable_cnt = 0; sys_state = STATE_AREA_ADJUST;
                    UART6_printf("Vertical: Centered, moving forward\r\n");
                }
            }
            break;

        case STATE_AREA_ADJUST:
            if(cx == 0 || cy == 0) { sys_state = STATE_IDLE; UART6_printf("Forward: Target lost\r\n"); break; }
            if(angle0 > SERVO0_TARGET) { angle0--; setAngle270(SERVO0_CH, angle0); }
            LD14_Parse();
            delay_ms(DELAY_STEP);
            
            if(cx < 320 - CENTER_DEAD) { angle11 = (angle11 > SERVO11_LEFT) ? angle11+1 : SERVO11_LEFT; setAngle359(SERVO11_CH, angle11); LD14_Parse(); delay_ms(DELAY_STEP+10); }
            else if(cx > 320 + CENTER_DEAD) { angle11 = (angle11 < SERVO11_RIGHT) ? angle11-1 : SERVO11_RIGHT; setAngle359(SERVO11_CH, angle11); LD14_Parse(); delay_ms(DELAY_STEP+10); }
            if(cy < 240 - CENTER_DEAD) { if(angle3 > SERVO3_UP) { angle3--; setAngle270(SERVO3_CH, angle3); } LD14_Parse(); delay_ms(DELAY_STEP); }
            else if(cy > 240 + CENTER_DEAD) { if(angle3 < SERVO3_DOWN) { angle3++; setAngle270(SERVO3_CH, angle3); } LD14_Parse(); delay_ms(DELAY_STEP); }

            if(area >= AREA_MAX) { sys_state = STATE_GRAB; UART6_printf("Distance OK, start grabbing\r\n"); }
            break;

        case STATE_GRAB:
            if(area < AREA_MIN) { sys_state = STATE_ACTION; UART6_printf("Start clamping\r\n"); break; }
            if(angle5 < SERVO5_TARGET) { angle5++; setAngle270(SERVO5_CH, angle5); }
            LD14_Parse();
            delay_ms(DELAY_STEP);
            break;

        case STATE_ACTION:
            while(angle9 < SERVO9_TARGET) { angle9++; setAngle270(SERVO9_CH, angle9); LD14_Parse(); delay_ms(DELAY_STEP/3); }
            LD14_Parse();
            delay_ms(500);
            UART6_printf("Clamping done, start searching\r\n");
            search_init = 0; sys_state = STATE_SEARCH;
            break;

        case STATE_SEARCH:
            if(!search_init) {
                if(angle5 < SERVO5_SEARCH) { angle5++; setAngle270(SERVO5_CH, angle5); LD14_Parse(); delay_ms(DELAY_STEP); return; }
                if(angle5 > SERVO5_SEARCH) { angle5--; setAngle270(SERVO5_CH, angle5); LD14_Parse(); delay_ms(DELAY_STEP); return; }
                search_init = 1; UART6_printf("Servo5 ready, start searching\r\n");
            }
            if(cx != 0 && cy != 0) {
                UART6_printf("Target detected, waiting for stability\r\n");
                LD14_Parse();
                delay_ms(WAIT_BEFORE_TRACK);
                track_init = 0; sys_state = STATE_TRACK_PREPARE;
                break;
            }
            if(angle11 < SERVO11_RIGHT) { angle11++; setAngle359(SERVO11_CH, angle11); LD14_Parse(); delay_ms(DELAY_STEP); }
            else { UART6_printf("Search completed, no target found\r\n"); sys_state = STATE_FINISH_TRACK; }
            break;

        case STATE_TRACK_PREPARE:
            if(angle3 < SERVO3_TRACK) { angle3++; setAngle270(SERVO3_CH, angle3); LD14_Parse(); delay_ms(DELAY_STEP); return; }
            if(angle3 > SERVO3_TRACK) { angle3--; setAngle270(SERVO3_CH, angle3); LD14_Parse(); delay_ms(DELAY_STEP); return; }
            if(angle5 < SERVO5_TRACK) { angle5++; setAngle270(SERVO5_CH, angle5); LD14_Parse(); delay_ms(DELAY_STEP); return; }
            if(angle5 > SERVO5_TRACK) { angle5--; setAngle270(SERVO5_CH, angle5); LD14_Parse(); delay_ms(DELAY_STEP); return; }
            if(angle0 > SERVO0_TRACK) { angle0--; setAngle270(SERVO0_CH, angle0); LD14_Parse(); delay_ms(DELAY_STEP); return; }
            if(angle0 < SERVO0_TRACK) { angle0++; setAngle270(SERVO0_CH, angle0); LD14_Parse(); delay_ms(DELAY_STEP); return; }
            
            track_init = 1; hor_stable_cnt = 0; ver_stable_cnt = 0;
            UART6_printf("Entering dual-axis tracking\r\n"); sys_state = STATE_TRACK;
            break;

        case STATE_TRACK:
            angle3 = SERVO3_TRACK; angle5 = SERVO5_TRACK;
            setAngle270(SERVO3_CH, angle3); setAngle270(SERVO5_CH, angle5);
            if(cx == 0 || cy == 0) break;

            hor_ok = 0; ver_ok = 0;
            if(cx < 320 - CENTER_DEAD) {
                hor_stable_cnt = 0;
                angle11 = (angle11 > SERVO11_LEFT) ? angle11+1 : SERVO11_LEFT;
                setAngle359(SERVO11_CH, angle11);
                LD14_Parse();
                delay_ms(DELAY_STEP);
            } else if(cx > 320 + CENTER_DEAD) {
                hor_stable_cnt = 0;
                angle11 = (angle11 < SERVO11_RIGHT) ? angle11-1 : SERVO11_RIGHT;
                setAngle359(SERVO11_CH, angle11);
                LD14_Parse();
                delay_ms(DELAY_STEP);
            } else { hor_stable_cnt++; if(hor_stable_cnt >= STABLE_CNT) hor_ok = 1; }
            
            if(cy < 240 - CENTER_DEAD) {
                ver_stable_cnt = 0;
                if(angle0 < SERVO0_DOWN) { angle0++; setAngle270(SERVO0_CH, angle0); }
                LD14_Parse();
                delay_ms(DELAY_STEP);
            } else if(cy > 240 + CENTER_DEAD) {
                ver_stable_cnt = 0;
                if(angle0 > SERVO0_UP) { angle0--; setAngle270(SERVO0_CH, angle0); }
                LD14_Parse();
                delay_ms(DELAY_STEP);
            } else { ver_stable_cnt++; if(ver_stable_cnt >= STABLE_CNT) ver_ok = 1; }

            if(hor_ok && ver_ok) {
                UART6_printf("Tracking completed, releasing gripper\r\n");
                sys_state = STATE_FINISH_TRACK;
            }
            break;

        case STATE_FINISH_TRACK:
            while(angle9 > SERVO9_INIT) { angle9--; setAngle270(SERVO9_CH, angle9); LD14_Parse(); delay_ms(DELAY_STEP/3); }
            LD14_Parse();
            delay_ms(3000);
            
            while(angle11 > SERVO11_INIT){ angle11--; setAngle359(SERVO11_CH, angle11); LD14_Parse(); delay_ms(DELAY_STEP); }
            while(angle0 < SERVO0_INIT){ angle0++; setAngle270(SERVO0_CH, angle0); LD14_Parse(); delay_ms(DELAY_STEP); }
            while(angle3 < SERVO3_INIT){ angle3++; setAngle270(SERVO3_CH, angle3); LD14_Parse(); delay_ms(DELAY_STEP); }
            while(angle5 > SERVO5_HOME){ angle5--; setAngle270(SERVO5_CH, angle5); LD14_Parse(); delay_ms(DELAY_STEP); }

            UART6_printf("All processes done, servos reset\r\n");
            sys_state = STATE_IDLE;
            break;

        case STATE_FINISH: cx = 0; cy = 0; area = 0; while(1); break;
        case STATE_IDLE: 
            if(cx != 0 && cy != 0) { sys_state = STATE_HOR_CENTER; UART6_printf("Target detected, start working\r\n"); } 
            break;
        default: break;
    }
}

/************************ 3. 激光雷达数据解析 ************************/
void LD14_Parse(void)
{
    // 模块未使能直接返回
    if(!lidar_en) return;
    
    // 单帧遍历，找到第一个有效帧即处理
    for(uint16_t i=0; i<LIDAR_RX_CNT-1; i++)
    {
        if(LIDAR_RX_BUF[i]==LD14_HEADER1 && LIDAR_RX_BUF[i+1]==LD14_HEADER2)
        {
            if(i + LD14_FRAME_LEN <= LIDAR_RX_CNT)
            {
                uint8_t *frame = &LIDAR_RX_BUF[i];
                uint16_t sa = (frame[5]<<8)|frame[4];
                uint16_t ea = (frame[43]<<8)|frame[42];
                float step = (ea - sa)/11.0f;
                frame_cnt++;

                for(uint8_t j=0; j<LD14_POINT_NUM; j++)
                {
                    uint16_t d = frame[6+j*3] | (frame[7+j*3]<<8);
                    float ang = (sa + step*j)/100.0f;
                    int8_t idx = get_idx(ang);

                    if(idx<0) continue;
                    if(d >= MIN_DIST && d <= MAX_DIST)
                    {
                        dist_sum[idx] += d;
                        dist_valid[idx]++;
                    }
                }

                // 累计3圈后计算一次间隙
                if(frame_cnt >= ONE_CYCLE_FRAME * LIDAR_3_CYCLE)
                {
                    float raw_gap = calc_gap_raw();
                    if(raw_gap > 0) gap_filter_output(raw_gap);
                    reset_all();
                }

                // 处理完一帧即清空缓冲区，返回
                uart5_clear_buf();
                return;
            }
        }
    }
    
    // 缓冲区数据过多溢出保护
    if(LIDAR_RX_CNT > 200) uart5_clear_buf();
}

/************************ 4. 热成像命令发送 ************************/
void mlx90640_send_cmd(uint8_t *cmd, uint8_t len)
{
    for(uint8_t i = 0; i < len; i++)
    {
        while(USART_GetFlagStatus(USART2, USART_FLAG_TXE) == RESET);
        USART_SendData(USART2, cmd[i]);
    }
}

/************************ 5. 蓝牙指令解析 ************************/
void bluetooth_parse(void)
{
    // 回显收到的数据
    USART6_SendData(USART6_RX_BUFF, USART6_RX_LEN);
    
    // 长度不足直接返回
    if(USART6_RX_LEN < 1)
    {
        uart6_clear_buf();
        return;
    }
    
    uint8_t cmd1 = USART6_RX_BUFF[0];
    uint8_t cmd2 = USART6_RX_LEN >= 2 ? USART6_RX_BUFF[1] : 0;
    
    // 模式切换
    if(cmd1 == 'M')
    {
        if(cmd2 == '0')
        {
            sys_mode = MODE_AUTO;
            servo0_run = servo3_run = servo5_run = 0;
            servo7_run = servo9_run = servo11_run = 0;
            UART6_printf("Switch to Auto Mode\r\n");
            USART6_SendData((uint8_t *)"Auto Mode OK\r\n", 14);
        }
        else if(cmd2 == '1')
        {
            sys_mode = MODE_MANUAL;
            sys_state = STATE_IDLE;
            cx = cy = area = 0;
            servo0_run = servo3_run = servo5_run = 0;
            servo7_run = servo9_run = servo11_run = 0;
            UART6_printf("Switch to Manual Mode\r\n");
            USART6_SendData((uint8_t *)"Manual Mode OK\r\n", 16);
        }
        uart6_clear_buf();
        return;
    }

    // ========== 模块启停控制指令 ==========
    // SGP30开启：CO2
    if(USART6_RX_LEN >= 3 && cmd1 == 'C' && cmd2 == 'O' && USART6_RX_BUFF[2] == '2')
    {
        sgp30_en = 1;
        UART6_printf("SGP30 Sensor Enabled\r\n");
        USART6_SendData((uint8_t *)"SGP30 Start OK\r\n", 17);
        uart6_clear_buf();
        return;
    }
    // SGP30关闭：COT
    if(USART6_RX_LEN >= 3 && cmd1 == 'C' && cmd2 == 'O' && USART6_RX_BUFF[2] == 'T')
    {
        sgp30_en = 0;
        UART6_printf("SGP30 Sensor Disabled\r\n");
        USART6_SendData((uint8_t *)"SGP30 Stop OK\r\n", 16);
        uart6_clear_buf();
        return;
    }

    // 热成像关闭：RCXT（长指令在前，避免前缀拦截）
    if(USART6_RX_LEN >= 4 && cmd1 == 'R' && cmd2 == 'C' && USART6_RX_BUFF[2] == 'X' && USART6_RX_BUFF[3] == 'T')
    {
        thermal_en = 0;
        UART6_printf("Thermal Camera Disabled\r\n");
        USART6_SendData((uint8_t *)"Thermal Stop OK\r\n", 17);
        uart6_clear_buf();
        return;
    }
    // 热成像开启：RCX
    if(USART6_RX_LEN >= 3 && cmd1 == 'R' && cmd2 == 'C' && USART6_RX_BUFF[2] == 'X')
    {
        thermal_en = 1;
        UART6_printf("Thermal Camera Enabled\r\n");
        USART6_SendData((uint8_t *)"Thermal Start OK\r\n", 18);
        uart6_clear_buf();
        return;
    }

    // 激光雷达开启：LD1
    if(USART6_RX_LEN >= 3 && cmd1 == 'L' && cmd2 == 'D' && USART6_RX_BUFF[2] == '1')
    {
        lidar_en = 1;
        UART6_printf("LD14 Lidar Enabled\r\n");
        USART6_SendData((uint8_t *)"Lidar Start OK\r\n", 16);
        uart6_clear_buf();
        return;
    }
    // 激光雷达关闭：LDT
    if(USART6_RX_LEN >= 3 && cmd1 == 'L' && cmd2 == 'D' && USART6_RX_BUFF[2] == 'T')
    {
        lidar_en = 0;
        UART6_printf("LD14 Lidar Disabled\r\n");
        USART6_SendData((uint8_t *)"Lidar Stop OK\r\n", 15);
        uart6_clear_buf();
        return;
    }
    // ==============================================
    
    // 非手动模式不响应舵机控制
    if(sys_mode != MODE_MANUAL)
    {
        uart6_clear_buf();
        return;
    }
    
    // 0号舵机
    if(cmd1 == 'S' && cmd2 == '1') { servo0_run = 1;  USART6_SendData((uint8_t *)"Servo0 +\r\n", 11); }
    if(cmd1 == 'X' && cmd2 == '1') { servo0_run = 2; USART6_SendData((uint8_t *)"Servo0 -\r\n", 11); }
    
    // 3号舵机
    if(cmd1 == 'S' && cmd2 == '2') { servo3_run = 2; USART6_SendData((uint8_t *)"Servo3 +\r\n", 11); }
    if(cmd1 == 'X' && cmd2 == '2') { servo3_run = 1; USART6_SendData((uint8_t *)"Servo3 -\r\n", 11); }
    
    // 5号舵机
    if(cmd1 == 'S' && cmd2 == '3') { servo5_run = 1; USART6_SendData((uint8_t *)"Servo5 +\r\n", 11); }
    if(cmd1 == 'X' && cmd2 == '3') { servo5_run = 2; USART6_SendData((uint8_t *)"Servo5 -\r\n", 11); }
    
    // 7号舵机
    if(cmd1 == 'S' && cmd2 == '4') { servo7_run = 1; USART6_SendData((uint8_t *)"Servo7 +\r\n", 11); }
    if(cmd1 == 'X' && cmd2 == '4') { servo7_run = 2; USART6_SendData((uint8_t *)"Servo7 -\r\n", 11); }
    
    // 9号舵机（夹爪）
    if(cmd1 == 'A' && cmd2 == '1') { servo9_run = 1; USART6_SendData((uint8_t *)"Servo9 +\r\n", 11); }
    if(cmd1 == 'B' && cmd2 == '1') { servo9_run = 2; USART6_SendData((uint8_t *)"Servo9 -\r\n", 11); }
    
    // 11号舵机（旋转）
    if(cmd1 == 'Z' && cmd2 == '1') { servo11_run = 1; USART6_SendData((uint8_t *)"Servo11 +\r\n", 12); }
    if(cmd1 == 'Y' && cmd2 == '1') { servo11_run = 2; USART6_SendData((uint8_t *)"Servo11 -\r\n", 12); }
    
    // 单舵机停止
    if(cmd1 == 'T' && cmd2 == '1') { servo11_run = 0; USART6_SendData((uint8_t *)"Servo11 STOP\r\n", 14); }
    if(cmd1 == 'T' && cmd2 == '2') { servo0_run = 0; USART6_SendData((uint8_t *)"Servo0 STOP\r\n", 13); }
    if(cmd1 == 'T' && cmd2 == '3') { servo3_run = 0; USART6_SendData((uint8_t *)"Servo3 STOP\r\n", 13); }
    if(cmd1 == 'T' && cmd2 == '4') { servo5_run = 0; USART6_SendData((uint8_t *)"Servo5 STOP\r\n", 13); }
    
    // 全部停止
    if(cmd1 == 'T' && (USART6_RX_LEN == 1 || cmd2 == '\r' || cmd2 == '\n'))
    {
        servo0_run = servo3_run = servo5_run = 0;
        servo7_run = servo9_run = servo11_run = 0;
        UART6_printf("All Servo STOP\r\n");
        USART6_SendData((uint8_t *)"All STOP\r\n", 10);
    }
    
    uart6_clear_buf();
}

/************************ 6. 手动模式舵机运行处理 ************************/
void manual_servo_process(void)
{
    // 0号舵机
    if(servo0_run == 1) {
        if(angle0 < MANUAL_ANGLE_MAX_270) { angle0++; setAngle270(0, angle0); delay_ms(MANUAL_DELAY); }
        else { servo0_run = 0; UART6_printf("Servo0 Reach Max\r\n"); }
    }
    if(servo0_run == 2) {
        if(angle0 > MANUAL_ANGLE_MIN_270) { angle0--; setAngle270(0, angle0); delay_ms(MANUAL_DELAY); }
        else { servo0_run = 0; UART6_printf("Servo0 Reach Min\r\n"); }
    }
    
    // 3号舵机
    if(servo3_run == 1) {
        if(angle3 < SERVO3_MANUAL_MAX) { angle3++; setAngle270(3, angle3); delay_ms(MANUAL_DELAY); }
        else { servo3_run = 0; UART6_printf("Servo3 Reach Max\r\n"); }
    }
    if(servo3_run == 2) {
        if(angle3 > SERVO3_MANUAL_MIN) { angle3--; setAngle270(3, angle3); delay_ms(MANUAL_DELAY); }
        else { servo3_run = 0; UART6_printf("Servo3 Reach Min\r\n"); }
    }
    
    // 5号舵机
    if(servo5_run == 1) {
        if(angle5 < SERVO5_MANUAL_MAX) { angle5++; setAngle270(5, angle5); delay_ms(MANUAL_DELAY); }
        else { servo5_run = 0; UART6_printf("Servo5 Reach Max\r\n"); }
    }
    if(servo5_run == 2) {
        if(angle5 > SERVO5_MANUAL_MIN) { angle5--; setAngle270(5, angle5); delay_ms(MANUAL_DELAY); }
        else { servo5_run = 0; UART6_printf("Servo5 Reach Min\r\n"); }
    }
    
    // 7号舵机
    if(servo7_run == 1) {
        if(angle7 < MANUAL_ANGLE_MAX_270) { angle7++; setAngle270(7, angle7); delay_ms(MANUAL_DELAY); }
        else { servo7_run = 0; UART6_printf("Servo7 Reach Max\r\n"); }
    }
    if(servo7_run == 2) {
        if(angle7 > MANUAL_ANGLE_MIN_270) { angle7--; setAngle270(7, angle7); delay_ms(MANUAL_DELAY); }
        else { servo7_run = 0; UART6_printf("Servo7 Reach Min\r\n"); }
    }
    
    // 9号舵机（夹爪）
    if(servo9_run == 1) {
        if(angle9 < SERVO9_TARGET) { angle9++; setAngle270(9, angle9); delay_ms(MANUAL_DELAY/4); }
        else { servo9_run = 0; UART6_printf("Servo9 Reach Max\r\n"); }
    }
    if(servo9_run == 2) {
        if(angle9 > SERVO9_INIT) { angle9--; setAngle270(9, angle9); delay_ms(MANUAL_DELAY/4); }
        else { servo9_run = 0; UART6_printf("Servo9 Reach Min\r\n"); }
    }
    
    // 11号舵机（旋转）
    if(servo11_run == 1) {
        if(angle11 < MANUAL_ANGLE_MAX_359) { angle11++; setAngle359(11, angle11); delay_ms(MANUAL_DELAY); }
        else { servo11_run = 0; UART6_printf("Servo11 Reach Max\r\n"); }
    }
    if(servo11_run == 2) {
        if(angle11 > MANUAL_ANGLE_MIN_359) { angle11--; setAngle359(11, angle11); delay_ms(MANUAL_DELAY); }
        else { servo11_run = 0; UART6_printf("Servo11 Reach Min\r\n"); }
    }
}