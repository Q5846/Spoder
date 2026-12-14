#include "init.h"
#include "yun2.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <stdarg.h>
#include <math.h>

/************************ �̶����ƺ��� ************************/
void ji()
{
    setAngle270(servoji1, 65);
    setAngle270(servoji3, 200);
    setAngle270(servoji2, 170);
    setAngle270(servoji4, 70);
    setAngle270(servoji6, 130);
    setAngle270(servoji5, 0);
}

void jiy()
{
    setAngle270(servoji1, 245);
    setAngle270(servoji3, 200);
    setAngle270(servoji2, 140);
    setAngle270(servoji4, 10);
    setAngle270(servoji6, 130);
    DEVICE_DELAY_US(1000000);
    setAngle270(servoji5, 20);
}

/************************ ȫ�ֱ������� ************************/
uint8_t sys_mode = MODE_AUTO;

// �ֶ�ģʽ������б�־
uint8_t servo0_run = 0;
uint8_t servo3_run = 0;
uint8_t servo5_run = 0;
uint8_t servo7_run = 0;
uint8_t servo9_run = 0;
uint8_t servo11_run = 0;

// ����Ƕȱ���
uint16_t angle11 = SERVO11_INIT;
uint16_t angle3  = SERVO3_INIT;
uint16_t angle0  = SERVO0_INIT;
uint16_t angle5  = SERVO5_HOME;
uint16_t angle9  = SERVO9_INIT;
uint16_t angle7  = SERVO7_INIT;

// �Զ�ģʽ״̬����
SYSTEM_STATE sys_state = STATE_IDLE;
uint8_t hor_stable_cnt = 0;
uint8_t ver_stable_cnt = 0;
uint16_t cx = 0, cy = 0, area = 0;

// �ȳ������ݻ�����
uint8_t data_buf[1544];

// ģ��ʹ�ܱ�־λ
uint8_t sgp30_en = 0;   // SGP30������ʹ�ܱ�־
uint8_t thermal_en = 0;  // �ȳ���ģ��ʹ�ܱ�־
uint8_t lidar_en = 1;    /* LD14 on by default; send 'L0' to disable */

/************************ �����״��ڲ���̬����/���� ************************/
/* ===================== LD14 lidar state ===================== */
/* One slot per degree across MIN_ANGLE..MAX_ANGLE. Value is the nearest
   return seen in the current sweep (mm). 0 = no echo. */
static uint16_t ld14_dist[ANGLE_COUNT];
static uint16_t ld14_pts    = 0;      /* points accepted this sweep */
static uint16_t ld14_frames = 0;      /* valid frames since boot (diag) */
static uint16_t ld14_badcrc = 0;      /* CRC failures since boot (diag) */
static int16_t  ld14_front  = 0;      /* nearest return, 165..195 deg */
static int16_t  ld14_left   = 0;      /* nearest return, 135..164 deg */
static int16_t  ld14_right  = 0;      /* nearest return, 196..225 deg */
static float    ld14_gap    = 0.0f;   /* filtered passage width, mm */

static float gap_history[GAP_FILTER_CNT] = {0};
static uint8_t gap_idx = 0;
static uint8_t gap_fill = 0;          /* valid samples collected so far */

/* CRC8, poly 0x4D, init 0x00 - same as the LD14/LD06 frame tail */
static uint8_t ld14_crc8(const uint8_t *p, uint8_t len)
{
    uint8_t crc = 0;
    for(uint8_t i = 0; i < len; i++)
    {
        crc ^= p[i];
        for(uint8_t b = 0; b < 8; b++)
            crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x4D) : (uint8_t)(crc << 1);
    }
    return crc;
}

int16_t LD14_FrontDist(void) { return ld14_front; }
int16_t LD14_LeftDist(void)  { return ld14_left;  }
int16_t LD14_RightDist(void) { return ld14_right; }
float   LD14_GapWidth(void)  { return ld14_gap;   }

uint8_t LD14_Blocked(void)
{
    return (ld14_front > 0 && ld14_front < WARNING_DIST) ? 1 : 0;
}

static void ld14_put(float ang, uint16_t d)
{
    int idx = (int)(ang + 0.5f) - (int)MIN_ANGLE;
    if(idx < 0 || idx >= ANGLE_COUNT) return;      /* outside 135..225 */
    if(ld14_dist[idx] == 0 || d < ld14_dist[idx]) ld14_dist[idx] = d;
    ld14_pts++;
}

static void ld14_min_in(int a0, int a1, int16_t *out)
{
    int16_t best = 0;
    for(int a = a0; a <= a1; a++)
    {
        int i = a - (int)MIN_ANGLE;
        if(i < 0 || i >= ANGLE_COUNT) continue;
        if(ld14_dist[i] && (best == 0 || ld14_dist[i] < best))
            best = (int16_t)ld14_dist[i];
    }
    *out = best;
}

/* Passage width: horizontal distance between the nearest echo on the left
   half and the nearest echo on the right half, both measured from 180 deg. */
static float ld14_gap_raw(void)
{
    int center = 180 - (int)MIN_ANGLE;
    int L = -1, R = -1;
    float Ld = 0.0f, Rd = 0.0f;

    for(int i = center; i >= 0; i--)
        if(ld14_dist[i]) { L = i; Ld = (float)ld14_dist[i]; break; }
    for(int i = center; i < ANGLE_COUNT; i++)
        if(ld14_dist[i]) { R = i; Rd = (float)ld14_dist[i]; break; }

    if(L < 0 || R < 0) return 0.0f;

    {
        float th1 = (MIN_ANGLE + (float)L - 180.0f) * 3.14159265f / 180.0f;
        float th2 = (MIN_ANGLE + (float)R - 180.0f) * 3.14159265f / 180.0f;
        return fabsf(Rd * sinf(th2) - Ld * sinf(th1));
    }
}

/* Called once per completed sweep: refresh the sector minima, filter the
   gap, push one block of text to the HMI, then start a new sweep. */
static void ld14_report(void)
{
    float raw;

    ld14_min_in(165, 195, &ld14_front);
    ld14_min_in(135, 164, &ld14_left);
    ld14_min_in(196, 225, &ld14_right);

    raw = ld14_gap_raw();
    if(raw > 0.0f)
    {
        float sum = 0.0f;
        gap_history[gap_idx++] = raw;
        if(gap_idx >= GAP_FILTER_CNT) gap_idx = 0;
        /* warm-up: average over valid samples only, otherwise the first
           readings are dragged down by the zero-initialised slots */
        if(gap_fill < GAP_FILTER_CNT) gap_fill++;
        for(int i = 0; i < gap_fill; i++) sum += gap_history[i];
        ld14_gap = sum / (float)gap_fill;
    }

    UART6_printf("\r\n===== LD14 =====\r\n");
    UART6_printf("F:%d L:%d R:%d mm\r\n", ld14_front, ld14_left, ld14_right);
    UART6_printf("pts:%u crc_err:%u frames:%u\r\n",
                 ld14_pts, ld14_badcrc, ld14_frames);
    UART6_printf("Gap %.0f mm  %s\r\n", ld14_gap,
                 (ld14_gap > (float)ROBOT_WIDTH) ? "ZB1" : "BZ1");
    UART6_printf("Blocked %s\r\n", LD14_Blocked() ? "YES" : "no");
    UART6_printf("================\r\n");

    memset(ld14_dist, 0, sizeof(ld14_dist));
    ld14_pts = 0;
}

/************************ 1. �Ӿ����ݽ��� ************************/
/************************ 0. vision target (OpenMV -> USART1) ************************/
/* Frame: "<type>,<cx>,<cy>,<w>,<h>\r\n"   type: P=person R=red G=green B=blue
   All coordinates use the 400x400 image frame. "N\r\n" clears the target. */
#define VW_CENTER_X        200
#define VW_CENTER_DEAD     30       /* allowed horizontal error, pixels */
#define VW_PERSON_AREA     48000UL  /* person close enough: 30% of 400x400 */
#define VW_BLOCK_AREA      8000UL   /* block close enough: 5% of 400x400 */
#define VW_STEP_MS         200      /* pause between gait steps */
#define VW_LOST_ROUNDS     4        /* no new frame for N rounds -> target lost */

static uint8_t  vw_type = 0;        /* 0=none 1=person 2=red 3=green 4=blue */
static uint16_t vw_cx = 0, vw_cy = 0, vw_w = 0, vw_h = 0;
static uint8_t  vw_seq = 0;
static uint8_t  vw_done = 0;        /* 1 = task done, hold until 'r' received */
static uint16_t vw_rx_cnt = 0;      /* valid target frames received (diagnostic) */

static void vw_parse_target(char *s)
{
    char t = s[0];
    char *p = strchr(s, ',');
    if(p == 0) return;
    p++;
    vw_cx = (uint16_t)atoi(p);
    p = strchr(p, ','); if(p == 0) return; p++;
    vw_cy = (uint16_t)atoi(p);
    p = strchr(p, ','); if(p == 0) return; p++;
    vw_w  = (uint16_t)atoi(p);
    p = strchr(p, ','); if(p == 0) return; p++;
    vw_h  = (uint16_t)atoi(p);

    if(t == 'P')      vw_type = 1;
    else if(t == 'R') vw_type = 2;
    else if(t == 'G') vw_type = 3;
    else if(t == 'B') vw_type = 4;
    else return;

    vw_seq++;
    vw_rx_cnt++;
    /* link diagnostic: first frame proves wiring, then one line every 20 frames */
    if(vw_rx_cnt == 1)
        UART6_printf("VISION: link up, first frame %c,%u,%u,%u,%u\r\n",
                     t, vw_cx, vw_cy, vw_w, vw_h);
    else if(vw_rx_cnt % 20 == 0)
        UART6_printf("VISION: rx#%u %c cx=%u cy=%u w=%u h=%u\r\n",
                     vw_rx_cnt, t, vw_cx, vw_cy, vw_w, vw_h);
}

void UART_Parse_Vision_Data(void)
{
    extern uint8_t run_a_flag;   /* defined in app/init.c, consumed by flag() */

    if(sys_state == STATE_FINISH) return;
    if(USART1_RX_FINISH == 0) return;

    /* OpenMV direct command on USART1: first byte is a letter -> motion flag.
       a=forward b=back g=left z=right x=stop (same as LoRa command letters).
       Frames starting with a digit still go through the vision parser below. */
    if(USART1_RX_CNT > 0)
    {
        uint8_t c = USART1_RX_BUF[0];
        if((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z'))
        {
            if(strchr((char*)USART1_RX_BUF, ',') != 0)
            {
                vw_parse_target((char*)USART1_RX_BUF);   /* target frame */
            }
            else
            {
                switch(c)
                {
                    case 'a': run_a_flag = 1; break;
                    case 'b': run_a_flag = 2; break;
                    case 'g': run_a_flag = 5; break;
                    case 'z': run_a_flag = 6; break;
                    case 'x': run_a_flag = 0; break;
                    case 'N': vw_type = 0;    break;   /* no target */
                    case 'r': vw_type = 0; vw_done = 0; break;  /* reset task */
                    default:  break;
                }
            }
            USART1_RX_CNT = 0;
            USART1_RX_FINISH = 0;
            memset(USART1_RX_BUF, 0, 32);
            return;
        }
    }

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

/************************ 2. ��е���Զ�״̬�� ************************/
void System_Run(void)
{
    switch(sys_state)
    {
        // ========== ǰ5��״̬��ȫ�������� ==========
        // ״̬1��ˮƽ���ж�׼
        case STATE_HOR_CENTER:
            if(cx == 0) { hor_stable_cnt = 0; sys_state = STATE_IDLE; UART6_printf("Horizontal: Target lost\r\n"); break; }
            // Ŀ�������� �� ��ת������ת
            if(cx < 320 - CENTER_DEAD) {
                hor_stable_cnt = 0;
                angle11 = (angle11 < SERVO11_RIGHT) ? angle11+1 : SERVO11_RIGHT;
                setAngle270(SERVO11_CH, angle11);
                LD14_Parse();
                delay_ms(DELAY_STEP);
            }
            // Ŀ�����Ұ�� �� ��ת������ת
            else if(cx > 320 + CENTER_DEAD) {
                hor_stable_cnt = 0;
                angle11 = (angle11 > SERVO11_LEFT) ? angle11-1 : SERVO11_LEFT;
                setAngle270(SERVO11_CH, angle11);
                LD14_Parse();
                delay_ms(DELAY_STEP);
            }
            // �Ա�֡��
            else {
                hor_stable_cnt++;
                if(hor_stable_cnt >= STABLE_CNT) {
                    hor_stable_cnt = 0; sys_state = STATE_VER_CENTER;
                    UART6_printf("Horizontal: Centered\r\n");
                }
            }
            break;

        // ״̬2����ֱ���ж�׼
        case STATE_VER_CENTER:
            if(cx == 0 || cy == 0) { ver_stable_cnt = 0; sys_state = STATE_IDLE; UART6_printf("Vertical: Target lost\r\n"); break; }
            // ƫ�ϣ�����̧�������߼����䣩
            if(cy < 240 - CENTER_DEAD) {
                ver_stable_cnt = 0;
                if(angle3 > SERVO3_UP) { angle3--; setAngle270(SERVO3_CH, angle3); }
                LD14_Parse();
                delay_ms(DELAY_STEP);
            }
            // ƫ�£�����ѹ�������߼����䣩
            else if(cy > 240 + CENTER_DEAD) {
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

        // ״̬3�����������0��ǰ��
        case STATE_AREA_ADJUST:
            if(cx == 0 || cy == 0) { sys_state = STATE_IDLE; UART6_printf("Forward: Target lost\r\n"); break; }
            // 0����ǰ��
            if(angle0 > SERVO0_TARGET) { angle0--; setAngle270(SERVO0_CH, angle0); }
            LD14_Parse();
            delay_ms(DELAY_STEP);
            // ǰ�����΢�����ң���ת�߼���
            if(cx < 320 - CENTER_DEAD) { angle11 = (angle11 < SERVO11_RIGHT) ? angle11+1 : SERVO11_RIGHT; setAngle270(SERVO11_CH, angle11); LD14_Parse(); delay_ms(DELAY_STEP+10); }
            else if(cx > 320 + CENTER_DEAD) { angle11 = (angle11 > SERVO11_LEFT) ? angle11-1 : SERVO11_LEFT; setAngle270(SERVO11_CH, angle11); LD14_Parse(); delay_ms(DELAY_STEP+10); }

            // ǰ�����΢�����£����򲻱䣩
            if(cy < 240 - CENTER_DEAD) { if(angle3 > SERVO3_UP) { angle3--; setAngle270(SERVO3_CH, angle3); } LD14_Parse(); delay_ms(DELAY_STEP); }
            else if(cy > 240 + CENTER_DEAD) { if(angle3 < SERVO3_DOWN) { angle3++; setAngle270(SERVO3_CH, angle3); } LD14_Parse(); delay_ms(DELAY_STEP); }
            // �쵽�����㹻��ʱֹͣ
            if(area >= AREA_MAX) { sys_state = STATE_GRAB; UART6_printf("Distance OK, start grabbing\r\n"); }
            break;

        // ״̬4��С��΢��
        case STATE_GRAB:
            // С����̧�������С��һ��ֵʱֹͣ��̧
            if(area < AREA_MIN) { sys_state = STATE_ACTION; UART6_printf("Start clamping\r\n"); break; }
            if(angle5 < SERVO5_TARGET) { angle5++; setAngle270(SERVO5_CH, angle5); }
            LD14_Parse();
            delay_ms(DELAY_STEP);
            break;

        // ״̬5����צ��ȡ���ڲ��߼���ȫ���������޸ĳ�����ת��
        case STATE_ACTION:
            // ��ȡ
            while(angle9 < SERVO9_TARGET) { angle9++; setAngle270(SERVO9_CH, angle9); LD14_Parse(); delay_ms(DELAY_STEP/3); }
            LD14_Parse();
            delay_ms(500);//��ȡʱ��
            UART6_printf("Clamping done, reset other servos\r\n");
            sys_state = STATE_RESET_AFTER_GRAB;
            break;

        // ״̬6����ȡ��ɺ󣬸�λ��9��������ж��
        case STATE_RESET_AFTER_GRAB:
            // 11����ת�����λ����ʼ�Ƕ�
            while(angle11 != SERVO11_INIT)
            {
                if(angle11 > SERVO11_INIT) angle11--;
                else angle11++;
                setAngle359(SERVO11_CH, angle11);
                LD14_Parse();
                delay_ms(DELAY_STEP);
            }
            // 0�Ŵ�۶����λ����ʼ�Ƕ�
            while(angle0 != SERVO0_INIT)
            {
                if(angle0 > SERVO0_INIT) angle0--;
                else angle0++;
                setAngle270(SERVO0_CH, angle0);
                LD14_Parse();
                delay_ms(DELAY_STEP);
            }
            // 3�ż�ؽڶ����λ����ʼ�Ƕ�
            while(angle3 != SERVO3_INIT)
            {
                if(angle3 > SERVO3_INIT) angle3--;
                else angle3++;
                setAngle270(SERVO3_CH, angle3);
                LD14_Parse();
                delay_ms(DELAY_STEP);
            }
            // 5��С�۶����λ����ʼ�Ƕ�
            while(angle5 != SERVO5_HOME)
            {
                if(angle5 > SERVO5_HOME) angle5--;
                else angle5++;
                setAngle270(SERVO5_CH, angle5);
                LD14_Parse();
                delay_ms(DELAY_STEP);
            }
            // 7�ŵ��������λ����ʼ�Ƕ�
            while(angle7 != SERVO7_INIT)
            {
                if(angle7 > SERVO7_INIT) angle7--;
                else angle7++;
                setAngle270(servoji6, angle7);
                LD14_Parse();
                delay_ms(DELAY_STEP);
            }
            
            UART6_printf("All servos reset, grip holding\r\n");
            sys_state = STATE_HOLD;
            break;
        // ״̬7�����ּ�ȡ��̬��������������
        case STATE_HOLD:
            // ��ִ���κζ���������������ּн���̬
            break;
        case STATE_FINISH: cx = 0; cy = 0; area = 0; while(1); break;
        case STATE_IDLE: 
            if(cx != 0 && cy != 0) { sys_state = STATE_HOR_CENTER; UART6_printf("Target detected, start working\r\n"); } 
            break;
        default: break;
    }
}

/************************ 3. �����״����ݽ��� ************************/
void LD14_Parse(void)
{
    uint16_t n = LIDAR_RX_CNT;
    uint16_t i = 0;
    uint16_t got = 0;
    static uint16_t last_sa = 0;
    static uint8_t  wrapped = 0;
    static uint16_t noframe = 0;

    if(!lidar_en)
    {
        if(n > 200) uart5_clear_buf();
        return;
    }
    if(n < LD14_FRAME_LEN) return;

    /* Consume the WHOLE buffer per call. At 115200 baud the lidar delivers
       roughly 50 frames per 200 ms main-loop round, so parsing one frame and
       flushing (the old behaviour) threw away more than 90% of the data. */
    while(i + LD14_FRAME_LEN <= n)
    {
        if(LIDAR_RX_BUF[i] == LD14_HEADER1 && LIDAR_RX_BUF[i+1] == LD14_HEADER2)
        {
            uint8_t *f = &LIDAR_RX_BUF[i];

            if(ld14_crc8(f, 46) == f[46])
            {
                uint16_t sa = (uint16_t)(f[4] | (f[5] << 8));
                uint16_t ea = (uint16_t)(f[42] | (f[43] << 8));
                int32_t  span = (int32_t)ea - (int32_t)sa;
                float    step;
                uint8_t  j;

                if(span < 0) span += 36000;        /* frame crosses 0 deg */
                step = (float)span / 11.0f;

                for(j = 0; j < LD14_POINT_NUM; j++)
                {
                    uint16_t d = (uint16_t)(f[6 + j * 3] | (f[7 + j * 3] << 8));
                    float ang = ((float)sa + step * (float)j) / 100.0f;

                    while(ang >= 360.0f) ang -= 360.0f;
                    while(ang < 0.0f)    ang += 360.0f;

                    if(d >= MIN_DIST && d <= MAX_DIST) ld14_put(ang, d);
                }

                /* start angle jumped backwards by more than 180 deg -> the
                   beam passed 360 deg, i.e. one full sweep just finished */
                if((uint32_t)sa + 18000U < (uint32_t)last_sa) wrapped = 1;
                last_sa = sa;

                ld14_frames++;
                got++;
                i += LD14_FRAME_LEN;
                continue;
            }
            ld14_badcrc++;
        }
        i++;                    /* lost sync, slide one byte and retry */
    }

    if(got)
    {
        uart5_clear_buf();                   /* everything parsed */
        noframe = 0;
    }
    else if(n >= LD14_FRAME_LEN)
    {
        /* Bytes keep arriving but nothing survives the header/CRC test.
           On LD14 that is nearly always a baud-rate mismatch (the module
           ships at 230400) or a floating RX pin. */
        uart5_clear_buf();
        if(++noframe >= 20)
        {
            noframe = 0;
            UART6_printf("LD14: %u bytes, no valid frame - check baud(115200/230400)/wiring\r\n", n);
        }
    }

    if(wrapped)
    {
        wrapped = 0;
        if(ld14_pts > 0) ld14_report();
    }
}

/************************ 4. �ȳ�������� ************************/
void mlx90640_send_cmd(uint8_t *cmd, uint8_t len)
{
    for(uint8_t i = 0; i < len; i++)
    {
        while(USART_GetFlagStatus(USART2, USART_FLAG_TXE) == RESET);
        USART_SendData(USART2, cmd[i]);
    }
}

/************************ 5. ����ָ����� ************************/
/************************ һ��ץȡ / �ɿ� (����, �������Ӿ�) ************************/
void arm_grab_once(void)
{
    UART6_printf("Grab: open gripper\r\n");
    while(angle9 > SERVO9_INIT) { angle9--; setAngle270(SERVO9_CH, angle9); delay_ms(GRAB_STEP / 3); }
    while(angle9 < SERVO9_INIT) { angle9++; setAngle270(SERVO9_CH, angle9); delay_ms(GRAB_STEP / 3); }
    delay_ms(300);

    UART6_printf("Grab: extend arm\r\n");
    while(angle0 > SERVO0_TARGET) { angle0--; setAngle270(SERVO0_CH, angle0); delay_ms(GRAB_STEP); }

    UART6_printf("Grab: lift forearm\r\n");
    while(angle5 < SERVO5_TARGET) { angle5++; setAngle270(SERVO5_CH, angle5); delay_ms(GRAB_STEP); }

    UART6_printf("Grab: clamp\r\n");
    while(angle9 < SERVO9_TARGET) { angle9++; setAngle270(SERVO9_CH, angle9); delay_ms(GRAB_STEP / 3); }
    delay_ms(500);

    UART6_printf("Grab: reset arm\r\n");
    while(angle0 != SERVO0_INIT) { if(angle0 > SERVO0_INIT) angle0--; else angle0++; setAngle270(SERVO0_CH, angle0); delay_ms(GRAB_STEP); }
    while(angle5 != SERVO5_HOME) { if(angle5 > SERVO5_HOME) angle5--; else angle5++; setAngle270(SERVO5_CH, angle5); delay_ms(GRAB_STEP); }
    while(angle3 != SERVO3_INIT) { if(angle3 > SERVO3_INIT) angle3--; else angle3++; setAngle270(SERVO3_CH, angle3); delay_ms(GRAB_STEP); }
    while(angle7 != SERVO7_INIT) { if(angle7 > SERVO7_INIT) angle7--; else angle7++; setAngle270(SERVO7_CH, angle7); delay_ms(GRAB_STEP); }
    while(angle11 != SERVO11_INIT) { if(angle11 > SERVO11_INIT) angle11--; else angle11++; setAngle359(SERVO11_CH, angle11); delay_ms(GRAB_STEP); }

    UART6_printf("Grab: done, holding\r\n");
}

void arm_release_once(void)
{
    UART6_printf("Release: open gripper\r\n");
    while(angle9 > SERVO9_INIT) { angle9--; setAngle270(SERVO9_CH, angle9); delay_ms(GRAB_STEP / 3); }
    UART6_printf("Release: done\r\n");
}

/************************ 6. vision walk: approach target, then grab ************************/
/* Called every main-loop round. Turns until the target is centered, then walks
   forward until its box is large enough. Person -> stop. Block -> grab once. */
void Vision_Walk_Process(void)
{
    static uint8_t lost = 0;
    static uint8_t last_seq = 0;
    static uint8_t stable = 0;
    static uint8_t hold_warned = 0;
    static uint8_t last_type = 0;
    int16_t  dx;
    uint32_t area, need;

    if(vw_done)
    {
        if(!hold_warned)
        {
            hold_warned = 1;
            UART6_printf("VISION: task done, holding (send 'r' to resume)\r\n");
        }
        return;
    }
    hold_warned = 0;

    /* target freshness: no new frame for N rounds -> treat as lost */
    if(vw_seq != last_seq) { last_seq = vw_seq; lost = 0; }
    else if(lost <= VW_LOST_ROUNDS) lost++;
    if(lost > VW_LOST_ROUNDS) vw_type = 0;

    if(vw_type == 0) { stable = 0; return; }

    if(vw_type != last_type)
    {
        last_type = vw_type;
        UART6_printf("VISION: locked type=%u cx=%u cy=%u w=%u h=%u\r\n",
                     vw_type, vw_cx, vw_cy, vw_w, vw_h);
    }

    dx = (int16_t)vw_cx - VW_CENTER_X;

    /* Camera image is rotated 180 deg (hmirror+vflip), so image-left is
       robot-right. Turn signs are swapped accordingly. */
    if(dx < -VW_CENTER_DEAD)                 /* target on image left = robot right */
    {
        stable = 0;
        x2(-20, 20, -20);
        delay_ms(VW_STEP_MS);
        return;
    }
    if(dx > VW_CENTER_DEAD)                  /* target on image right = robot left */
    {
        stable = 0;
        x2(20, 20, -20);
        delay_ms(VW_STEP_MS);
        return;
    }

    area = (uint32_t)vw_w * (uint32_t)vw_h;
    need = (vw_type == 1) ? VW_PERSON_AREA : VW_BLOCK_AREA;

    if(area >= need)
    {
        if(stable < 3) { stable++; delay_ms(100); return; }
        if(vw_type == 1)
        {
            UART6_printf("VISION: person reached, stop\r\n");
            vw_done = 1;
            return;
        }
        UART6_printf("VISION: block reached, grab\r\n");
        delay_ms(300);
        arm_grab_once();
        vw_done = 1;
        return;
    }

    stable = 0;
    x1(-20, 20, -20);                        /* step forward */
    delay_ms(VW_STEP_MS);
}

void bluetooth_parse(void)
{
    // �����յ�������
    USART6_SendData(USART6_RX_BUFF, USART6_RX_LEN);

    // ���Ȳ���ֱ�ӷ���
    if(USART6_RX_LEN < 1)
    {
        uart6_clear_buf();
        return;
    }

    uint8_t cmd1 = USART6_RX_BUFF[0];
    uint8_t cmd2 = USART6_RX_LEN >= 2 ? USART6_RX_BUFF[1] : 0;

    // ģʽ�л�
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

    // ========== һ��ץȡ / �ɿ� ==========
    if(cmd1 == 'G' && cmd2 == '1')
    {
        uart6_clear_buf();
        sys_state = STATE_IDLE;
        cx = cy = area = 0;
        hor_stable_cnt = ver_stable_cnt = 0;
        USART6_SendData((uint8_t *)"Grab start\r\n", 12);
        arm_grab_once();
        return;
    }
    if(cmd1 == 'G' && cmd2 == '0')
    {
        uart6_clear_buf();
        sys_state = STATE_IDLE;
        cx = cy = area = 0;
        hor_stable_cnt = ver_stable_cnt = 0;
        USART6_SendData((uint8_t *)"Release start\r\n", 15);
        arm_release_once();
        return;
    }

    // ========== ģ����ͣ����ָ�� ==========
    // SGP30������CO2
    if(USART6_RX_LEN >= 3 && cmd1 == 'C' && cmd2 == 'O' && USART6_RX_BUFF[2] == '2')
    {
        sgp30_en = 1;
        UART6_printf("SGP30 Sensor Enabled\r\n");
        USART6_SendData((uint8_t *)"SGP30 Start OK\r\n", 17);
        uart6_clear_buf();
        return;
    }
    // SGP30�رգ�COT
    if(USART6_RX_LEN >= 3 && cmd1 == 'C' && cmd2 == 'O' && USART6_RX_BUFF[2] == 'T')
    {
        sgp30_en = 0;
        UART6_printf("SGP30 Sensor Disabled\r\n");
        USART6_SendData((uint8_t *)"SGP30 Stop OK\r\n", 16);
        uart6_clear_buf();
        return;
    }

    // �ȳ���رգ�RCXT����ָ����ǰ������ǰ׺���أ�
    if(USART6_RX_LEN >= 4 && cmd1 == 'R' && cmd2 == 'C' && USART6_RX_BUFF[2] == 'X' && USART6_RX_BUFF[3] == 'T')
    {
        thermal_en = 0;
        UART6_printf("Thermal Camera Disabled\r\n");
        USART6_SendData((uint8_t *)"Thermal Stop OK\r\n", 17);
        uart6_clear_buf();
        return;
    }
    // �ȳ�������RCX
    if(USART6_RX_LEN >= 3 && cmd1 == 'R' && cmd2 == 'C' && USART6_RX_BUFF[2] == 'X')
    {
        thermal_en = 1;
        UART6_printf("Thermal Camera Enabled\r\n");
        USART6_SendData((uint8_t *)"Thermal Start OK\r\n", 18);
        uart6_clear_buf();
        return;
    }

    // �����״￪����LD1
    if(USART6_RX_LEN >= 3 && cmd1 == 'L' && cmd2 == 'D' && USART6_RX_BUFF[2] == '1')
    {
        lidar_en = 1;
        UART6_printf("LD14 Lidar Enabled\r\n");
        USART6_SendData((uint8_t *)"Lidar Start OK\r\n", 16);
        uart6_clear_buf();
        return;
    }
    // �����״�رգ�LDT
    if(USART6_RX_LEN >= 3 && cmd1 == 'L' && cmd2 == 'D' && USART6_RX_BUFF[2] == 'T')
    {
        lidar_en = 0;
        UART6_printf("LD14 Lidar Disabled\r\n");
        USART6_SendData((uint8_t *)"Lidar Stop OK\r\n", 15);
        uart6_clear_buf();
        return;
    }
    // ==============================================

    // ���ֶ�ģʽ����Ӧ�������
    if(sys_mode != MODE_MANUAL)
    {
        USART6_SendData((uint8_t *)"Need M1 first\r\n", 15);
        uart6_clear_buf();
        return;
    }

    // 0�Ŷ��
    if(cmd1 == 'S' && cmd2 == '1') { servo0_run = 1;  USART6_SendData((uint8_t *)"Servo0 +\r\n", 11); }
    if(cmd1 == 'X' && cmd2 == '1') { servo0_run = 2; USART6_SendData((uint8_t *)"Servo0 -\r\n", 11); }

    // 3�Ŷ��
    if(cmd1 == 'S' && cmd2 == '2') { servo3_run = 2; USART6_SendData((uint8_t *)"Servo3 +\r\n", 11); }
    if(cmd1 == 'X' && cmd2 == '2') { servo3_run = 1; USART6_SendData((uint8_t *)"Servo3 -\r\n", 11); }

    // 5�Ŷ��
    if(cmd1 == 'S' && cmd2 == '3') { servo5_run = 1; USART6_SendData((uint8_t *)"Servo5 +\r\n", 11); }
    if(cmd1 == 'X' && cmd2 == '3') { servo5_run = 2; USART6_SendData((uint8_t *)"Servo5 -\r\n", 11); }

    // 7�Ŷ��
    if(cmd1 == 'S' && cmd2 == '4') { servo7_run = 1; USART6_SendData((uint8_t *)"Servo7 +\r\n", 11); }
    if(cmd1 == 'X' && cmd2 == '4') { servo7_run = 2; USART6_SendData((uint8_t *)"Servo7 -\r\n", 11); }

    // 9�Ŷ������צ��
    if(cmd1 == 'A' && cmd2 == '1') { servo9_run = 1; USART6_SendData((uint8_t *)"Servo9 +\r\n", 11); }
    if(cmd1 == 'B' && cmd2 == '1') { servo9_run = 2; USART6_SendData((uint8_t *)"Servo9 -\r\n", 11); }

    // 11�Ŷ������ת��
    if(cmd1 == 'Z' && cmd2 == '1') { servo11_run = 1; USART6_SendData((uint8_t *)"Servo11 +\r\n", 12); }
    if(cmd1 == 'Y' && cmd2 == '1') { servo11_run = 2; USART6_SendData((uint8_t *)"Servo11 -\r\n", 12); }

    // �����ֹͣ
    if(cmd1 == 'T' && cmd2 == '1') { servo11_run = 0; USART6_SendData((uint8_t *)"Servo11 STOP\r\n", 14); }
    if(cmd1 == 'T' && cmd2 == '2') { servo0_run = 0; USART6_SendData((uint8_t *)"Servo0 STOP\r\n", 13); }
    if(cmd1 == 'T' && cmd2 == '3') { servo3_run = 0; USART6_SendData((uint8_t *)"Servo3 STOP\r\n", 13); }
    if(cmd1 == 'T' && cmd2 == '4') { servo5_run = 0; USART6_SendData((uint8_t *)"Servo5 STOP\r\n", 13); }
    if(cmd1 == 'T' && cmd2 == '5') { servo7_run = 0; USART6_SendData((uint8_t *)"Servo7 STOP\r\n", 13); }
    // ȫ��ֹͣ
    if(cmd1 == 'T' && (USART6_RX_LEN == 1 || cmd2 == '\r' || cmd2 == '\n'))
    {
        servo0_run = servo3_run = servo5_run = 0;
        servo7_run = servo9_run = servo11_run = 0;
        UART6_printf("All Servo STOP\r\n");
        USART6_SendData((uint8_t *)"All STOP\r\n", 10);
    }

    uart6_clear_buf();
}

/************************ 6. �ֶ�ģʽ������д��� ************************/
void manual_servo_process(void)
{
    // 0�Ŷ��
    if(servo0_run == 1) {
        if(angle0 < MANUAL_ANGLE_MAX_270) { angle0++; setAngle270(1, angle0); delay_ms(MANUAL_DELAY); }
        else { servo0_run = 0; UART6_printf("Servo0 Reach Max\r\n"); }
    }
    if(servo0_run == 2) {
        if(angle0 > MANUAL_ANGLE_MIN_270) { angle0--; setAngle270(1, angle0); delay_ms(MANUAL_DELAY); }
        else { servo0_run = 0; UART6_printf("Servo0 Reach Min\r\n"); }
    }

    // 3�Ŷ��
    if(servo3_run == 1) {
        if(angle3 < SERVO3_MANUAL_MAX) { angle3++; setAngle270(2, angle3); delay_ms(MANUAL_DELAY); }
        else { servo3_run = 0; UART6_printf("Servo3 Reach Max\r\n"); }
    }
    if(servo3_run == 2) {
        if(angle3 > SERVO3_MANUAL_MIN) { angle3--; setAngle270(2, angle3); delay_ms(MANUAL_DELAY); }
        else { servo3_run = 0; UART6_printf("Servo3 Reach Min\r\n"); }
    }

    // 5�Ŷ��
    if(servo5_run == 1) {
        if(angle5 < SERVO5_MANUAL_MAX) { angle5++; setAngle270(3, angle5); delay_ms(MANUAL_DELAY); }
        else { servo5_run = 0; UART6_printf("Servo5 Reach Max\r\n"); }
    }
    if(servo5_run == 2) {
        if(angle5 > SERVO5_MANUAL_MIN) { angle5--; setAngle270(3, angle5); delay_ms(MANUAL_DELAY); }
        else { servo5_run = 0; UART6_printf("Servo5 Reach Min\r\n"); }
    }

    // 7�Ŷ��
    if(servo7_run == 1) {
        if(angle7 < MANUAL_ANGLE_MAX_270) { angle7++; setAngle270(4, angle7); delay_ms(MANUAL_DELAY); }
        else { servo7_run = 0; UART6_printf("Servo7 Reach Max\r\n"); }
    }
    if(servo7_run == 2) {
        if(angle7 > MANUAL_ANGLE_MIN_270) { angle7--; setAngle270(4, angle7); delay_ms(MANUAL_DELAY); }
        else { servo7_run = 0; UART6_printf("Servo7 Reach Min\r\n"); }
    }

    // 9�Ŷ������צ��
    if(servo9_run == 1) {
        if(angle9 < SERVO9_TARGET) { angle9++; setAngle270(5, angle9); delay_ms(MANUAL_DELAY/4); }
        else { servo9_run = 0; UART6_printf("Servo9 Reach Max\r\n"); }
    }
    if(servo9_run == 2) {
        if(angle9 > SERVO9_INIT) { angle9--; setAngle270(5, angle9); delay_ms(MANUAL_DELAY/4); }
        else { servo9_run = 0; UART6_printf("Servo9 Reach Min\r\n"); }
    }

    // 11�Ŷ������ת��
    if(servo11_run == 1) {
        if(angle11 < MANUAL_ANGLE_MAX_359) { angle11++; setAngle359(0, angle11); delay_ms(MANUAL_DELAY); }
        else { servo11_run = 0; UART6_printf("Servo11 Reach Max\r\n"); }
    }
    if(servo11_run == 2) {
        if(angle11 > MANUAL_ANGLE_MIN_359) { angle11--; setAngle359(0, angle11); delay_ms(MANUAL_DELAY); }
        else { servo11_run = 0; UART6_printf("Servo11 Reach Min\r\n"); }
    }
}
