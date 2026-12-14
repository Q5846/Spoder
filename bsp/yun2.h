#ifndef __YUN2_H__
#define __YUN2_H__

#include "init.h"

#define servoji1   0
#define servoji2   1
#define servoji3   2
#define servoji4   3
#define servoji5   5
#define servoji6   4


/************************ �ⲿ�������� ************************/
// USART1 �Ӿ�����
extern uint8_t  USART1_RX_BUF[];
extern uint16_t USART1_RX_CNT;
extern uint8_t  USART1_RX_FINISH;

// �ȳ���
extern uint8_t  stata;
extern uint8_t  CHeck(uint8_t *data);

// UART5 �����״�
extern uint8_t  LIDAR_RX_BUF[];
extern uint16_t LIDAR_RX_CNT;
extern void     uart5_clear_buf(void);
extern void     UART5_printf(const char *format, ...);

// USART6 ����
extern uint8_t  USART6_RX_BUF[];
extern uint16_t USART6_RX_CNT;
extern uint8_t  USART6_RX_FINISH;
extern unsigned char USART6_RX_BUFF[];
extern unsigned char USART6_RX_FLAG;
extern unsigned char USART6_RX_LEN;
extern void     uart6_clear_buf(void);
extern void     USART6_SendData(uint8_t *buf, uint16_t len);

/************************ �����ֶ��������� ************************/
#define MANUAL_DELAY           45      //�ٶȣ�Խ��Խ��
#define MANUAL_ANGLE_MAX_270   225     //������Ƕ�
#define MANUAL_ANGLE_MIN_270   1      //�����С�Ƕ�
#define MANUAL_ANGLE_MAX_359   260
#define MANUAL_ANGLE_MIN_359   100

#define SERVO5_MANUAL_MAX      225
#define SERVO5_MANUAL_MIN      55
#define SERVO3_MANUAL_MAX      155
#define SERVO3_MANUAL_MIN      55

// ϵͳ����ģʽ
#define MODE_AUTO   0
#define MODE_MANUAL 1

/************************ ��е���Զ�ģʽ���� ************************/
#define DELAY_STEP         40            //����ٶ�
#define CENTER_DEAD        10            //���������ֵ
#define STABLE_CNT         6             //��׼����֡���Ĵ���
#define POWER_ON_DELAY     1000
#define WAIT_BEFORE_TRACK  2000

// ���ͨ����Ƕȶ���
#define SERVO11_CH     0   //11�Ŷ��
#define SERVO11_INIT   35  //��ʼ�Ƕ�
#define SERVO11_LEFT   1   //��С�Ƕ�
#define SERVO11_RIGHT  230  //���Ƕ�

#define SERVO3_CH      2    //3�Ŷ��
#define SERVO3_INIT    170  //��ʼ�Ƕ�
#define SERVO3_UP      55    //��С�Ƕ�
#define SERVO3_DOWN    225  //���Ƕ�
#define SERVO3_TRACK   135  //ץȡ����Ѱ���˵Ĺ̶��Ƕ�

#define SERVO0_CH      1
#define SERVO0_INIT    160   //��ʼ�Ƕ�
#define SERVO0_TARGET  65
#define SERVO0_UP      50
#define SERVO0_DOWN    150
#define SERVO0_TRACK   45  //ץȡ����Ѱ���˵Ĺ̶��Ƕ�

#define SERVO5_CH      3
#define SERVO5_TARGET  225 //С�����Ƕ�
#define SERVO5_SEARCH  80
#define SERVO5_TRACK   135  //ץȡ����Ѱ���˵Ĺ̶��Ƕ�
#define SERVO5_HOME    35  //���̽�����ص���ʼ�Ƕ�

#define SERVO9_CH      5
#define SERVO9_INIT    20   //�ɿ�״̬
#define SERVO9_TARGET  220  //�н�״̬

#define SERVO7_CH      4
#define SERVO7_INIT    90 //��ʼ�Ƕ�
#define SERVO7_LIFT_ANGLE   220


#define AREA_MIN       13500  //��С���ֵ
#define AREA_MAX       22500  //������ֵ
#define GRAB_STEP       20   // һ��ץȡÿ����ʱ(ms)

// ϵͳ״̬ö��
typedef enum {
    STATE_IDLE,
    STATE_HOR_CENTER,
    STATE_VER_CENTER,
    STATE_AREA_ADJUST,
    STATE_GRAB,
    STATE_ACTION,
    STATE_RESET_AFTER_GRAB,
    STATE_HOLD,
    STATE_FINISH
} SYSTEM_STATE;

/************************ �����״����� ************************/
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
#define ONE_CYCLE_FRAME    80   // ��Ȧ֡��
#define LIDAR_3_CYCLE      3    // �ۼ�3Ȧ����һ��
#define GAP_FILTER_CNT     3
#define WARNING_DIST       300

/************************ �ȳ������� ************************/
#define IMAGE_WIDTH     32
#define IMAGE_HEIGHT    24
#define FRAME_DATA_START 4
#define TA_DATA_OFFSET  1540

#define HUMAN_TEMP_MIN      30.0f
#define HUMAN_TEMP_MAX      42.0f
#define HUMAN_PIXEL_THRESHOLD 15
#define LEFT_REGION_END     16

/************************ ȫ�ֱ������� ************************/
extern uint8_t  sys_mode;
extern uint8_t  servo0_run, servo3_run, servo5_run, servo7_run, servo9_run, servo11_run;
extern uint16_t angle11, angle3, angle0, angle5, angle9, angle7;
extern uint8_t  track_init, search_init;
extern SYSTEM_STATE sys_state;
extern uint8_t  hor_stable_cnt, ver_stable_cnt;
extern uint16_t cx, cy, area;
extern uint8_t  data_buf[1544];

// ģ��ʹ�ܱ�־λ����
extern uint8_t sgp30_en;    // SGP30������ʹ�ܱ�־
extern uint8_t thermal_en;   // �ȳ���ģ��ʹ�ܱ�־
extern uint8_t lidar_en;     // �����״�ģ��ʹ�ܱ�־

/************************ �������� ************************/
void UART_Parse_Vision_Data(void);
void System_Run(void);
void Vision_Walk_Process(void);
void LD14_Parse(void);

/* LD14 results, all distances in mm, 0 = nothing detected */
int16_t LD14_FrontDist(void);   /* nearest echo 165..195 deg */
int16_t LD14_LeftDist(void);    /* nearest echo 135..164 deg */
int16_t LD14_RightDist(void);   /* nearest echo 196..225 deg */
float   LD14_GapWidth(void);    /* filtered passage width */
uint8_t LD14_Blocked(void);     /* 1 = obstacle closer than WARNING_DIST ahead */
void mlx90640_send_cmd(uint8_t *cmd, uint8_t len);
void bluetooth_parse(void);
void manual_servo_process(void);


void ji();
void jiy();
void arm_grab_once(void);
void arm_release_once(void);




#endif
