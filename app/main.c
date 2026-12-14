/*
 * ������������Ӳ�������������չ����Ӳ�����Ϲ���ȫ����Դ
 * �����������www.lckfb.com
 * ����֧�ֳ�פ��̳���κμ������⻶ӭ��ʱ����ѧϰ
 * ������̳��https://oshwhub.com/forum
 * ��עbilibili�˺ţ������������塿���������ǵ����¶�̬��
 * ��������׬Ǯ���������й�����ʦΪ����
 * 
 Change Logs:
 * Date           Author       Notes
 * 2024-03-22     LCKFB-LP    first version
 */
#include "init.h"


float ypr[3];        // ��̬�� Yaw Pitch Roll
float gyro_data[6];  // ����ԭʼ����
int math_pl=0;



int main(void)
{
		uint8_t i = 0;


		init();
	 uart1_printf(" STM32 Multi-Module Control System\r\n");
	 LORA_printf(" STM32 Multi-Module Control System\r\n");
	 UART6_printf(" STM32 Multi-Module Control System\r\n");


    while(1) 
    {
									UART_Parse_Vision_Data();
						Vision_Walk_Process();
						System_Run();
			/* 1. LoRa ң��ָ����� */
			Anakysis_Data();

			/* 2. ִ��ң���˶�ָ�� (������ȼ�) */
			/*    ����ģʽ��: �˶�ָ���л�Ѳ�߷���(flag����0), ���ζ�������ִ��(flag����1) */
			if(flag() == 1)
			{
					continue;
			}

		/* 3. ����ģʽ �� �������ں� + �������� + ��е���Ӿ����� */
		if(autonomous_en)
		{
				/* ��е���Ӿ����ƣ�����ģʽ���Ƚ��� K230 ���ݲ�������е��״̬�� */
				if(sys_mode == MODE_AUTO)
				{
						UART_Parse_Vision_Data();
						System_Run();
				}
				else
				{
						manual_servo_process();
				}

				Autonomous_Update();   // �������ں� + �������ߣ���ȡ�ѽ������Ӿ����ݣ�
				continue;
		}

			/* 4. ����ң��ģʽ �� ���������������� */
			Thermal_Human_Detect();
			Lidar_BT_Arm_Process();
			SGP30_Data_Read();

			delay_ms(300);
    }
	

}







//#include "stm32f4xx.h"
//#include "bsp_uart.h"
//#include "stm32f4xx.h"
//#include "bsp_uart.h"
//#include <string.h>  
//#include <stdio.h>




//int main(void)
//{
//		board_init();
//    // 1. ���γ�ʼ�� 6 ·���ڣ�������ͳһ 9600
//    uart1_init(9600);    // USART1 ����ͷ/K230
//    uart2_init(9600);    // USART2 �ȳ���MLX90640
//    Bluetooth_Init();    // USART3 ����(�ڲ��ѳ�ʼ��9600)
//    LOAR_USART_Init(9600);// UART4 LoRa
//    uart5_init(9600);    // UART5 �����״�
//    uart6_init(9600);    // USART6 ���Դ���/printf
//    // ========== �ϵ��ʼ����ɣ��������ȷ�һ���������� ==========

//       // �ϵ緢�Ͳ���
//USART1_Send_String((uint8_t*)"USART1 Ready\r\n");
//    while(1)
//    {


//// �������ԭ·����
//    if(USART_GetFlagStatus(USART1, USART_FLAG_RXNE))
//    {
//        uint8_t dat = USART_ReceiveData(USART1);
//        while(USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET);
//        USART_SendData(USART1, dat);
//    }
//    }
//}


//#include "board.h"
//#include "bsp_pca9685.h"
//#include <stdio.h>
//#include <string.h>
//#include <stdlib.h>

//// �����ⲿ����
//extern uint8_t  USART1_RX_BUF[];
//extern uint16_t USART1_RX_CNT;
//extern uint8_t  USART1_RX_FINISH;
//extern void uart1_init(uint32_t __Baud);

//// �Ӿ�����
//uint16_t cx = 0, cy = 0, area = 0;

//// ===================== ���Ĳ�������ȫ����������ã� =====================
//#define DELAY_STEP     50
//#define CENTER_DEAD    10
//#define STABLE_CNT     6
//#define POWER_ON_DELAY 1000

//// 11�ţ�359�ȶ��
//#define SERVO11_CH     11
//#define SERVO11_INIT   110
//#define SERVO11_LEFT   1
//#define SERVO11_RIGHT  260
//uint16_t angle11 = SERVO11_INIT;

//// 3�ţ�270�ȶ��
//#define SERVO3_CH      3
//#define SERVO3_INIT    160
//#define SERVO3_UP      55
//#define SERVO3_DOWN    225
//uint16_t angle3 = SERVO3_INIT;

//// 0�ţ�270�ȶ��
//#define SERVO0_CH      0
//#define SERVO0_INIT    105
//#define SERVO0_TARGET  65
//uint16_t angle0 = SERVO0_INIT;

//// 5�ţ�270�ȶ��
//#define SERVO5_CH      5
//#define SERVO5_TARGET  225
//uint16_t angle5 = 35;

//// 9�ţ�270�ȶ��
//#define SERVO9_CH      9
//#define SERVO9_INIT    0
//#define SERVO9_TARGET  170
//uint16_t angle9 = SERVO9_INIT;

//#define SERVO7_CH      7
//#define SERVO7_INIT    130
//uint16_t angle7 = SERVO7_INIT;

//// �����ֵ
//#define AREA_MIN       10500
//#define AREA_MAX       13500

//// ===================== ״̬�� =====================
//typedef enum {
//    STATE_IDLE,
//    STATE_HOR_CENTER,
//    STATE_VER_CENTER,
//    STATE_AREA_ADJUST,
//    STATE_GRAB,
//    STATE_ACTION,
//    STATE_FINISH
//} SYSTEM_STATE;

//SYSTEM_STATE sys_state = STATE_IDLE;
//uint8_t hor_stable_cnt = 0;
//uint8_t ver_stable_cnt = 0;

//// ===================== �������� =====================
//void UART_Parse_Vision_Data(void)
//{
//    if(sys_state == STATE_FINISH) return;
//    if(USART1_RX_FINISH == 0) return;

//    char *p = strstr((char*)USART1_RX_BUF, ",");
//    if(p) {
//        *p = '\0'; cx = atoi((char*)USART1_RX_BUF);
//        p++; char *p2 = strstr(p, ",");
//        if(p2) {
//            *p2 = '\0'; cy = atoi(p); area = atoi(p2+1);
//        }
//    }
//    USART1_RX_CNT = 0;
//    USART1_RX_FINISH = 0;
//    memset(USART1_RX_BUF, 0, 32);
//}

//// ===================== ������ =====================
//void System_Run(void)
//{
//    switch(sys_state)
//    {
//        // �� ˮƽ����
//        case STATE_HOR_CENTER:
//            if(cx == 0)
//            {
//                hor_stable_cnt = 0;
//                sys_state = STATE_IDLE;
//                printf("?? ˮƽ����ʧĿ�꣬���ؿ���\r\n");
//                break;
//            }

//            if(cx < 320 - CENTER_DEAD)
//            {
//                hor_stable_cnt = 0;
//                angle11 = (angle11 > SERVO11_LEFT) ? angle11+1 : SERVO11_LEFT;
//                setAngle359(SERVO11_CH, angle11); delay_ms(DELAY_STEP);
//            }
//            else if(cx > 320 + CENTER_DEAD)
//            {
//                hor_stable_cnt = 0;
//                angle11 = (angle11 < SERVO11_RIGHT) ? angle11-1 : SERVO11_RIGHT;
//                setAngle359(SERVO11_CH, angle11); delay_ms(DELAY_STEP);
//            }
//            else
//            {
//                hor_stable_cnt++;
//                if(hor_stable_cnt >= STABLE_CNT)
//                {
//                    hor_stable_cnt = 0;
//                    sys_state = STATE_VER_CENTER;
//                    printf("? ˮƽ����׼�������\r\n");
//                }
//            }
//            break;

//        // �� ��ֱ����
//        case STATE_VER_CENTER:
//            if(cx == 0 || cy == 0)
//            {
//                ver_stable_cnt = 0;
//                sys_state = STATE_IDLE;
//                printf("?? ��ֱ����ʧĿ�꣬���ؿ���\r\n");
//                break;
//            }

//            if(cy < 240 - CENTER_DEAD)
//            {
//                ver_stable_cnt = 0;
//                if(angle3 > SERVO3_UP) { angle3--; setAngle270(SERVO3_CH, angle3); delay_ms(DELAY_STEP); }
//            }
//            else if(cy > 240 + CENTER_DEAD)
//            {
//                ver_stable_cnt = 0;
//                if(angle3 < SERVO3_DOWN) { angle3++; setAngle270(SERVO3_CH, angle3); delay_ms(DELAY_STEP); }
//            }
//            else
//            {
//                ver_stable_cnt++;
//                if(ver_stable_cnt >= STABLE_CNT)
//                {
//                    ver_stable_cnt = 0;
//                    sys_state = STATE_AREA_ADJUST;
//                    printf("? ��ֱ����׼������ɣ�����ǰ��\r\n");
//                }
//            }
//            break;

//        // �� ������� + ����ˮƽͬ������
//        case STATE_AREA_ADJUST:
//            if(cx == 0 || cy == 0)
//            {
//                sys_state = STATE_IDLE;
//                printf("?? ǰ�죺��ʧĿ�꣬���ؿ���\r\n");
//                break;
//            }

//            if(angle0 > SERVO0_TARGET)
//            {
//                angle0--;
//                setAngle270(SERVO0_CH, angle0);
//                delay_ms(DELAY_STEP);
//            }

//            // ˮƽͬ��������������ʵʱ����ˮƽ���У�
//            if(cx < 320 - CENTER_DEAD)
//            {
//                angle11 = (angle11 > SERVO11_LEFT) ? angle11+1 : SERVO11_LEFT;
//                setAngle359(SERVO11_CH, angle11); delay_ms(DELAY_STEP+10);
//            }
//            else if(cx > 320 + CENTER_DEAD)
//            {
//                angle11 = (angle11 < SERVO11_RIGHT) ? angle11-1 : SERVO11_RIGHT;
//                setAngle359(SERVO11_CH, angle11); delay_ms(DELAY_STEP+10);
//            }

//            // ��ֱͬ��������ԭ�У�
//            if(cy < 240 - CENTER_DEAD) { if(angle3 > SERVO3_UP) { angle3--; setAngle270(SERVO3_CH, angle3); delay_ms(DELAY_STEP+10); } }
//            else if(cy > 240 + CENTER_DEAD) { if(angle3 < SERVO3_DOWN) { angle3++; setAngle270(SERVO3_CH, angle3); delay_ms(DELAY_STEP+10); } }
//            
//            // �����꣬����5�Ŷ�������׶�
//            if(area >= AREA_MAX) { 
//                sys_state = STATE_GRAB; 
//                printf("? �����꣬��ʼ����5�Ŷ��\r\n"); 
//            }
//            break;

//        // �� 5�Ŷ�����������С����ֵ����ֹͣ
//        case STATE_GRAB:
//            // ���ж������С����Сֵ �� ֹͣת�����л�״̬
//            if(area < AREA_MIN)
//            {
//                printf("? ���С����ֵ��5�Ŷ��ֹͣ������н�����\r\n");
//                sys_state = STATE_ACTION;
//                break;
//            }

//            // ���δ��꣺5�Ŷ���������ת��
//            if(angle5 < SERVO5_TARGET) 
//            {
//                angle5++;
//                setAngle270(SERVO5_CH, angle5);
//                delay_ms(DELAY_STEP);
//            }
//            break;

//        // �� ִ�ж��� + ����������λ
//        case STATE_ACTION:
//            // 1. 9�żн����
//            while(angle9 < SERVO9_TARGET) { 
//                angle9++; 
//                setAngle270(SERVO9_CH, angle9); 
//                delay_ms(DELAY_STEP/3); 
//            }
//            delay_ms(500);
//            
//            // 2. 0�Ŷ����105��
//            while(angle0 < SERVO0_INIT){
//                angle0++;
//                setAngle270(SERVO0_CH, angle0);
//                delay_ms(DELAY_STEP);
//            }
//            
//            // 3. 3�Ŷ����160��
//            while(angle3 > SERVO3_INIT){
//                angle3--;
//                setAngle270(SERVO3_CH, angle3);
//                delay_ms(DELAY_STEP);
//            }
//            
//            // 4. 11�Ŷ��ת180��
//            while(angle11 < 180){
//                angle11++;
//                setAngle359(SERVO11_CH, angle11);
//                delay_ms(DELAY_STEP);
//            }
//            
//            // 5. 5�Ŷ����35��
//            while(angle5 > 35){
//                angle5--;
//                setAngle270(SERVO5_CH, angle5);
//                delay_ms(DELAY_STEP);
//            }
//         
//            // 6. 9���ɿ����
//            while(angle9 > SERVO9_INIT) { 
//                angle9--; 
//                setAngle270(SERVO9_CH, angle9); 
//                delay_ms(DELAY_STEP/3); 
//            }
//            
//            // 7. �ӳ�3��
//            delay_ms(3000);

//            // ===================== ȫ�����ͳһ��λ����ʼ�Ƕ� =====================
//            // 8. 11�Ŷ�� ��λ�� 110��
//            while(angle11 > SERVO11_INIT){
//                angle11--;
//                setAngle359(SERVO11_CH, angle11);
//                delay_ms(DELAY_STEP);
//            }
//            // 9. 0�Ŷ�� ��λ�� 105��
//            while(angle0 > SERVO0_INIT){
//                angle0--;
//                setAngle270(SERVO0_CH, angle0);
//                delay_ms(DELAY_STEP);
//            }
//            // 10. 3�Ŷ�� ��λ�� 160��
//            while(angle3 < SERVO3_INIT){
//                angle3++;
//                setAngle270(SERVO3_CH, angle3);
//                delay_ms(DELAY_STEP);
//            }
//            // ==========================================================================

//            printf("? ȫ�����̽���+���ж����λ���\r\n");
//            sys_state = STATE_IDLE;
//            break;

//        // ��������
//        case STATE_FINISH:
//            cx = 0; cy = 0; area = 0;
//            while(1);
//            break;

//        // ����״̬
//        case STATE_IDLE:
//            if(cx != 0 && cy != 0)
//            {
//                sys_state = STATE_HOR_CENTER;
//                printf("?? ��⵽Ŀ�꣬��ʼˮƽ����\r\n");
//            }
//            break;
//    }
//}

//// ===================== ������ =====================
//int main(void)
//{
//    board_init();
//    delay_ms(POWER_ON_DELAY);
//    PCA9685_Init2(60.0f, 0);
//    
//    setAngle359(SERVO11_CH, angle11);
//    setAngle270(SERVO3_CH, angle3);
//    setAngle270(SERVO0_CH, angle0);
//    setAngle270(SERVO5_CH, angle5);
//	setAngle270(SERVO7_CH, angle7);
//    setAngle270(SERVO9_CH, angle9);
//    
//    uart1_init(115200);
//    printf("? ϵͳ��ʼ�����\r\n");

//    while(1)
//    {
//        UART_Parse_Vision_Data();
//        System_Run();
//    }
//}