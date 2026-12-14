/*
 * ������������Ӳ�������������չ����Ӳ�����Ϲ���ȫ����Դ
 * �����������www.lckfb.com
 * ����֧�ֳ�פ��̳���κμ������⻶ӭ��ʱ����ѧϰ
 * ������̳��https://oshwhub.com/forum
 * ��עbilibili�˺ţ������������塿���������ǵ����¶�̬��
 * ��������׬Ǯ���������й�����ʦΪ����
 */

#ifndef __BSP_UART_H__
#define __BSP_UART_H__

#include "stm32f4xx.h"
#include "stdarg.h"

// ==================== 1. USART1 ����ͷ ���� ======================
#define RCC_USART1                  RCC_APB2Periph_USART1

// USART1 TX �������� (PA9)
#define USART1_TX_PORT              GPIOB
#define USART1_TX_PIN               GPIO_Pin_6
#define USART1_TX_PIN_SOURCE        GPIO_PinSource6
#define USART1_TX_RCC               RCC_AHB1Periph_GPIOB

// USART1 RX �������� (PA10)
#define USART1_RX_PORT              GPIOB
#define USART1_RX_PIN               GPIO_Pin_7
#define USART1_RX_PIN_SOURCE        GPIO_PinSource7
#define USART1_RX_RCC               RCC_AHB1Periph_GPIOB

// USART1 ���ù���
#define USART1_AF                   GPIO_AF_USART1

// USART1 �ж�����
#define USART1_IRQ                  USART1_IRQn
#define USART1_IRQHandler           USART1_IRQHandler

// ����������
#define USART1_RX_LEN_MAX           32
extern uint8_t  USART1_RX_BUF[USART1_RX_LEN_MAX];
extern uint16_t USART1_RX_CNT;
extern uint8_t  USART1_RX_FINISH;

// ��������
void uart1_init(uint32_t baud);
void USART1_Send_Byte(uint8_t dat);
void USART1_Send_String(uint8_t *str);
void uart1_printf(const char *format, ...);
// ==================== 2. USART2 �ȳ��� ���� ====================
#define RCC_USART2                  RCC_APB1Periph_USART2

// USART2 TX �������� (PA2)
#define USART2_TX_PORT              GPIOA
#define USART2_TX_PIN               GPIO_Pin_2
#define USART2_TX_PIN_SOURCE        GPIO_PinSource2
#define USART2_TX_RCC               RCC_AHB1Periph_GPIOA

// USART2 RX �������� (PA3)
#define USART2_RX_PORT              GPIOA
#define USART2_RX_PIN               GPIO_Pin_3
#define USART2_RX_PIN_SOURCE        GPIO_PinSource3
#define USART2_RX_RCC               RCC_AHB1Periph_GPIOA

// USART2 ���ù���
#define USART2_AF                   GPIO_AF_USART2

// USART2 �ж�����
#define USART2_IRQ                  USART2_IRQn
#define USART2_IRQHandler           USART2_IRQHandler

// �ȳ���֡����������
#define FRAME_LEN_MAX                   1544
extern uint8_t receive_buf[FRAME_LEN_MAX];
extern uint8_t mlx90640_buf[FRAME_LEN_MAX];
extern uint8_t stata;

// ��������
void uart2_init(uint32_t baud);
uint8_t CHeck(uint8_t *data);

// ==================== 3. USART3 ����ģ������ ====================
#define DEBUG                       1
#define BLERX_LEN_MAX               200

#define BSP_BLUETOOTH_TX_RCC        RCC_AHB1Periph_GPIOD
#define BSP_BLUETOOTH_RX_RCC        RCC_AHB1Periph_GPIOD
#define BSP_BLUETOOTH_RCC           RCC_APB1Periph_USART3

#define BSP_BLUETOOTH_TX_PORT       GPIOD
#define BSP_BLUETOOTH_RX_PORT       GPIOD
#define BSP_BLUETOOTH_AF            GPIO_AF_USART3

#define BSP_BLUETOOTH_TX_PIN        GPIO_Pin_8
#define BSP_BLUETOOTH_TX_SOURCE     GPIO_PinSource8
#define BSP_BLUETOOTH_RX_PIN        GPIO_Pin_9
#define BSP_BLUETOOTH_RX_SOURCE     GPIO_PinSource9

#define BSP_BLUETOOTH               USART3
#define BSP_BLUETOOTH_IRQ           USART3_IRQn
#define BSP_BLUETOOTH_IRQHandler    USART3_IRQHandler

// ��������״̬����
#define BLUETOOTH_LINK_RCC          RCC_AHB1Periph_GPIOC
#define BLUETOOTH_LINK_PORT         GPIOC
#define BLUETOOTH_LINK_GPIO         GPIO_Pin_2

#define BLUETOOTH_LINK              GPIO_ReadInputDataBit(BLUETOOTH_LINK_PORT, BLUETOOTH_LINK_GPIO)
#define CONNECT                     1
#define DISCONNECT                  0

extern unsigned char BLERX_BUFF[BLERX_LEN_MAX];
extern unsigned char BLERX_FLAG;
extern unsigned char BLERX_LEN;
extern unsigned char Bluetooth_ConnectFlag;

// ��������
void Bluetooth_Init(void);
void Bluetooth_GPIO_Init(unsigned int bund);
void Bluetooth_Link_Gpio_Init(void);
unsigned char Get_Bluetooth_ConnectFlag(void);
void Bluetooth_Mode(void);
void Receive_Bluetooth_Data(void);
void Send_Bluetooth_Data(char *dat);
void BLE_Send_Bit(unsigned char ch);
void BLE_send_String(unsigned char *str);
void Clear_BLERX_BUFF(void);
void Bluetooth_printf(const char *format, ...);
// ==================== 4. UART4 ң��ģ������ ====================
#define RCC_LORA_TX                 RCC_AHB1Periph_GPIOA
#define RCC_LORA_RX                 RCC_AHB1Periph_GPIOA
#define RCC_LORA_USART              RCC_APB1Periph_UART4

#define PORT_LORA_TX                GPIOA
#define PORT_LORA_RX                GPIOA

#define GPIO_LORA_TX                GPIO_Pin_0
#define GPIO_LORA_TX_SOURCE         GPIO_PinSource0
#define GPIO_LORA_RX                GPIO_Pin_1
#define GPIO_LORA_RX_SOURCE         GPIO_PinSource1

#define BSP_LORA_AF                 GPIO_AF_UART4
#define LORA_USART                  UART4
#define LORA_USART_IRQ              UART4_IRQn
#define LORA_USART_IRQHandler       UART4_IRQHandler

#define LOAR_RX_LEN_MAX             300
extern unsigned char LOAR_RX_BUFF[LOAR_RX_LEN_MAX];
extern unsigned char LOAR_RX_FLAG;
extern unsigned char LOAR_RX_LEN;

// ��������
void LOAR_USART_Init(unsigned int bund);
void LOAR_USART_Send_Bit(unsigned char ch);
void LOAR_USART_send_String(unsigned char *str);
void LOAR_USART_send_HEX(unsigned char *str, unsigned int len);
void LORA_printf(const char *format, ...);
void Clear_LOAR_RX_BUFF(void);
unsigned char Anakysis_Data(void);

// ==================== 5. UART5 �����״� ���� ====================
#define RCC_UART5                   RCC_APB1Periph_UART5

// UART5 TX �������� (PC12)
#define UART5_TX_PORT               GPIOC
#define UART5_TX_PIN                GPIO_Pin_12
#define UART5_TX_PIN_SOURCE         GPIO_PinSource12
#define UART5_TX_RCC                RCC_AHB1Periph_GPIOC

// UART5 RX �������� (PD2)
#define UART5_RX_PORT               GPIOD
#define UART5_RX_PIN                GPIO_Pin_2
#define UART5_RX_PIN_SOURCE         GPIO_PinSource2
#define UART5_RX_RCC                RCC_AHB1Periph_GPIOD

// UART5 ���ù���
#define UART5_AF                    GPIO_AF_UART5

// UART5 �ж�����
#define UART5_IRQ                   UART5_IRQn
#define UART5_IRQHandler            UART5_IRQHandler

// ����������
#define LIDAR_BUF_LEN_MAX           4096
extern uint8_t  LIDAR_RX_BUF[LIDAR_BUF_LEN_MAX];
extern uint16_t LIDAR_RX_CNT;

// ��������
void uart5_init(uint32_t baudrate);
void uart5_clear_buf(void);
void UART5_printf(const char *format, ...);

// ==================== 6. USART6 ���������� ====================
#define RCC_USART6                  RCC_APB2Periph_USART6

// USART6 TX �������� (PC6)
#define USART6_TX_PORT              GPIOC
#define USART6_TX_PIN               GPIO_Pin_6
#define USART6_TX_PIN_SOURCE        GPIO_PinSource6
#define USART6_TX_RCC               RCC_AHB1Periph_GPIOC

// USART6 RX �������� (PC7)
#define USART6_RX_PORT              GPIOC
#define USART6_RX_PIN               GPIO_Pin_7
#define USART6_RX_PIN_SOURCE        GPIO_PinSource7
#define USART6_RX_RCC               RCC_AHB1Periph_GPIOC

// USART6 ���ù���
#define USART6_AF                   GPIO_AF_USART6

// USART6 �ж�����
#define USART6_IRQ                  USART6_IRQn
#define USART6_IRQHandler           USART6_IRQHandler

// USART6 ���ջ�����
#define USART6_RX_LEN_MAX           256
extern unsigned char USART6_RX_BUFF[USART6_RX_LEN_MAX];
extern unsigned char USART6_RX_FLAG;
extern unsigned char USART6_RX_LEN;

// ��������
void uart6_init(uint32_t __Baud);
void usart6_send_data(uint8_t ucch);
void usart6_send_string(char *str);
void UART6_printf(const char *format, ...);
unsigned char Receive_USART6_Data(void);

#endif /* __BSP_UART_H__ */