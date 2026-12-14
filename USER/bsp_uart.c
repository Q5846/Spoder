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
 * 2024-03-07     LCKFB-LP    first version
 */
 
#include "bsp_uart.h" 
#include "stdio.h"
#include "string.h"
#include "stdarg.h"
#include "init.h"


void on_value_high(uint16_t value);
void on_value_low(uint16_t value);
void on_value_normal(uint16_t value);

// ��ͳһ��ͷ�ļ�����һ��
#define USART1_RX_LEN      USART1_RX_LEN_MAX
#define FRAME_LEN          FRAME_LEN_MAX
#define LIDAR_BUF_LEN      LIDAR_BUF_LEN_MAX

//===================== ȫ�ֱ��� =====================
// 1. USART1 ����ͷ
// USART1 ���ջ�����
uint8_t  USART1_RX_BUF[USART1_RX_LEN_MAX] = {0};
uint16_t USART1_RX_CNT = 0;
uint8_t  USART1_RX_FINISH = 0;

// ��ֵ������ر���
#define MAX_NUMBER_VALUE  999
#define MIN_NUMBER_VALUE  0

// ��ǰ���յ���ֵ��0-999��
volatile uint16_t current_value = 0;        // ��ǰ���յ�����ֵ
volatile uint8_t value_ready = 0;           // ��ֵ׼���ñ�־

// �����ֵ����
#define THRESHOLD_HIGH  200
#define THRESHOLD_LOW   180

// ͳ�Ʊ���
volatile uint32_t detect_count = 0;
volatile uint32_t high_count = 0;    // >200 �Ĵ���
volatile uint32_t low_count = 0;     // <180 �Ĵ���
volatile uint32_t normal_count = 0;  // 180-200 �Ĵ���

// 2. USART2 �ȳ��� MLX90640
uint8_t receive_buf[FRAME_LEN_MAX] = {0};
uint8_t mlx90640_buf[FRAME_LEN_MAX] = {0};
uint8_t stata = 0;
static uint16_t rx_cnt = 0;


// 3. USART3 ����
unsigned char Bluetooth_ConnectFlag = 0;
unsigned char BLERX_BUFF[BLERX_LEN_MAX] = {0};
unsigned char BLERX_FLAG = 0;
unsigned char BLERX_LEN  = 0;

// 4. UART4 LoRa

unsigned char LOAR_RX_BUFF[LOAR_RX_LEN_MAX] = {0};
unsigned char LOAR_RX_FLAG = 0;
unsigned char LOAR_RX_LEN  = 0;

// 5. UART5 �����״�
uint8_t  LIDAR_RX_BUF[LIDAR_BUF_LEN_MAX] = {0};
uint16_t LIDAR_RX_CNT = 0;

// 6. USART6 ������ + ����͸����չ
uint8_t  USART6_RX_BUF[USART6_RX_LEN_MAX] = {0};
uint16_t USART6_RX_CNT = 0;
uint8_t  USART6_RX_FINISH = 0;
unsigned char USART6_RX_BUFF[USART6_RX_LEN_MAX] = {0};
unsigned char USART6_RX_FLAG = 0;
unsigned char USART6_RX_LEN  = 0;

//================================================================
// 1. USART1 ����ͷ
//================================================================
void uart1_init(uint32_t baud)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    // 1. ����ʱ��
    RCC_AHB1PeriphClockCmd(USART1_TX_RCC, ENABLE); // ����GPIOBʱ��
    RCC_APB2PeriphClockCmd(RCC_USART1, ENABLE);    // ����USART1ʱ��

    // 2. �������Ÿ��ù��ܣ�F4 ������л����ܣ�����Ҫ��ӳ�䣩
    GPIO_PinAFConfig(USART1_TX_PORT, USART1_TX_PIN_SOURCE, USART1_AF);
    GPIO_PinAFConfig(USART1_RX_PORT, USART1_RX_PIN_SOURCE, USART1_AF);

    // 3. GPIO��ʼ����TX��RX������Ϊ�������죩
    GPIO_StructInit(&GPIO_InitStructure);
    GPIO_InitStructure.GPIO_Pin = USART1_TX_PIN | USART1_RX_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
    GPIO_Init(USART1_TX_PORT, &GPIO_InitStructure);

    // 4. USART��������
    USART_StructInit(&USART_InitStructure);
    USART_InitStructure.USART_BaudRate = baud;
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_Parity = USART_Parity_No;
    USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART1, &USART_InitStructure);

    // 5. �ж�����
    NVIC_InitStructure.NVIC_IRQChannel = USART1_IRQ;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);
    USART_Cmd(USART1, ENABLE);
}

// USART1 ���͵����ֽ�
void USART1_Send_Byte(uint8_t dat)
{
    USART_SendData(USART1, dat);
    while(RESET == USART_GetFlagStatus(USART1, USART_FLAG_TXE));
}

// USART1 �����ַ���
void USART1_Send_String(uint8_t *str)
{
    while(NULL != str && *str)
    {
        USART1_Send_Byte(*str++);
    }
}

void uart1_printf(const char *format, ...)
{
    char buffer[256];
    va_list args;
    
    va_start(args, format);
    vsnprintf(buffer, sizeof(buffer), format, args);
    va_end(args);
    
    // ���͵� USART1
    USART1_Send_String((uint8_t*)buffer);
}


// ==========================================
// ����������ֵ��0-999��
// ==========================================
void process_single_value(uint16_t value)
{
    // ==========================================
    // ����������
    // ==========================================
    
    if(value > THRESHOLD_HIGH)
    {
        // ��ֵ����200
        detect_count++;
        high_count++;
        on_value_high(value);
			x2(20,20,-20);
    }
		else if((value < THRESHOLD_LOW) && (value > 50))
		{
				// ��ֵ 50 < value < 180
				detect_count++;
				low_count++;
				on_value_low(value);
			x2(-20,20,-20);
		}
    else
    {
        // ��ֵ�� 180-200 ֮�䣨������Χ��
        normal_count++;
        on_value_normal(value);
			Posture1();
    }
}

// ==========================================
// ���������Ӧ�Ĵ�������
// ==========================================

// ��ֵ > 200
void on_value_high(uint16_t value)
{
    // ==========================================
    // �������������Ĳ���
    // ==========================================
    
    // ʾ��1��LED����
    // GPIO_SetBits(GPIOA, GPIO_Pin_5);
    
    // ʾ��2��ͨ�����ڷ���
    // printf("High: %d\r\n", value);
    // USART2_Send_String((uint8_t*)"High: ");
    // USART2_Send_Byte(value / 100 + '0');
    // USART2_Send_Byte((value / 10) % 10 + '0');
    // USART2_Send_Byte(value % 10 + '0');
    // USART2_Send_String((uint8_t*)"\r\n");
            UART6_printf("Low: %d\r\n", value);
    // ʾ��3���������б�־
    // run_a_flag = 1;  // ��ֵ
    
    // ʾ��4������PWM
    // TIM_SetCompare1(TIM1, 1000);
}

// ��ֵ < 180
void on_value_low(uint16_t value)
{
    // ==========================================
    // �������������Ĳ���
    // ==========================================
    
    // ʾ��1��LEDϨ��
    // GPIO_ResetBits(GPIOA, GPIO_Pin_5);
             UART6_printf("Low: %d\r\n", value);
    // ʾ��2��ͨ�����ڷ���
    // printf("Low: %d\r\n", value);
    
    // ʾ��3���������б�־
    // run_a_flag = 2;  // ��ֵ
    
    // ʾ��4������PWM
    // TIM_SetCompare1(TIM1, 500);
}

// ��ֵ�� 180-200 ֮�䣨������
void on_value_normal(uint16_t value)
{
	
	          UART6_printf("Low: %d\r\n", value);
    // ������Χ�����Բ����κβ���
    // ���߼�¼����ֵ
    // normal_values[normal_index++] = value;
}


// USART1 �жϷ������������жϣ�
// USART1 �жϷ����� - ʵʱ�����汾���޸��棩
// USART1 �жϷ����� - ���յ�����ֵ��0-999��
void USART1_IRQHandler(void)
{
    uint8_t current_byte;
    
    if(USART_GetITStatus(USART1, USART_IT_RXNE) == SET)
    {
        current_byte = USART_ReceiveData(USART1);
        
        /* Drop new bytes while the previous frame is still unconsumed.
           Main loop steps take ~200ms, slower than OpenMV's frame period,
           so without this guard several frames glue into one string and
           parse to garbage cx/cy -- which looks exactly like "no response". */
        if(USART1_RX_FINISH == 0)
        {
            if(USART1_RX_CNT < USART1_RX_LEN_MAX - 1)
            {
                USART1_RX_BUF[USART1_RX_CNT++] = current_byte;
            }
            if(current_byte == '\n')
            {
                USART1_RX_BUF[USART1_RX_CNT] = '\0';
                USART1_RX_FINISH = 1;
            }
        }

        
        USART_ClearITPendingBit(USART1, USART_IT_RXNE);
    }
}
//================================================================
// 2. USART2 �ȳ��� MLX90640
//================================================================
void uart2_init(uint32_t baud)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);

    GPIO_PinAFConfig(GPIOA, GPIO_PinSource2, GPIO_AF_USART2);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource3, GPIO_AF_USART2);

    GPIO_StructInit(&GPIO_InitStructure);
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_2 | GPIO_Pin_3;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    USART_StructInit(&USART_InitStructure);
    USART_InitStructure.USART_BaudRate = baud;
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_Parity = USART_Parity_No;
    USART_InitStructure.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;
    USART_Init(USART2, &USART_InitStructure);

    NVIC_InitStructure.NVIC_IRQChannel = USART2_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);
    USART_Cmd(USART2, ENABLE);
}

void USART2_IRQHandler(void)
{
    uint8_t ch;
    if(USART_GetITStatus(USART2, USART_IT_RXNE) != RESET)
    {
        ch = USART_ReceiveData(USART2);
        if(ch == 0x5A && rx_cnt == 0)
        {
            mlx90640_buf[rx_cnt++] = ch;
        }
        else if(rx_cnt > 0 && rx_cnt < FRAME_LEN_MAX)
        {
            mlx90640_buf[rx_cnt++] = ch;
            if(rx_cnt >= FRAME_LEN_MAX)
            {
                stata = 1;
                rx_cnt = 0;
            }
        }
        else
        {
            rx_cnt = 0;
        }
        USART_ClearITPendingBit(USART2, USART_IT_RXNE);
    }
}
//0�ȳ������ݽ���
uint8_t CHeck(uint8_t *data)
{
    uint16_t sum = 0, length = 0, i = 0;
    uint16_t temp = 0;

    if(mlx90640_buf[0] != 0x5A || mlx90640_buf[1] != 0x5A)
    {
        memset(mlx90640_buf, 0, FRAME_LEN_MAX);
        return 0;
    }

    length = ((uint16_t)mlx90640_buf[3] << 8) | mlx90640_buf[2] + 6;
    if(length > FRAME_LEN_MAX)
    {
        memset(mlx90640_buf, 0, FRAME_LEN_MAX);
        return 0;
    }

    for(i = 0; i < length - 2; i += 2)
    {
        temp = ((uint16_t)mlx90640_buf[i+1] << 8) | mlx90640_buf[i];
        sum += temp;
    }
    temp = ((uint16_t)mlx90640_buf[i+1] << 8) | mlx90640_buf[i];

    if(sum == temp)
    {
        memcpy(data, mlx90640_buf, length);
        memset(mlx90640_buf, 0, FRAME_LEN_MAX);
        return 1;
    }
    else
    {
        memset(mlx90640_buf, 0, FRAME_LEN_MAX);
        return 0;
    }
}

// ��չ��USART2 �ɱ������ӡ
void UART2_printf(const char *format, ...)
{
    char buffer[256];
    va_list args;
    va_start(args, format);
    vsnprintf(buffer, sizeof(buffer), format, args);
    va_end(args);

    for(uint32_t i = 0; i < strlen(buffer); i++)
    {
        while(USART_GetFlagStatus(USART2, USART_FLAG_TXE) == RESET);
        USART_SendData(USART2, buffer[i]);
    }
}
//================================================================
// 3. USART3 ����ģ��
//================================================================
void Bluetooth_GPIO_Init(unsigned int bund)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_AHB1PeriphClockCmd(BSP_BLUETOOTH_TX_RCC,ENABLE);
    RCC_AHB1PeriphClockCmd(BSP_BLUETOOTH_RX_RCC,ENABLE);

    GPIO_PinAFConfig(BSP_BLUETOOTH_TX_PORT,BSP_BLUETOOTH_TX_SOURCE, BSP_BLUETOOTH_AF);
    GPIO_PinAFConfig(BSP_BLUETOOTH_RX_PORT,BSP_BLUETOOTH_RX_SOURCE, BSP_BLUETOOTH_AF);

    GPIO_StructInit(&GPIO_InitStructure);
    GPIO_InitStructure.GPIO_Pin           = BSP_BLUETOOTH_TX_PIN;
    GPIO_InitStructure.GPIO_Mode          = GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_Speed         = GPIO_Speed_100MHz;
    GPIO_InitStructure.GPIO_OType         = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_PuPd          = GPIO_PuPd_UP;
    GPIO_Init(BSP_BLUETOOTH_TX_PORT,&GPIO_InitStructure);

    GPIO_StructInit(&GPIO_InitStructure);
    GPIO_InitStructure.GPIO_Pin           = BSP_BLUETOOTH_RX_PIN;
    GPIO_InitStructure.GPIO_Mode          = GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_Speed         = GPIO_Speed_100MHz;
    GPIO_InitStructure.GPIO_OType         = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_PuPd          = GPIO_PuPd_UP;
    GPIO_Init(BSP_BLUETOOTH_RX_PORT,&GPIO_InitStructure);

    USART_InitTypeDef USART_InitStructure;
    RCC_APB1PeriphClockCmd(BSP_BLUETOOTH_RCC, ENABLE);
    USART_DeInit(BSP_BLUETOOTH);

    USART_StructInit(&USART_InitStructure);
    USART_InitStructure.USART_BaudRate              = bund;
    USART_InitStructure.USART_WordLength            = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits              = USART_StopBits_1;
    USART_InitStructure.USART_Parity                = USART_Parity_No ;
    USART_InitStructure.USART_Mode                  = USART_Mode_Rx | USART_Mode_Tx;
    USART_InitStructure.USART_HardwareFlowControl   = USART_HardwareFlowControl_None;
    USART_Init(BSP_BLUETOOTH,&USART_InitStructure);

    USART_ITConfig(BSP_BLUETOOTH, USART_IT_RXNE, ENABLE);
    USART_ITConfig(BSP_BLUETOOTH, USART_IT_IDLE, ENABLE);
    USART_ClearFlag(BSP_BLUETOOTH,USART_FLAG_RXNE);
    USART_ClearFlag(BSP_BLUETOOTH,USART_IT_IDLE);
    USART_Cmd(BSP_BLUETOOTH,ENABLE);

    NVIC_InitTypeDef NVIC_InitStructure;
    NVIC_InitStructure.NVIC_IRQChannel                    = BSP_BLUETOOTH_IRQ;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority  = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority         = 1;
    NVIC_InitStructure.NVIC_IRQChannelCmd                 = ENABLE;
    NVIC_Init(&NVIC_InitStructure);
}

void BLE_Send_Bit(unsigned char ch)
{
    USART_SendData(BSP_BLUETOOTH, (uint8_t)ch);
    while( RESET == USART_GetFlagStatus(BSP_BLUETOOTH, USART_FLAG_TXE) ){}
}

void BLE_send_String(unsigned char *str)
{
    while( str && *str )
    {
        BLE_Send_Bit(*str++);
    }
}

void Clear_BLERX_BUFF(void)
{
    BLERX_LEN = 0;
    BLERX_FLAG = 0;
}

void Bluetooth_Link_Gpio_Init(void)
{
    RCC_AHB1PeriphClockCmd(BLUETOOTH_LINK_RCC,ENABLE);
    GPIO_InitTypeDef GPIO_InitStructure;

    GPIO_StructInit(&GPIO_InitStructure);
    GPIO_InitStructure.GPIO_Pin           = BLUETOOTH_LINK_GPIO;
    GPIO_InitStructure.GPIO_Mode          = GPIO_Mode_IN;
    GPIO_InitStructure.GPIO_Speed         = GPIO_Speed_100MHz;
    GPIO_InitStructure.GPIO_OType         = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_PuPd          = GPIO_PuPd_UP;
    GPIO_Init(BLUETOOTH_LINK_PORT,&GPIO_InitStructure);

    GPIO_ResetBits(BLUETOOTH_LINK_PORT, BLUETOOTH_LINK_GPIO);
}

void Bluetooth_Init(void)
{
    Bluetooth_GPIO_Init(9600);
    Bluetooth_Link_Gpio_Init();
    #if DEBUG
        printf("Bluetooth_Init succeed!\r\n");
    #endif
}

unsigned char Get_Bluetooth_ConnectFlag(void)
{
    return Bluetooth_ConnectFlag;
}

void Bluetooth_Mode(void)
{
    static char flag = 0;
    if( DISCONNECT == BLUETOOTH_LINK )
    {
        Bluetooth_ConnectFlag = 0;
        if( flag == 1 )
        {
            flag = 0;
        }
        return;
    }
    if( CONNECT == BLUETOOTH_LINK )
    {
        Bluetooth_ConnectFlag = 1;
        if( flag == 0 )
        {
            flag = 1;
        }
    }
}
void Bluetooth_printf(const char *format, ...)
{
    if(Get_Bluetooth_ConnectFlag() != 1) return;
    
    char buffer[128];
    va_list args;
    va_start(args, format);
    vsnprintf(buffer, sizeof(buffer), format, args);
    va_end(args);
    
    BLE_send_String((unsigned char*)buffer);
}
void Receive_Bluetooth_Data(void)
{
    if( BLERX_FLAG == 1 )
    {
        BLE_send_String(BLERX_BUFF);
        BLE_send_String((unsigned char *)"\r\n");
        Clear_BLERX_BUFF();
    }
}

void Send_Bluetooth_Data(char *dat)
{
    Bluetooth_Mode();
    if( Bluetooth_ConnectFlag == 1 )
    {
        BLE_send_String((unsigned char*)dat);
    }
}

void BSP_BLUETOOTH_IRQHandler(void)
{
    if(USART_GetITStatus(BSP_BLUETOOTH, USART_IT_RXNE) == SET)
    {
        if (BLERX_LEN < BLERX_LEN_MAX - 1)
        {
            BLERX_BUFF[BLERX_LEN++] = USART_ReceiveData(BSP_BLUETOOTH);
        }
        else
        {
            USART_ReceiveData(BSP_BLUETOOTH);
        }
        USART_ClearITPendingBit(BSP_BLUETOOTH, USART_IT_RXNE);
    }

    if(USART_GetITStatus(BSP_BLUETOOTH, USART_IT_IDLE) == SET)
    {
        volatile uint32_t temp;
        temp = BSP_BLUETOOTH->SR;
        temp = BSP_BLUETOOTH->DR;
        BLERX_BUFF[BLERX_LEN] = '\0';
        BLERX_FLAG = 1;
    }
}

//================================================================
// 4. UART4 LoRa ģ��
//================================================================
void LOAR_USART_Init(unsigned int bund)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_AHB1PeriphClockCmd(RCC_LORA_TX,ENABLE);
    RCC_AHB1PeriphClockCmd(RCC_LORA_RX,ENABLE);

    GPIO_PinAFConfig(PORT_LORA_TX,GPIO_LORA_TX_SOURCE, BSP_LORA_AF);
    GPIO_PinAFConfig(PORT_LORA_RX,GPIO_LORA_RX_SOURCE, BSP_LORA_AF);

    GPIO_StructInit(&GPIO_InitStructure);
    GPIO_InitStructure.GPIO_Pin           = GPIO_LORA_TX;
    GPIO_InitStructure.GPIO_Mode          = GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_Speed         = GPIO_Speed_100MHz;
    GPIO_InitStructure.GPIO_OType         = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_PuPd          = GPIO_PuPd_UP;
    GPIO_Init(PORT_LORA_TX,&GPIO_InitStructure);

    GPIO_StructInit(&GPIO_InitStructure);
    GPIO_InitStructure.GPIO_Pin           = GPIO_LORA_RX;
    GPIO_InitStructure.GPIO_Mode          = GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_Speed         = GPIO_Speed_100MHz;
    GPIO_InitStructure.GPIO_OType         = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_PuPd          = GPIO_PuPd_UP;
    GPIO_Init(PORT_LORA_RX,&GPIO_InitStructure);

    USART_InitTypeDef USART_InitStructure;
    RCC_APB1PeriphClockCmd(RCC_LORA_USART, ENABLE);
    USART_DeInit(LORA_USART);

    USART_StructInit(&USART_InitStructure);
    USART_InitStructure.USART_BaudRate              = bund;
    USART_InitStructure.USART_WordLength            = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits              = USART_StopBits_1;
    USART_InitStructure.USART_Parity                = USART_Parity_No ;
    USART_InitStructure.USART_Mode                  = USART_Mode_Rx | USART_Mode_Tx;
    USART_InitStructure.USART_HardwareFlowControl   = USART_HardwareFlowControl_None;
    USART_Init(LORA_USART,&USART_InitStructure);

    USART_ITConfig(LORA_USART, USART_IT_RXNE, ENABLE);
    USART_ITConfig(LORA_USART, USART_IT_IDLE, ENABLE);
    USART_ClearFlag(LORA_USART,USART_FLAG_RXNE);
    USART_ClearFlag(LORA_USART,USART_IT_IDLE);
    USART_Cmd(LORA_USART, ENABLE);

    NVIC_InitTypeDef NVIC_InitStructure;
    NVIC_InitStructure.NVIC_IRQChannel                    = LORA_USART_IRQ;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority  = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority         = 1;
    NVIC_InitStructure.NVIC_IRQChannelCmd                 = ENABLE;
    NVIC_Init(&NVIC_InitStructure);
}

void LOAR_USART_Send_Bit(unsigned char ch)
{
    USART_SendData(LORA_USART, (uint8_t)ch);
    while( RESET == USART_GetFlagStatus(LORA_USART, USART_FLAG_TXE) ){}
}

void LOAR_USART_send_String(unsigned char *str)
{
    while( str && *str )
    {
        LOAR_USART_Send_Bit(*str++);
    }
}

void LOAR_USART_send_HEX(unsigned char *str, unsigned int len)
{
    while( len-- )
    {
        LOAR_USART_Send_Bit(*str++);
    }
}

void Clear_LOAR_RX_BUFF(void)
{
    memset(LOAR_RX_BUFF, 0, LOAR_RX_LEN_MAX);
    LOAR_RX_LEN = 0;
    LOAR_RX_FLAG = 0;
}

void LORA_printf(const char *format, ...)
{
    char buffer[256];
    va_list args;
    va_start(args, format);
    vsnprintf(buffer, sizeof(buffer), format, args);
    va_end(args);

    for(uint32_t i = 0; i < strlen(buffer); i++)
    {
        while(USART_GetFlagStatus(LORA_USART, USART_FLAG_TXE) == RESET);
        USART_SendData(LORA_USART, buffer[i]);
    }
}

unsigned char Anakysis_Data(void)
{
    static uint8_t lora_private_cache[16] = {0};
    static uint8_t lora_cache_len = 0;
    uint8_t hit_flag = 0;
    uint8_t have_valid = 0;
    uint8_t cmd = 0;

    if(LOAR_RX_FLAG == 1)
    {
        LOAR_RX_FLAG = 0;

        // ���˴�����/�ո��֡
        for(uint8_t i = 0; i < LOAR_RX_LEN; i++)
        {
            uint8_t ch = LOAR_RX_BUFF[i];
            if(ch != '\r' && ch != '\n' && ch != ' ')
            {
                have_valid = 1;
                cmd = ch;
                break;
            }
        }

        if(have_valid == 0)
        {
            Clear_LOAR_RX_BUFF();
            return 1;
        }

        // ���ݴ��뻺��
        for(uint8_t i = 0; i < LOAR_RX_LEN; i++)
        {
            if(lora_cache_len < (sizeof(lora_private_cache) - 1))
            {
                lora_private_cache[lora_cache_len++] = LOAR_RX_BUFF[i];
            }
        }
        lora_private_cache[lora_cache_len] = '\0';

        // ָ��ƥ��ִ��
        switch(cmd)
        {
            case 'a':
                LOAR_USART_send_String((unsigned char *)"recv a\r\n");
								run_a_flag=1;
                break;
            case 'b':
                LOAR_USART_send_String((unsigned char *)"recv b\r\n");
								run_a_flag=2;
                break;
            case 'c':
                LOAR_USART_send_String((unsigned char *)"recv c\r\n");
                Posture1();
                break;
            case 'd':
                LOAR_USART_send_String((unsigned char *)"recv d\r\n");
                reset1();
                break;
            case 'e':
                LOAR_USART_send_String((unsigned char *)"recv e\r\n");
                run_a_flag=3;
                break;
            case 'f':
                LOAR_USART_send_String((unsigned char *)"recv f\r\n");
                run_a_flag=4;
                break;
            case 'g':
                LOAR_USART_send_String((unsigned char *)"recv g\r\n");
								run_a_flag=5;
                break;
            case 'x':
                LOAR_USART_send_String((unsigned char *)"recv x\r\n");
						stop_run_flag = 0;
						run_a_flag = 0;
						/* ����ģʽ�� 'x' ����Ѳ�߷���Ϊǰ��, ���ر�����ģʽ */
						/* ʹ�� 'P' ������ȫֹͣ����ģʽ */
						if(autonomous_en)
						{
								auto_patrol_cmd = 1;  /* ����Ϊǰ�� */
								UART6_printf("[AUTO] Patrol direction reset to forward\r\n");
						}
                break;
            case 'z':
                LOAR_USART_send_String((unsigned char *)"recv z\r\n");
						run_a_flag=6;
                break;
            case 'h':
                LOAR_USART_send_String((unsigned char *)"recv h\r\n");
						run_a_flag=10;
                break;
            case 'i':
                LOAR_USART_send_String((unsigned char *)"recv i\r\n");
						run_a_flag=7;
                break;
            case 'j':
                LOAR_USART_send_String((unsigned char *)"recv j\r\n");
						run_a_flag=8;
                break;
            case 'k':
                LOAR_USART_send_String((unsigned char *)"recv k\r\n");
						run_a_flag=9;
                break;
            case 'l':
                LOAR_USART_send_String((unsigned char *)"recv l\r\n");
						run_a_flag=11;
                break;
            case 'm':
                LOAR_USART_send_String((unsigned char *)"recv m\r\n");
						run_a_flag=12;
                break;
            case 'n':
                LOAR_USART_send_String((unsigned char *)"recv n\r\n");
						run_a_flag=13;
                break;
            case 'o':
                LOAR_USART_send_String((unsigned char *)"recv o\r\n");
						run_a_flag=14;
                break;
            case 'p':
                LOAR_USART_send_String((unsigned char *)"recv p\r\n");
						run_a_flag=15;
                break;
            case 'q':
                LOAR_USART_send_String((unsigned char *)"recv q\r\n");
						run_a_flag=16;
                break;
            case 'r':
                LOAR_USART_send_String((unsigned char *)"recv r\r\n");
						run_a_flag=17;
                break;
            case 's':
                LOAR_USART_send_String((unsigned char *)"recv s\r\n");
						run_a_flag=18;
                break;
            case 't':
                LOAR_USART_send_String((unsigned char *)"recv t\r\n");
						run_a_flag=19;
						break;
						case 'u':
								LOAR_USART_send_String((unsigned char *)"recv u\r\n");
								run_a_flag = 20;
								break;
						case 'v':
								LOAR_USART_send_String((unsigned char *)"recv v\r\n");
								run_a_flag = 21;
								break;
						case 'w':
								LOAR_USART_send_String((unsigned char *)"recv w\r\n");
								run_a_flag = 22;
								break;
						case 'F':
								LOAR_USART_send_String((unsigned char *)"recv x\r\n");
								run_a_flag = 23;  // �� 0����������ע��"x/c/d δָ֪�ִ���˶�"
								break;
						case 'y':
								LOAR_USART_send_String((unsigned char *)"recv y\r\n");
								run_a_flag = 24;
								break;
						case 'R':
								LOAR_USART_send_String((unsigned char *)"recv R\r\n");
								run_a_flag = 25;
								break;
						case 'A':
								LOAR_USART_send_String((unsigned char *)"recv A\r\n");
								run_a_flag = 26;
								break;
						case 'B':
								LOAR_USART_send_String((unsigned char *)"recv B\r\n");
								run_a_flag = 27;
								break;
						case 'C':
								LOAR_USART_send_String((unsigned char *)"recv C\r\n");
								run_a_flag = 28;
								break;
						case 'D':
								LOAR_USART_send_String((unsigned char *)"recv D\r\n");
								run_a_flag = 29;
								break;
						case 'O':
								LOAR_USART_send_String((unsigned char *)"recv O - Autonomous ON\r\n");
								run_a_flag = 31;
								break;
						case 'P':
								LOAR_USART_send_String((unsigned char *)"recv P - Autonomous OFF\r\n");
								run_a_flag = 32;
								break;
						default:
								LOAR_USART_send_String((unsigned char *)"unknown cmd\r\n");
								run_a_flag = 30;  // δ֪������Ϊ 30
								break;
        }

        // ת��ԭʼ����
				if(have_valid)
				{
				LOAR_USART_send_String(LOAR_RX_BUFF);
				LOAR_USART_send_String((unsigned char *)"\r\n");
				}
				if(have_valid == 0)
				{
				Clear_LOAR_RX_BUFF();
				return 1;
				}
        Clear_LOAR_RX_BUFF();

        // ��⻻����ջ���
        if(strchr(lora_private_cache, '\n') != NULL)
        {
            memset(lora_private_cache, 0, sizeof(lora_private_cache));
            lora_cache_len = 0;
        }
        return 1;
    }
    return 0;
}

void LORA_USART_IRQHandler(void)
{
    unsigned char recv_data;
    if(USART_GetITStatus(LORA_USART, USART_IT_RXNE) != RESET)
    {
        recv_data = USART_ReceiveData(LORA_USART);
        // ���˻س������С��ո񣬲����뻺����
        if(recv_data == '\r' || recv_data == '\n' || recv_data == ' ')
        {
            USART_ClearITPendingBit(LORA_USART, USART_IT_RXNE);
            return;
        }
        // ����������ֵ300
        if(LOAR_RX_LEN < LOAR_RX_LEN_MAX - 1)
        {
            LOAR_RX_BUFF[LOAR_RX_LEN++] = recv_data;
        }
        USART_ClearITPendingBit(LORA_USART, USART_IT_RXNE);
    }

    if(USART_GetITStatus(LORA_USART, USART_IT_IDLE) != RESET)
    {
        volatile uint32_t temp;
        temp = LORA_USART->SR;
        temp = LORA_USART->DR;
        USART_ClearITPendingBit(LORA_USART, USART_IT_IDLE);
        LOAR_RX_BUFF[LOAR_RX_LEN] = '\0';
        LOAR_RX_FLAG = 1;
    }
}


//================================================================
// 5. UART5 �����״�
//================================================================
void uart5_init(uint32_t baudrate)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    RCC_AHB1PeriphClockCmd(UART5_TX_RCC | UART5_RX_RCC, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_UART5, ENABLE);

    GPIO_PinAFConfig(UART5_TX_PORT, UART5_TX_PIN_SOURCE, UART5_AF);
    GPIO_PinAFConfig(UART5_RX_PORT, UART5_RX_PIN_SOURCE, UART5_AF);

    GPIO_InitStructure.GPIO_Pin = UART5_TX_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_Init(UART5_TX_PORT, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin = UART5_RX_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
    GPIO_Init(UART5_RX_PORT, &GPIO_InitStructure);

    USART_StructInit(&USART_InitStructure);
    USART_InitStructure.USART_BaudRate = baudrate;
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_Parity = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(UART5, &USART_InitStructure);

    USART_ITConfig(UART5, USART_IT_RXNE, ENABLE);
    USART_ITConfig(UART5, USART_IT_ORE, ENABLE);
    USART_Cmd(UART5, ENABLE);

    NVIC_InitStructure.NVIC_IRQChannel = UART5_IRQ;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);
}

void uart5_clear_buf(void)
{
    memset(LIDAR_RX_BUF, 0, sizeof(LIDAR_RX_BUF));
    LIDAR_RX_CNT = 0;
}

void UART5_printf(const char *format, ...)
{
    char buffer[256];
    va_list args;
    va_start(args, format);
    vsnprintf(buffer, sizeof(buffer), format, args);
    va_end(args);

    for(uint32_t i = 0; i < strlen(buffer); i++)
    {
        while(USART_GetFlagStatus(UART5, USART_FLAG_TXE) == RESET);
        USART_SendData(UART5, buffer[i]);
    }
}

void UART5_IRQHandler(void)
{
    uint8_t ch;
    // ���������ж�
    if(USART_GetITStatus(UART5, USART_IT_RXNE) != RESET)
    {
        ch = USART_ReceiveData(UART5); // Ӳ���Զ����RXNE
        
        // ����δ���Ŵ��룬��������ǰ�ֽڣ�����ԭ��֡����
        if(LIDAR_RX_CNT < LIDAR_BUF_LEN_MAX)
        {
            LIDAR_RX_BUF[LIDAR_RX_CNT++] = ch;
        }
        // ע�ͣ�ȡ���ж���memset����ջ���ŵ���ѭ��������ɺ�ִ��
    }

    // �������ORE����
    if(USART_GetITStatus(UART5, USART_IT_ORE) != RESET)
    {
        // ��׼���ORE���̣��ȶ�DR�������־
        ch = USART_ReceiveData(UART5);
        USART_ClearITPendingBit(UART5, USART_IT_ORE);
        
        // �����ü�������������ջ��棬�������ݶ�ʧ
        LIDAR_RX_CNT = 0;
    }
}
//================================================================
// 6. USART6 ������ + ����͸��
//================================================================
void uart6_init(uint32_t __Baud)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    RCC_AHB1PeriphClockCmd(USART6_TX_RCC | USART6_RX_RCC, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_USART6, ENABLE);

    GPIO_PinAFConfig(USART6_TX_PORT, USART6_TX_PIN_SOURCE, USART6_AF);
    GPIO_PinAFConfig(USART6_RX_PORT, USART6_RX_PIN_SOURCE, USART6_AF);

    GPIO_StructInit(&GPIO_InitStructure);
    GPIO_InitStructure.GPIO_Pin = USART6_TX_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_Init(USART6_TX_PORT, &GPIO_InitStructure);

    GPIO_StructInit(&GPIO_InitStructure);
    GPIO_InitStructure.GPIO_Pin = USART6_RX_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_Init(USART6_RX_PORT, &GPIO_InitStructure);

    USART_DeInit(USART6);
    USART_StructInit(&USART_InitStructure);
    USART_InitStructure.USART_BaudRate = __Baud;
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_Parity = USART_Parity_No;
    USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_Init(USART6, &USART_InitStructure);

    USART_ClearFlag(USART6, USART_FLAG_RXNE);
    USART_ITConfig(USART6, USART_IT_RXNE, ENABLE);
    USART_ITConfig(USART6, USART_IT_IDLE, ENABLE);
    USART_Cmd(USART6, ENABLE);

    NVIC_InitStructure.NVIC_IRQChannel = USART6_IRQ;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);
}

void usart6_send_data(uint8_t ucch)
{
    USART_SendData(USART6, (uint8_t)ucch);
    while(RESET == USART_GetFlagStatus(USART6, USART_FLAG_TXE));
}

void usart6_send_string(char *str)
{
    while(str && *str)
    {
        usart6_send_data((uint8_t)*str++);
    }
}

// ��չ�ӿ�
void uart6_clear_buf(void)
{
    memset(USART6_RX_BUF, 0, sizeof(USART6_RX_BUF));
    USART6_RX_CNT = 0;
    USART6_RX_FINISH = 0;

    // ָ�����: ԭʵ��©��, bluetooth_parse ��Զ������һ���յ����ֽ�
    memset(USART6_RX_BUFF, 0, sizeof(USART6_RX_BUFF));
    USART6_RX_LEN  = 0;
    USART6_RX_FLAG = 0;
}

void USART6_SendData(uint8_t *buf, uint16_t len)
{
    uint16_t i;
    for(i = 0; i < len; i++)
    {
        while(USART_GetFlagStatus(USART6, USART_FLAG_TXE) == RESET);
        USART_SendData(USART6, buf[i]);
    }
}

unsigned char Receive_USART6_Data(void)
{
    if(USART6_RX_FLAG == 1 || USART6_RX_LEN > 0)
    {
        USART6_RX_BUFF[USART6_RX_LEN] = '\0';
        usart6_send_string((char *)USART6_RX_BUFF);
        usart6_send_string("\r\n");

        memset(USART6_RX_BUFF, 0, USART6_RX_LEN_MAX);
        USART6_RX_LEN = 0;
        USART6_RX_FLAG = 0;
        return 1;
    }
    return 0;
}

void USART6_IRQHandler(void)
{
    uint8_t temp;
    if(USART_GetITStatus(USART6, USART_IT_RXNE) == SET)
    {
        temp = USART_ReceiveData(USART6);
        // ͸���� USART2
        while(USART_GetFlagStatus(USART2, USART_FLAG_TXE) == RESET);
        USART_SendData(USART2, temp);

        // ԭ�л���֡����
        if(USART6_RX_FINISH == 0 && USART6_RX_CNT < USART6_RX_LEN_MAX - 1)
        {
            USART6_RX_BUF[USART6_RX_CNT++] = temp;
            if(temp == '\n')
            {
                USART6_RX_BUF[USART6_RX_CNT] = '\0';
                USART6_RX_FINISH = 1;
            }
        }
        // ����ԭ�滺����
        if(USART6_RX_LEN < USART6_RX_LEN_MAX - 1)
        {
            USART6_RX_BUFF[USART6_RX_LEN++] = temp;
        }
        USART_ClearITPendingBit(USART6, USART_IT_RXNE);
    }
    if(USART_GetITStatus(USART6, USART_IT_IDLE) == SET)
    {
        volatile uint32_t t;
        t = USART6->SR;
        t = USART6->DR;
        USART6_RX_BUFF[USART6_RX_LEN] = '\0';
        USART6_RX_FLAG = 1;
        USART_ClearITPendingBit(USART6, USART_IT_IDLE);
    }
}
void UART6_printf(const char *format, ...)
{
    char buffer[256];
    va_list args;
    va_start(args, format);
    vsnprintf(buffer, sizeof(buffer), format, args);
    va_end(args);

    for(uint32_t i = 0; i < strlen(buffer); i++)
    {
        while(USART_GetFlagStatus(USART6, USART_FLAG_TXE) == RESET);
        USART_SendData(USART6, buffer[i]);
    }
}

//================================================================
// printf �ض��� (�� USART1)
//================================================================
#if !defined(__MICROLIB)
#if (__ARMCLIB_VERSION <= 6000000)
struct __FILE{ int handle; };
#endif
FILE __stdout;
void _sys_exit(int x){ (void)x; }
#endif

int fputc(int ch, FILE *f)
{
    USART_SendData(USART1, (uint8_t)ch);
    while(USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET);
    return ch;
}