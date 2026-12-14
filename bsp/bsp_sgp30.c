/*
 * 立创开发板软硬件资料与相关扩展板软硬件资料官网全部开源
 * 开发板官网：www.lckfb.com
 * 技术支持常驻论坛，任何技术问题欢迎随时交流学习
 * 立创论坛：https://oshwhub.com/forum
 * 关注bilibili账号：【立创开发板】，掌握我们的最新动态！
 * 不靠卖板赚钱，以培养中国工程师为己任
 *
 Change Logs:
 * Date           Author       Notes
 * 2024-03-20     LCKFB-LP    first version
 * 2026-06-11     整合修改    重命名IIC函数，解决与PCA9685冲突
 */

#include "bsp_sgp30.h"
#include "stdio.h"
#include "board.h"

/******************************************************************
 * 函 数 名 称：SGP30_GPIO_Init
 * 函 数 说 明：SGP30的引脚初始化
 * 函 数 形 参：无
 * 函 数 返 回：无
 * 作       者：LC
 * 备       注：只是引脚初始化，真正初始化： SGP30_Init
******************************************************************/
void SGP30_GPIO_Init(void)
{
        GPIO_InitTypeDef  GPIO_InitStructure;
        RCC_AHB1PeriphClockCmd(RCC_SGP30, ENABLE);

        GPIO_InitStructure.GPIO_Pin = SGP30_GPIO_SDA|SGP30_GPIO_SCL;
        GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;
        GPIO_InitStructure.GPIO_OType = GPIO_OType_OD;
        GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
        GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
        GPIO_Init(PORT_SGP30, &GPIO_InitStructure);

        GPIO_SetBits(PORT_SGP30, SGP30_GPIO_SDA|SGP30_GPIO_SCL);
}

void SGP30_IIC_Start(void)
{
        SGP30_SDA_OUT();
        SGP30_SCL(0);
        delay_us(1);

        SGP30_SDA(1);
        SGP30_SCL(1);
        delay_us(5);

        SGP30_SDA(0);
        delay_us(5);
        SGP30_SCL(0);
        delay_us(5);
}

void SGP30_IIC_Stop(void)
{
        SGP30_SDA_OUT();
        SGP30_SCL(0);
        SGP30_SDA(0);

        SGP30_SCL(1);
        delay_us(5);
        SGP30_SDA(1);
        delay_us(5);
}

void SGP30_IIC_Send_Ack(unsigned char ack)
{
        SGP30_SDA_OUT();
        SGP30_SCL(0);
        SGP30_SDA(0);
        delay_us(5);
        if(!ack) SGP30_SDA(0);
        else     SGP30_SDA(1);
        SGP30_SCL(1);
        delay_us(5);
        SGP30_SCL(0);
        SGP30_SDA(1);
}

unsigned char SGP30_I2C_WaitAck(void)
{
        char ack = 0;
        unsigned char ack_flag = 10;
        SGP30_SCL(0);
        SGP30_SDA(1);
        SGP30_SDA_IN();
        delay_us(5);
        SGP30_SCL(1);
        delay_us(5);

        while( (SGP30_SDA_GET()==1) && ( ack_flag ) )
        {
                ack_flag--;
                delay_us(5);
        }

        if( ack_flag <= 0 )
        {
                SGP30_IIC_Stop();
                return 1;
        }
        else
        {
                SGP30_SCL(0);
                SGP30_SDA_OUT();
        }
        return ack;
}

void SGP30_Send_Byte(uint8_t dat)
{
        int i = 0;
        SGP30_SDA_OUT();
        SGP30_SCL(0);//拉低时钟开始数据传输

        for( i = 0; i < 8; i++ )
        {
                SGP30_SDA( (dat & 0x80) >> 7 );
                delay_us(1);
                SGP30_SCL(1);
                delay_us(5);
                SGP30_SCL(0);
                delay_us(5);
                dat<<=1;
        }
}

unsigned char SGP30_Read_Byte(void)
{
        unsigned char i,receive=0;
        SGP30_SDA_IN();//SDA设置为输入
        for(i=0;i<8;i++ )
        {
                SGP30_SCL(0);
                delay_us(5);
                SGP30_SCL(1);
                delay_us(5);
                receive<<=1;
                if( SGP30_SDA_GET() )
                {
                        receive|=1;
                }
                delay_us(5);
        }
        SGP30_SCL(0);
        return receive;
}

/******************************************************************
 * 函 数 名 称：SGP30_Write_cmd
 * 函 数 说 明：SGP30写命令
 * 函 数 形 参：regaddr_H命令高8位 regaddr_L命令低8位
 * 函 数 返 回：无
******************************************************************/
void SGP30_Write_cmd(uint8_t regaddr_H, uint8_t regaddr_L)
{
  SGP30_IIC_Start();
  SGP30_Send_Byte(0XB0); //发送器件地址+写指令
  SGP30_I2C_WaitAck();
  SGP30_Send_Byte(regaddr_H);           //发送控制地址
  SGP30_I2C_WaitAck();
  SGP30_Send_Byte(regaddr_L);    //发送数据
  SGP30_I2C_WaitAck();
  SGP30_IIC_Stop();
  delay_ms(100);
}

/******************************************************************
 * 函 数 名 称：SGP30_Read
 * 函 数 说 明：SGP30读取数据
 * 函 数 形 参：无
 * 函 数 返 回：32位数据(CO2高16位+TVOC低16位)
******************************************************************/
uint32_t SGP30_Read(void)
{
  uint32_t dat;
  uint8_t crc;

  SGP30_IIC_Start();
  SGP30_Send_Byte(0XB1); //发送器件地址+读指令
  SGP30_I2C_WaitAck();

  dat = SGP30_Read_Byte();//CO2数据高8位
  SGP30_IIC_Send_Ack(0);
  dat <<= 8;

  dat += SGP30_Read_Byte();//CO2数据低8位
  SGP30_IIC_Send_Ack(0);

  crc = SGP30_Read_Byte(); //CO2的CRC校验
  SGP30_IIC_Send_Ack(0);
  (void)crc; // 抑制未使用变量警告

  dat <<= 8;
  dat += SGP30_Read_Byte();//TVOC数据高8位
  SGP30_IIC_Send_Ack(0);

  dat <<= 8;
  dat += SGP30_Read_Byte();//TVOC数据低8位
  SGP30_IIC_Send_Ack(1);

  SGP30_IIC_Stop();
  return(dat);
}

/******************************************************************
 * 函 数 名 称：SGP30_Init
 * 函 数 说 明：SGP30初始化
 * 函 数 形 参：无
 * 函 数 返 回：无
******************************************************************/
void SGP30_Init(void)
{
    SGP30_GPIO_Init();
    SGP30_Write_cmd(0x20, 0x03);
}