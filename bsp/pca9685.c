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
 * 2024-03-22     LCKFB-LP    first version
 */

#include "pca9685.h"
#include "stdio.h"
#include "board.h"
#include <math.h>
#include "init.h"

// 舵机最大ID，你用到0~8，设9足够
#define SERVO_ID_MAX 9
// 存储两路舵机当前角度
int servo0_cur[SERVO_ID_MAX];  // setAngle() 通道
int servo1_cur[SERVO_ID_MAX];  // setAngle1()通道


/******************************************************************
 * 函 数 名 称：PCA9685_GPIO_Init
 * 函 数 说 明：PCA9685的引脚初始化
 * 函 数 形 参：无
 * 函 数 返 回：无
 * 作       者：LC
 * 备       注：无
******************************************************************/
void PCA9685_GPIO_Init(void)
{
        GPIO_InitTypeDef  GPIO_InitStructure;
        RCC_AHB1PeriphClockCmd(RCC_PCA9685_GPIO, ENABLE);

        GPIO_InitStructure.GPIO_Pin = GPIO_SDA|GPIO_SCL;
        GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;
        GPIO_InitStructure.GPIO_OType = GPIO_OType_OD;
        GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
        GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
        GPIO_Init(PORT_PCA9685, &GPIO_InitStructure);
}


/******************************************************************
 * 函 数 名 称：IIC_Start
 * 函 数 说 明：IIC起始时序
 * 函 数 形 参：无
 * 函 数 返 回：无
 * 作       者：LC
 * 备       注：无
******************************************************************/
void IIC_Start(void)
{
        SDA_OUT();

        SDA(1);
        delay_us(5);
        SCL(1);
        delay_us(5);

        SDA(0);
        delay_us(5);
        SCL(0);
        delay_us(5);

}
/******************************************************************
 * 函 数 名 称：IIC_Stop
 * 函 数 说 明：IIC停止信号
 * 函 数 形 参：无
 * 函 数 返 回：无
 * 作       者：LC
 * 备       注：无
******************************************************************/
void IIC_Stop(void)
{
        SDA_OUT();
        SCL(0);
        SDA(0);

        SCL(1);
        delay_us(5);
        SDA(1);
        delay_us(5);

}

/******************************************************************
 * 函 数 名 称：IIC_Send_Ack
 * 函 数 说 明：主机发送应答或者非应答信号
 * 函 数 形 参：0发送应答  1发送非应答
 * 函 数 返 回：无
 * 作       者：LC
 * 备       注：无
******************************************************************/
void IIC_Send_Ack(unsigned char ack)
{
        SDA_OUT();
        SCL(0);
        SDA(0);
        delay_us(5);
        if(!ack) SDA(0);
        else         SDA(1);
        SCL(1);
        delay_us(5);
        SCL(0);
        SDA(1);
}


/******************************************************************
 * 函 数 名 称：I2C_WaitAck
 * 函 数 说 明：等待从机应答
 * 函 数 形 参：无
 * 函 数 返 回：0有应答  1超时无应答
 * 作       者：LC
 * 备       注：无
******************************************************************/
unsigned char I2C_WaitAck(void)
{

        char ack = 0;
        unsigned char ack_flag = 10;
        SCL(0);
        SDA(1);
        SDA_IN();
        delay_us(5);
        SCL(1);
        delay_us(5);

        while( (SDA_GET()==1) && ( ack_flag ) )
        {
                        ack_flag--;
                        delay_us(5);
        }

        if( ack_flag <= 0 )
        {
                        IIC_Stop();
                        return 1;
        }
        else
        {
                        SCL(0);
                        SDA_OUT();
        }
        return ack;
}

/******************************************************************
 * 函 数 名 称：Send_Byte
 * 函 数 说 明：写入一个字节
 * 函 数 形 参：dat要写人的数据
 * 函 数 返 回：无
 * 作       者：LC
 * 备       注：无
******************************************************************/
void Send_Byte(uint8_t dat)
{
        int i = 0;
        SDA_OUT();
        SCL(0);//拉低时钟开始数据传输

        for( i = 0; i < 8; i++ )
        {
                SDA( (dat & 0x80) >> 7 );
                delay_us(1);
                SCL(1);
                delay_us(5);
                SCL(0);
                delay_us(5);
                dat<<=1;
        }
}

/******************************************************************
 * 函 数 名 称：Read_Byte
 * 函 数 说 明：IIC读时序
 * 函 数 形 参：无
 * 函 数 返 回：读到的数据
 * 作       者：LC
 * 备       注：无
******************************************************************/
unsigned char Read_Byte(void)
{
        unsigned char i,receive=0;
        SDA_IN();//SDA设置为输入
    for(i=0;i<8;i++ )
        {
                SCL(0);
                delay_us(5);
                SCL(1);
                delay_us(5);
                receive<<=1;
                if( SDA_GET() )
                {
                        receive|=1;
                }
                delay_us(5);
        }
        SCL(0);
        return receive;
}

/******************************************************************
 * 函 数 名 称：PCA9685_Write
 * 函 数 说 明：向PCA9685写命令或数据
 * 函 数 形 参：addr写入的寄存器地址    data写入的命令或数据
 * 函 数 返 回：无
 * 作       者：LC
 * 备       注：无
******************************************************************/
void PCA9685_Write(uint8_t addr,uint8_t data)
{
        IIC_Start();

        Send_Byte(PCA_Addr);
        I2C_WaitAck();

        Send_Byte(addr);
        I2C_WaitAck();

        Send_Byte(data);
        I2C_WaitAck();

        IIC_Stop();
}

void PCA9685_Write1(uint8_t addr,uint8_t data)
{
        IIC_Start();

        Send_Byte(PCA_Addr1);
        I2C_WaitAck();

        Send_Byte(addr);
        I2C_WaitAck();

        Send_Byte(data);
        I2C_WaitAck();

        IIC_Stop();
}

/******************************************************************
 * 函 数 名 称：PCA9685_Read
 * 函 数 说 明：读取PCA9685数据
 * 函 数 形 参：addr读取的寄存器地址
 * 函 数 返 回：读取的数据
 * 作       者：LC
 * 备       注：无
******************************************************************/
uint8_t PCA9685_Read(uint8_t addr)
{
        uint8_t data;

        IIC_Start();

        Send_Byte(PCA_Addr);
        I2C_WaitAck();

        Send_Byte(addr);
        I2C_WaitAck();

        IIC_Stop();

        delay_us(10);


        IIC_Start();

        Send_Byte(PCA_Addr|0x01);
        I2C_WaitAck();

        data = Read_Byte();
        IIC_Send_Ack(1);
        IIC_Stop();

        return data;
}

uint8_t PCA9685_Read1(uint8_t addr)
{
        uint8_t data;

        IIC_Start();

        Send_Byte(PCA_Addr1);
        I2C_WaitAck();

        Send_Byte(addr);
        I2C_WaitAck();

        IIC_Stop();

        delay_us(10);


        IIC_Start();

        Send_Byte(PCA_Addr1|0x01);
        I2C_WaitAck();

        data = Read_Byte();
        IIC_Send_Ack(1);
        IIC_Stop();

        return data;
}

/******************************************************************
 * 函 数 名 称：PCA9685_setPWM
 * 函 数 说 明：设置第num个PWM引脚，on默认为0，控制舵机旋转off角度
 * 函 数 形 参：num：设置第几个引脚输出，范围0~15
 *              on ：默认为0
 *              off：舵机旋转角度，范围：0~180
 * 函 数 返 回：无
 * 作       者：LC
 * 备       注：无
******************************************************************/
void PCA9685_setPWM(uint8_t num,uint32_t on,uint32_t off)
{
        IIC_Start();

        Send_Byte(PCA_Addr);
        I2C_WaitAck();

        Send_Byte(LED0_ON_L+4*num);
        I2C_WaitAck();

        Send_Byte(on&0xFF);
        I2C_WaitAck();

        Send_Byte(on>>8);
        I2C_WaitAck();

        Send_Byte(off&0xFF);
        I2C_WaitAck();

        Send_Byte(off>>8);
        I2C_WaitAck();

        IIC_Stop();

}

void PCA9685_setPWM1(uint8_t num,uint32_t on,uint32_t off)
{
        IIC_Start();

        Send_Byte(PCA_Addr1);
        I2C_WaitAck();

        Send_Byte(LED0_ON_L+4*num);
        I2C_WaitAck();

        Send_Byte(on&0xFF);
        I2C_WaitAck();

        Send_Byte(on>>8);
        I2C_WaitAck();

        Send_Byte(off&0xFF);
        I2C_WaitAck();

        Send_Byte(off>>8);
        I2C_WaitAck();

        IIC_Stop();

}


/******************************************************************
 * 函 数 名 称：PCA9685_setFreq
 * 函 数 说 明：设置PCA9685的输出频率
 * 函 数 形 参：freq
 * 函 数 返 回：无
 * 作       者：LC
 * 备       注：
floor语法：
FLOOR(number, significance)
    Number必需。要舍入的数值。
    Significance必需。要舍入到的倍数。
说明
    将参数 number 向下舍入（沿绝对值减小的方向）为最接近的 significance 的倍数。
    如果任一参数为非数值型，则 FLOOR 将返回错误值 #VALUE!。
    如果 number 的符号为正，且 significance 的符号为负，则 FLOOR 将返回错误值 #NUM!
示例
    公式                                说明                                                                结果
    FLOOR(3.7,2)                将 3.7 沿绝对值减小的方向向下舍入，使其等于最接近的 2 的倍数                2
    FLOOR(-2.5, -2)                将 -2.5 沿绝对值减小的方向向下舍入，使其等于最接近的 -2 的倍数                -2
******************************************************************/
void PCA9685_setFreq(float freq)
{
        uint8_t prescale,oldmode,newmode;

        double prescaleval;

//        freq *= 0.9;  // Correct for overshoot in the frequency setting (see issue #11).

//        PCA9685的内部时钟频率是25Mhz
//        公式: presale_Volue = round( 25000000/(4096 * update_rate) ) - 1
//        round = floor();  floor是数学函数，需要导入 math.h 文件
//        update_rate = freq;
        prescaleval = 25000000;
        prescaleval /= 4096;
        prescaleval /= freq;
        prescaleval -= 1;
        prescale = floor(prescaleval+0.5f);

        //返回MODE1地址上的内容（保护其他内容）
        oldmode = PCA9685_Read(PCA_Model);

        //在MODE1中设置SLEEP位
        newmode = (oldmode&0x7F)|0x10;
        //将更改的MODE1的值写入MODE1地址,使芯片睡眠
        PCA9685_Write(PCA_Model,newmode);
        //写入我们计算的设置频率的值
        //PCA_Pre = presale 地址是0xFE，可以数据手册里查找到
        PCA9685_Write(PCA_Pre,prescale);
        //重新复位
        PCA9685_Write(PCA_Model,oldmode);
        //等待复位完成
        delay_1ms(5);
        //设置MODE1寄存器开启自动递增
        PCA9685_Write(PCA_Model,oldmode|0xa1);
}

void PCA9685_setFreq1(float freq)
{
        uint8_t prescale,oldmode,newmode;

        double prescaleval;

//        freq *= 0.9;  // Correct for overshoot in the frequency setting (see issue #11).

//        PCA9685的内部时钟频率是25Mhz
//        公式: presale_Volue = round( 25000000/(4096 * update_rate) ) - 1
//        round = floor();  floor是数学函数，需要导入 math.h 文件
//        update_rate = freq;
        prescaleval = 25000000;
        prescaleval /= 4096;
        prescaleval /= freq;
        prescaleval -= 1;
        prescale = floor(prescaleval+0.5f);

        //返回MODE1地址上的内容（保护其他内容）
        oldmode = PCA9685_Read1(PCA_Model);

        //在MODE1中设置SLEEP位
        newmode = (oldmode&0x7F)|0x10;
        //将更改的MODE1的值写入MODE1地址,使芯片睡眠
        PCA9685_Write1(PCA_Model,newmode);
        //写入我们计算的设置频率的值
        //PCA_Pre = presale 地址是0xFE，可以数据手册里查找到
        PCA9685_Write1(PCA_Pre,prescale);
        //重新复位
        PCA9685_Write1(PCA_Model,oldmode);
        //等待复位完成
        delay_1ms(5);
        //设置MODE1寄存器开启自动递增
        PCA9685_Write1(PCA_Model,oldmode|0xa1);
}

//
/******************************************************************
 * 函 数 名 称：setAngle
 * 函 数 说 明：设置角度
 * 函 数 形 参：num要设置的PWM引脚     angle设置的角度
 * 函 数 返 回：无
 * 作       者：LC
 * 备       注：无
******************************************************************/
void setAngle(uint8_t id,uint8_t angle)
{
	    if(id >= SERVO_ID_MAX) return;

        uint32_t off = 0;

        off = (uint32_t)(145+angle*1.9);

        PCA9685_setPWM(id,0,off);
	    servo0_cur[id] = angle;
}

void setAngle1(uint8_t id,uint8_t angle)
{
	  if(id >= SERVO_ID_MAX) return;

        uint32_t off = 0;

        off = (uint32_t)(145+angle*1.9);

        PCA9685_setPWM1(id,0,off);
	  servo1_cur[id] = angle;
}

/**
 * @brief 获取舵机当前记录角度
 * @param isSet1 0=setAngle通道 1=setAngle1通道
 * @param id 舵机ID
 * @return 当前角度
 */
int getServoAngle(uint8_t isSet1, uint8_t id)
{
    if(id >= SERVO_ID_MAX) return 130; // 默认中位
    if(isSet1 == 0)
        return servo0_cur[id];
    else
        return servo1_cur[id];
}







void IIC_Start2(void)
{
        SDA_OUT();
	

        SDA(1);
        delay_us(5);
        SCL(1);
        delay_us(5);

        SDA(0);
        delay_us(5);
        SCL(0);
        delay_us(5);

}

void IIC_Stop2(void)
{
        SDA_OUT();
        SCL(0);
        SDA(0);

        SCL(1);
        delay_us(5);
        SDA(1);
        delay_us(5);

}


void IIC_Send_Ack2(unsigned char ack)
{
        SDA_OUT();
        SCL(0);
        SDA(0);
        delay_us(5);
        if(!ack) SDA(0);
        else         SDA(1);
        SCL(1);
        delay_us(5);
        SCL(0);
        SDA(1);
}



unsigned char I2C_WaitAck2(void)
{

        char ack = 0;
        unsigned char ack_flag = 10;
        SCL(0);
        SDA(1);
        SDA_IN();
        delay_us(5);
        SCL(1);
        delay_us(5);

        while( (SDA_GET()==1) && ( ack_flag ) )
        {
                        ack_flag--;
                        delay_us(5);
        }

        if( ack_flag <= 0 )
        {
                        IIC_Stop();
                        return 1;
        }
        else
        {
                        SCL(0);
                        SDA_OUT();
        }
        return ack;
}


void Send_Byte2(uint8_t dat)
{
        int i = 0;
        SDA_OUT();
        SCL2(0);//??????????

        for( i = 0; i < 8; i++ )
        {
                SDA( (dat & 0x80) >> 7 );
                delay_us(1);
                SCL(1);
                delay_us(5);
                SCL(0);
                delay_us(5);
                dat<<=1;
        }
}


unsigned char Read_Byte2(void)
{
        unsigned char i,receive=0;
        SDA_IN();//SDA?????
    for(i=0;i<8;i++ )
        {
                SCL(0);
                delay_us(5);
                SCL(1);
                delay_us(5);
                receive<<=1;
                if( SDA_GET() )
                {
                        receive|=1;
                }
                delay_us(5);
        }
        SCL(0);
        return receive;
}


void PCA9685_Write2(uint8_t addr,uint8_t data)
{
        IIC_Start2();

        Send_Byte2(PCA_Addr2);
        I2C_WaitAck2();

        Send_Byte2(addr);
        I2C_WaitAck2();

        Send_Byte2(data);
        I2C_WaitAck2();

        IIC_Stop2();
}



uint8_t PCA9685_Read2(uint8_t addr)
{
        uint8_t data;

        IIC_Start2();

        Send_Byte2(PCA_Addr2);
        I2C_WaitAck2();

        Send_Byte2(addr);
        I2C_WaitAck2();

        IIC_Stop2();

        delay_us(10);


        IIC_Start2();

        Send_Byte2(PCA_Addr2|0x01);
        I2C_WaitAck2();

        data = Read_Byte2();
        IIC_Send_Ack2(1);
        IIC_Stop2();

        return data;
}


void PCA9685_setPWM2(uint8_t num,uint32_t on,uint32_t off)
{
        IIC_Start2();

        Send_Byte2(PCA_Addr2);
        I2C_WaitAck2();

        Send_Byte2(LED0_ON_L+4*num);
        I2C_WaitAck2();

        Send_Byte2(on&0xFF);
        I2C_WaitAck2();

        Send_Byte2(on>>8);
        I2C_WaitAck2();

        Send_Byte2(off&0xFF);
        I2C_WaitAck2();

        Send_Byte2(off>>8);
        I2C_WaitAck2();

        IIC_Stop2();

}




void PCA9685_setFreq2(float freq)
{
        uint8_t prescale,oldmode,newmode;

        double prescaleval;


        prescaleval = 25000000;
        prescaleval /= 4096;
        prescaleval /= freq;
        prescaleval -= 1;
        prescale = floor(prescaleval+0.5f);

        //??MODE1??????(??????)
        oldmode = PCA9685_Read2(PCA_Model);

        //?MODE1???SLEEP?
        newmode = (oldmode&0x7F)|0x10;
        //????MODE1????MODE1??,?????
        PCA9685_Write2(PCA_Model,newmode);
        //?????????????
        //PCA_Pre = presale ???0xFE,??????????
        PCA9685_Write2(PCA_Pre,prescale);
        //????
        PCA9685_Write2(PCA_Model,oldmode);
        //??????
        delay_1ms(5);
        //??MODE1?????????
        PCA9685_Write2(PCA_Model,oldmode|0xa1);
}


//////////////////////////////////////////////////////

void PCA9685_Init2(float hz,uint8_t i2c_addr)
{
    PCA9685_GPIO_Init();
 

 

    delay_1ms(100);
}


void setAngle270(uint8_t num,uint16_t angle)
{
    uint32_t off = 0;
    if(angle > 270) angle = 270;
    
    // 60Hz ? 0~270???????
    off = 123 + (angle * 481) / 270;
    
    PCA9685_setPWM2(num, 0, off);

}


void setAngle359(uint8_t num, uint16_t angle)
{
    uint32_t off;
    if(angle > 359) angle = 359;
    
    // 60Hz ? 0~359???????
    off = 123 + ( (uint32_t)angle * 521 ) / 359;
    
    PCA9685_setPWM2(num, 0, off);
} 
void setServo360_Wheel(uint8_t num, int8_t speed)
{
    uint32_t off;
    if(speed > 100) speed = 100;
    if(speed < -100) speed = -100;
    off = 307 + (speed * 102)/100; // 1.5ms=307=????
    PCA9685_setPWM2(num, 0, off);
}
/******************************************************************
 * 函 数 名 称：PCA9685_Init
 * 函 数 说 明：PCA9685初始化，所有PWM输出频率配置与所有PWM引脚输出的舵机角度
 * 函 数 形 参：hz设置的初始频率  angle设置的初始角度
 * 函 数 返 回：无
 * 作       者：LC
 * 备       注：无
******************************************************************/
void PCA9685_Init(float hz,uint8_t angle)
{
//        uint32_t off = 0;

        PCA9685_GPIO_Init();

        //在MODE1地址上写0x00
        PCA9685_Write(PCA_Model,0x00);        //这一步很关键，如果没有这一步PCA9685就不会正常工作。

//        pwm.setPWMFreq(SERVO_FREQ)函数主要是设置PCA9685的输出频率，
//        PCA9685的16路PWM输出频率是一致的，所以是不能实现不同引脚不同频率的。
//        下面是setPWMFreq函数的内容，主要是根据频率计算PRE_SCALE的值。
        PCA9685_setFreq(hz);
				delay_1ms(100);
	      PCA9685_Write1(PCA_Model,0x00);        //这一步很关键，如果没有这一步PCA9685就不会正常工作。

        PCA9685_setFreq1(hz);
				PCA9685_Write2(PCA_Model,0x00); 
				PCA9685_setFreq2(hz); 
        //计算角度
//         off = (uint32_t)(145+angle*1.9);

//        //控制16个舵机输出off角度
//        PCA9685_setPWM(0,0,off);
//        PCA9685_setPWM(1,0,off);
//        PCA9685_setPWM(2,0,off);
//        PCA9685_setPWM(3,0,off);
//        PCA9685_setPWM(4,0,off);
//        PCA9685_setPWM(5,0,off);
//        PCA9685_setPWM(6,0,off);
//        PCA9685_setPWM(7,0,off);
//        PCA9685_setPWM(8,0,off);
//        PCA9685_setPWM(9,0,off);
//        PCA9685_setPWM(10,0,off);
//        PCA9685_setPWM(11,0,off);
//        PCA9685_setPWM(12,0,off);
//        PCA9685_setPWM(13,0,off);
//        PCA9685_setPWM(14,0,off);
//        PCA9685_setPWM(15,0,off);
//        PCA9685_setPWM1(0,0,off);
//        PCA9685_setPWM1(1,0,off);
//        PCA9685_setPWM1(2,0,off);
//        PCA9685_setPWM1(3,0,off);
//        PCA9685_setPWM1(4,0,off);
//        PCA9685_setPWM1(5,0,off);
//        PCA9685_setPWM1(6,0,off);
//        PCA9685_setPWM1(7,0,off);
//        PCA9685_setPWM1(8,0,off);
//        PCA9685_setPWM1(9,0,off);
//        PCA9685_setPWM1(10,0,off);
        delay_1ms(100);

}