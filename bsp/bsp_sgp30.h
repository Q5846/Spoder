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
 * 2026-06-11     整合修改    所有宏加SGP30_前缀，解决与PCA9685冲突
 */

#ifndef _BSP_SGP30_H_
#define _BSP_SGP30_H_

#include "stm32f4xx.h"

// 端口移植（SGP30专用）
#define RCC_SGP30       RCC_AHB1Periph_GPIOB
#define PORT_SGP30      GPIOB

#define SGP30_GPIO_SDA  GPIO_Pin_10
#define SGP30_GPIO_SCL  GPIO_Pin_11

// 设置SDA输出模式（SGP30专用）
#define SGP30_SDA_OUT() {        \
                        GPIO_InitTypeDef  GPIO_InitStructure; \
                        GPIO_InitStructure.GPIO_Pin = SGP30_GPIO_SDA; \
                        GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT; \
                        GPIO_InitStructure.GPIO_OType = GPIO_OType_OD; \
                        GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz; \
                        GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP; \
                        GPIO_Init(PORT_SGP30, &GPIO_InitStructure); \
                     }
// 设置SDA输入模式（SGP30专用）
#define SGP30_SDA_IN()  {        \
                        GPIO_InitTypeDef  GPIO_InitStructure; \
                        GPIO_InitStructure.GPIO_Pin = SGP30_GPIO_SDA; \
                        GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN; \
                        GPIO_InitStructure.GPIO_OType = GPIO_OType_OD; \
                        GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz; \
                        GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP; \
                        GPIO_Init(PORT_SGP30, &GPIO_InitStructure); \
                    }
// 获取SDA引脚电平（SGP30专用）
#define SGP30_SDA_GET() GPIO_ReadInputDataBit(PORT_SGP30, SGP30_GPIO_SDA)
// SDA与SCL输出（SGP30专用）
#define SGP30_SDA(x)    GPIO_WriteBit(PORT_SGP30, SGP30_GPIO_SDA, (x?Bit_SET:Bit_RESET) )
#define SGP30_SCL(x)    GPIO_WriteBit(PORT_SGP30, SGP30_GPIO_SCL, (x?Bit_SET:Bit_RESET) )

void SGP30_Init(void);
uint32_t SGP30_Read(void);
void SGP30_Write_cmd(uint8_t a, uint8_t b);

#endif
