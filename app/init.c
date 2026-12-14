#include "init.h"
#include "stm32f4xx.h"
#include "board.h"
#include "bsp_uart.h"
#include <stdio.h>
#include "pca9685.h"
#include "body.h"
#include "spi_icm42688.h"
#include "spi.h"
#include "IMU.h"

#define SGP30_READ_INTERVAL  1    /* 自主模式下每次调用都读取 */
    uint32_t CO2Data, TVOCData, sgp30_dat;
    static uint32_t sgp30_timer = 0;
		uint8_t stop_run_flag = 0;
		uint8_t run_a_flag = 0;
void init()
{
	board_init();
	

    PCA9685_Init(60,130);   
	
    delay_ms(1000);
		Posture1();

		/* 机械臂上电复位: 板C ch0~ch5 归到 INIT 姿态 */
		setAngle359(SERVO11_CH, angle11);   /* ch0 旋转 */
		setAngle270(SERVO0_CH,  angle0);    /* ch1 大臂 */
		setAngle270(SERVO3_CH,  angle3);    /* ch2 肩   */
		setAngle270(SERVO5_CH,  angle5);    /* ch3 小臂 */
		setAngle270(SERVO7_CH,  angle7);    /* ch4 底座 */
		setAngle270(SERVO9_CH,  angle9);    /* ch5 夹爪 */
		delay_ms(800);
		
		LOAR_USART_Init(115200);  // 初始化LoRa串口，波特率自行修改
    uart1_init(9600U);
    uart2_init(115200U);
    uart5_init(115200U);
    uart6_init(9600U);
		Bluetooth_Init();
    // 热成像初始化
    uint8_t emissivity_cmd[] = {0xA5, 0x45, 0x5F, 0x49};
    mlx90640_send_cmd(emissivity_cmd, 4);
    delay_ms(100);
    mlx90640_send_cmd(emissivity_cmd, 4);
    for(uint32_t i = 0; i < 200000; i++);

    // 自主引擎初始化
    Autonomous_Init();
}



void move_forward(int a) {
//    printf("执行：前进\n");
			x1(20,20,-20);
	
}

void move_backward(void) {
//    printf("执行：后退\n");
 
}

void move_left(void) {
//    printf("执行：左转\n");

}

void move_right(void) {
//    printf("执行：右转\n");

}

void move_up(void) {
//    printf("执行：上升\n");

}

void move_down(void) {
//    printf("执行：下降\n");

}

void halt(void) {
//    printf("执行：停止\n");

}

void Thermal_Human_Detect(void)
{
    if(thermal_en && stata == 1)
    {
        stata = 0;
        if(CHeck(data_buf))
        {
            uint16_t human_total = 0, left_human = 0, right_human = 0;
            
            for(uint8_t row = 0; row < IMAGE_HEIGHT; row++)
            {
                for(uint8_t col = 0; col < IMAGE_WIDTH; col++)
                {
                    uint16_t idx = FRAME_DATA_START + (row * IMAGE_WIDTH + col) * 2;
                    int16_t temp_raw = ((int16_t)data_buf[idx+1] << 8) | data_buf[idx];
                    float temp = (float)temp_raw / 100.0f;

                    if(temp >= HUMAN_TEMP_MIN && temp <= HUMAN_TEMP_MAX)
                    {
                        human_total++;
                        if(col < LEFT_REGION_END) left_human++;
                        else right_human++;
                    }
                }
            }

            if(human_total >= HUMAN_PIXEL_THRESHOLD)
            {
                /* 结构化输出: 供自主引擎使用 */
                sensors.human_detected = 1;
                if(left_human > right_human)
                {
                    sensors.human_dir = 0;  /* 左 */
                    UART6_printf("YES LEFT\r\n");
                }
                else if(right_human > left_human)
                {
                    sensors.human_dir = 1;  /* 右 */
                    UART6_printf("YES RIGHT\r\n");
                }
                else
                {
                    sensors.human_dir = 2;  /* 中间 */
                    UART6_printf("YES CENTER\r\n");
                }
            }
            else
            {
                sensors.human_detected = 0;
                UART6_printf("NO\r\n");
            }
        }
    }
}

void Lidar_BT_Arm_Process(void)
{
    // 激光雷达解析
    if(lidar_en && LIDAR_RX_CNT >= 5) LD14_Parse();

    // 蓝牙指令解析
    if(USART6_RX_FLAG == 1) bluetooth_parse();

    // 机械臂自动/手动模式
    if(sys_mode == MODE_AUTO)
    {
        UART_Parse_Vision_Data();
        System_Run();
    }
    else
    {
        manual_servo_process();
    }
}

void SGP30_Data_Read(void)
{
    if(sgp30_en)
    {
        sgp30_timer++;
        if(sgp30_timer >= SGP30_READ_INTERVAL)
        {
            sgp30_timer = 0;
            SGP30_Write_cmd(0x20, 0x08);
            delay_ms(12);
            sgp30_dat = SGP30_Read();

            if(sgp30_dat == 0xFFFFFFFF)
            {
                UART6_printf("SGP30 I2C Error! Check wiring\r\n");
            }
            else
            {
                CO2Data = (sgp30_dat & 0xFFFF0000) >> 16;
                TVOCData = sgp30_dat & 0x0000FFFF;
                UART6_printf("-------------------------------------\r\n");
                UART6_printf("CO2: %d ppm | TVOC: %d ppb\r\n", CO2Data, TVOCData);
                
                if(CO2Data > 600)
                {
                    UART6_printf("YES2\r\n");
                }
                else
                {
                    UART6_printf("NO2\r\n");
                }
                
                UART6_printf("-------------------------------------\r\n");
            }
        }
    }
}

uint8_t flag(void)
{
    /* 自主模式下: 运动指令(1-15, 22-23)切换巡逻方向, 不直接执行 */
    if(autonomous_en && run_a_flag >= 1 && run_a_flag <= 15)
    {
        auto_patrol_cmd = run_a_flag;
        run_a_flag = 0;
        UART6_printf("[AUTO] Patrol direction set to %d\r\n", auto_patrol_cmd);
        return 0;  /* 让自主引擎接管 */
    }
    if(autonomous_en && (run_a_flag == 22 || run_a_flag == 23))
    {
        auto_patrol_cmd = run_a_flag;
        run_a_flag = 0;
        UART6_printf("[AUTO] Patrol direction set to %d\r\n", auto_patrol_cmd);
        return 0;
    }
    /* 自主模式下: 单次动作指令(16-21 机械臂)正常执行一次, 然后恢复自主 */

    // a  run_a_flag = 1  前进
    if(run_a_flag == 1)
    {

			
        x1(-20,20,-20);
        return 1;
    }
    // b  run_a_flag = 2  后退
    else if(run_a_flag == 2)
    {
        x1(20,20,-20);
        return 1;
    }
    // e  run_a_flag = 3  快速前进
    else if(run_a_flag == 3)
    {
        x1(-40,20,-20);
        return 1;
    }
    // f  run_a_flag = 4  快速后退
    else if(run_a_flag == 4)
    {
        x1(40,20,-20);
        return 1;
    }
    // g  run_a_flag = 5  右转
    else if(run_a_flag == 5)
    {
        x2(20,20,-20);
        return 1;
    }
    // z  run_a_flag = 6  左转
    else if(run_a_flag == 6)
    {
        x2(-20,20,-20);
        return 1;
    }
    // i  run_a_flag = 7  快速左转
    else if(run_a_flag == 7)
    {
        x2(-40,20,-20);
        return 1;
    }
    // j  run_a_flag = 8  快速右转
    else if(run_a_flag == 8)
    {
        x2(40,20,-20);
        return 1;
    }
    // k  run_a_flag = 9  机身抬升10mm
    else if(run_a_flag == 9)
    {
			x5(30,20,-20);
        return 1;
    }
    // h  run_a_flag = 10
    else if(run_a_flag == 10)
    {
			x5(-30,20,-20);
        return 1;
    }
    // l  run_a_flag = 11
    else if(run_a_flag == 11)//爬楼
    {
			x1(-20,50,-50);
        return 1;
    }
    // m  run_a_flag = 12
    else if(run_a_flag == 12)
    {
			x1(-20,50,-40);
        return 1;
    }
    // n  run_a_flag = 13
    else if(run_a_flag == 13)
    {
			x1(20,60,-80);
        return 1;
    }
    // o  run_a_flag = 14
    else if(run_a_flag == 14)
    {
			Hexapod_Wave24(40, 10, 16);
        return 1;
    }
    // p  run_a_flag = 15
    else if(run_a_flag == 15)
    {
			Hexapod_Wave24(-40, 10, 16);
        return 1;
    }
    // q  run_a_flag = 16
    else if(run_a_flag == 16)
    {
			// ji_zhua1();  /* 已注释：yun2(3) 不再提供该函数，且 main(1).c 下 flag() 为死代码 */
			run_a_flag = 0;  // 执行后清除标志
        return 1;
    }
    // r  run_a_flag = 17
    else if(run_a_flag == 17)
    {
			// ji_zhua2();  /* 已注释：yun2(3) 不再提供该函数，且 main(1).c 下 flag() 为死代码 */
			run_a_flag = 0;  // 执行后清除标志
        return 1;
    }
    // s  run_a_flag = 18
    else if(run_a_flag == 18)
    {
			// ji_zhua3();  /* 已注释：yun2(3) 不再提供该函数，且 main(1).c 下 flag() 为死代码 */
			run_a_flag = 0;  // 执行后清除标志
        return 1;
    }
    // t  run_a_flag = 19
    else if(run_a_flag == 19)
    {
			// ji_na1();  /* 已注释：yun2(3) 不再提供该函数，且 main(1).c 下 flag() 为死代码 */
			run_a_flag = 0;  // 执行后清除标志
        return 1;
    }
		//u 
		else if(run_a_flag == 20)
    {
			// ji_na2();  /* 已注释：yun2(3) 不再提供该函数，且 main(1).c 下 flag() 为死代码 */
			run_a_flag = 0;  // 执行后清除标志
        return 1;
    }
    //v 
    else if(run_a_flag == 21)
    {
        // ji_na3();  /* 已注释：yun2(3) 不再提供该函数，且 main(1).c 下 flag() 为死代码 */
			run_a_flag = 0;  // 执行后清除标志
        return 1;
    }
    //w 
    else if(run_a_flag == 22)
    {
       x12(-20,20,-20);
        return 1;
    }
    //y 
    else if(run_a_flag == 23)
    {
       x12(20,20,-20);
        return 1;
    }
    //A 
    else if(run_a_flag == 24)
    {
        x2(10,15,-15);
        return 1;
    }
    //B 
    else if(run_a_flag == 25)
    {
       x12(-20,20,-20);
        return 1;
    }
    //C 
    else if(run_a_flag == 26)
    {
       x12(20,20,-20);
        return 1;
    }
    //D 
    else if(run_a_flag == 27)
    {
			x1(20,50,-50);
        return 1;
    }
    //E 
    else if(run_a_flag == 28)
    {

        return 1;
    }
    // F
    else if(run_a_flag == 29)
    {

        return 1;
    }
    // O - 启动自主模式
    else if(run_a_flag == 31)
    {
        Autonomous_Enable();
        run_a_flag = 0;
        return 0;
    }
    // P - 停止自主模式
    else if(run_a_flag == 32)
    {
        Autonomous_Disable();
        Posture1();
        run_a_flag = 0;
        return 0;
    }
    // x / c / d / 未知指令 run_a_flag=0/20 不执行运动
    return 0;
}