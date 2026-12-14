#include "hex_hal.h"
#include "pca9685.h"
#include "bsp_uart.h"
#include <stdarg.h>
#include <string.h>

#define SERVO_STEP      5
#define DEVICE_DELAY_US(x) delay_us(x)

// 全局缓存：18路舵机 当前角度 + 目标角度
static int16_t servo_curr[18] = {1500};
static int16_t servo_target[18] = {1500};

// 底层硬件函数声明
extern int getServoAngle(uint8_t isSet1, uint8_t id);
extern void setAngle(uint8_t id, uint8_t target);
extern void setAngle1(uint8_t id, uint8_t target);

bool hal_servo_init(void)
{
    // 上电读取全部舵机初始角度填充缓存
    for(uint8_t i=0;i<9;i++) servo_curr[i] = getServoAngle(0,i);
    for(uint8_t i=0;i<9;i++) servo_curr[9+i] = getServoAngle(1,i);
    memcpy(servo_target, servo_curr, sizeof(servo_curr));
		PCA9685_Init(60,130);   
		return true;
}

// 仅设置目标，不立刻移动
bool hal_servo_set_angle(uint8_t servo_id, int16_t angle, uint16_t move_time)
{
    (void)move_time;
    if(servo_id >= 18) return false;
    servo_target[servo_id] = angle;
    return true;
}

// 主循环每10ms调用一次，所有舵机统一步进
void hal_servo_flush(void)
{
    for(uint8_t i=0;i<18;i++)
    {
        int16_t curr = servo_curr[i];
        int16_t tar = servo_target[i];
        if(curr == tar) continue;
        
        uint8_t board, ch;
        if(i <9){board=0; ch=i;}else{board=1; ch=i-9;}
        
        if(curr < tar) curr += SERVO_STEP;
        else curr -= SERVO_STEP;
        
        // 防止超调
        if((curr > tar && curr - SERVO_STEP < tar) || (curr < tar && curr + SERVO_STEP > tar))
            curr = tar;
        
        servo_curr[i] = curr;
        if(board == 0) setAngle(ch, curr);
        else setAngle1(ch, curr);
    }
}

void hal_servo_free_all(void)
{
    for(uint8_t i=0;i<18;i++) servo_target[i] = 1500;
    hal_servo_flush();
}

uint8_t hal_get_servo_id(leg_index_t leg, uint8_t joint)
{
    switch(leg)
    {
        case LEG_RR: return 0 + joint;
        case LEG_RM: return 3 + joint;
        case LEG_RF: return 6 + joint;
        case LEG_LR: return 9 + joint;
        case LEG_LM: return 12 + joint;
        case LEG_LF: return 15 + joint;
        default: return 0;
    }
}

// 其余调试、输入、IMU接口同上方案不变