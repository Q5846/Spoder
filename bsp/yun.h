#ifndef __YUN_H__
#define __YUN_H__

// 关节角度定义
// 关节0（髋关节前后摆动）：60°(后)-130°(中)-220°(前)
// 关节1（大腿上下抬起）：60°(上)-130°(中)-220°(下)
// 关节2（小腿上下抬起）：60°(收)-130°(中)-220°(伸)



//#define t1   125
//#define t2   135
//#define t3   125
//#define t4   155
//#define t5   133
//#define t6   132



//#define r1   210
//#define r2   220
//#define r3   220
//#define r4   210
//#define r5   220
//#define r6   220

//#define e1   55
//#define e2   45
//#define e3   50
//#define e4   45
//#define e5   45
//#define e6   45




#define t1   125
#define t2   135
#define t3   125
#define t4   150
#define t5   133
#define t6   132



#define r1   80
#define r2   90
#define r3   90
#define r4   80
#define r5   90
#define r6   90

#define e1   175
#define e2   165
#define e3   170
#define e4   165
#define e5   165
#define e6   165

//基本形态

#define xt0   -30
#define xt1   60


#define rr1   r1
#define rr2   r2
#define rr3   r3
#define rr4   r4
#define rr5   r5
#define rr6   r6

#define ee1   e1
#define ee2   e2
#define ee3   e3
#define ee4   e4 
#define ee5   e5
#define ee6   e6 

//窄形态

#define t1_collapse   95
#define t2_collapse   102
#define t3_collapse   125
#define t4_collapse   150
#define t5_collapse   163
#define t6_collapse   165

#define r1_collapse   35
#define r2_collapse   45
#define r3_collapse   45
#define r4_collapse   35
#define r5_collapse   40
#define r6_collapse   45

#define e1_collapse   125
#define e2_collapse   115
#define e3_collapse   120
#define e4_collapse   115
#define e5_collapse   115
#define e6_collapse   115


//低形态


#define ttt1   144
#define ttt2   150
#define ttt3   133
#define ttt4   132
#define ttt5   154
#define ttt6   154

#define rrr1   83
#define rrr2   85
#define rrr3   88
#define rrr4   83
#define rrr5   83
#define rrr6   88

#define eee1   152
#define eee2   150
#define eee3   145
#define eee4   155
#define eee5   150
#define eee6   148

// ==================== 关节角度定义 ====================
#define HIP_MIN     60      // 髋关节向后极限
#define HIP_MID     130     // 髋关节中间位置
#define HIP_MAX     270     // 髋关节向前极限

#define THIGH_UP    60      // 大腿抬起（身体降低）
#define THIGH_MID   130     // 大腿水平
#define THIGH_DOWN  270     // 大腿放下（身体升高）

#define SHIN_UP     60      // 小腿收起
#define SHIN_MID    130     // 小腿中间
#define SHIN_DOWN   270     // 小腿放下

// ==================== 延时定义 ====================
#define DELAY_SHORT     50000       // 50ms
#define DELAY_MEDIUM    200000      // 200ms  
#define DELAY_LONG      500000      // 500ms
#define DELAY_VERY_LONG 1000000     // 1s


// ==================== 函数声明 ====================

void Posture1();
void Posture2();
void ServoSlowMove(uint8_t isSet1, uint8_t id, int target);
void ServoFastMove(uint8_t isSet1, uint8_t id, int target);
void reset();
void reset1();
void set_rotate();
void set_rotat();
void zz(int a,int b,int c,float d);
void set_step_size(int a,int b,int c,float d);
void set_step_h(int a,int b,int c,float d);
void four(int a,int b,int c);
void fou1(int a,int b,int c);
void fou2(int a,int b,int c);
void fou3(int a,int b,int c);

// 基础腿控制函数 -------------------------------------
void leftFrontLeg(int hip, int thigh, int shin);     // 左前腿 (腿0)
void leftMiddleLeg(int hip, int thigh, int shin);    // 左中腿 (腿1)
void leftRearLeg(int hip, int thigh, int shin);      // 左后腿 (腿2)
void rightFrontLeg(int hip, int thigh, int shin);    // 右前腿 (腿3)
void rightMiddleLeg(int hip, int thigh, int shin);   // 右中腿 (腿4)
void rightRearLeg(int hip, int thigh, int shin);     // 右后腿 (腿5)

//三条腿控制
void zuot(int a,int b,int c);
void yout(int a,int b,int c);

// 初始化函数 -----------------------------------------
void initHexapod(void);                               // 初始化所有腿
void allLegsStand(void);                              // 所有腿回到站立姿态
void allLegsMiddle(void);                             // 所有腿回到中间位置

// 身体姿态控制 ---------------------------------------
void bodyUp(void);                                    // 身体升高
void bodyDown(void);                                  // 身体降低
void bodyLeanForward(void);                           // 身体前倾
void bodyLeanBackward(void);                          // 身体后倾
void bodyLeanLeft(void);                              // 身体左倾
void bodyLeanRight(void);                             // 身体右倾

// 三角步态（最快行走方式）----------------------------
void tripodGaitForward(int steps, float delay_ms);     // 三角步态前进
void tripodGaitBackward(int steps, int delay_ms);    // 三角步态后退
void tripodGaitLeft(int steps, int delay_ms);        // 三角步态左移
void tripodGaitRight(int steps, int delay_ms);       // 三角步态右移

// 波浪步态（慢速稳定行走）----------------------------
void waveGaitForward(int steps, int delay_ms);       // 波浪步态前进
void waveGaitBackward(int steps, int delay_ms);      // 波浪步态后退
void waveGaitLeft(int steps, int delay_ms);          // 波浪步态左移
void waveGaitRight(int steps, int delay_ms);         // 波浪步态右移

// 转弯控制 -------------------------------------------
void turnLeftInPlace(int steps, int delay_ms);       // 原地左转
void turnRightInPlace(int steps, int delay_ms);      // 原地右转
void turnLeftForward(int steps, int delay_ms);       // 左转前进
void turnRightForward(int steps, int delay_ms);      // 右转前进
void turnLeftBackward(int steps, int delay_ms);      // 左转后退
void turnRightBackward(int steps, int delay_ms);     // 右转后退

// 单腿控制 -------------------------------------------
void liftLeg(int leg_id, int duration_ms);           // 抬起指定腿
void stepForward(int leg_id, int duration_ms);       // 单腿向前跨步
void stepBackward(int leg_id, int duration_ms);      // 单腿向后跨步
void stepLeft(int leg_id, int duration_ms);          // 单腿向左跨步
void stepRight(int leg_id, int duration_ms);         // 单腿向右跨步
void waveLeg(int leg_id, int times);                  // 单腿摆动

// 特殊动作 -------------------------------------------
void nodHead(int times);                              // 点头动作
void shakeHead(int times);                            // 摇头动作
void raiseBody(void);                                 // 抬身动作
void squatDown(void);                                 // 下蹲动作
void pushUp(int times);                               // 俯卧撑动作
void dance(int steps);                                // 简单舞蹈

// 步态组合动作 ---------------------------------------
void walkForward(int steps, int speed);              // 前进（自动选择步态）
void walkBackward(int steps, int speed);             // 后退
void walkLeft(int steps, int speed);                 // 左移
void walkRight(int steps, int speed);                // 右移
void rotateLeft(int steps, int speed);               // 左旋转
void rotateRight(int steps, int speed);              // 右旋转

// 调试函数 -------------------------------------------
void testAllJoints(void);                             // 测试所有关节
void testLeg(int leg_id);                             // 测试指定腿
void calibrateLegs(void);                             // 校准所有
void x12(int a,int b,int c);
void x1(int a,int b,int c);
void x11(int a,int b,int c);
void x2(int a,int b,int c);
void x3(int a,int b,int c);
void x4(int a,int b,int c);
void x5(int a, int b, int c);
void HexUp(uint16_t c_offset);
void Hexapod_Ripple_Lift(uint8_t legNo, int a, int b, int c);
void Hexapod_Ripple_Walk(int step_a, int hip_b, int lift_c);
void Hexapod_Ripple12(int a, int b, int c);

void Hexapod_Ripple_Lift(uint8_t legNo, int a, int b, int c);
void Hexapod_Wave24(int a, int b, int c);
void x515();
#endif

/*

#include "hexapod.h"

// ==================== 基础腿控制 ====================

void leftFrontLeg(int hip, int thigh, int shin) {
    setAngle(0, hip);
    setAngle(1, thigh);
    setAngle(2, shin);
}

void leftMiddleLeg(int hip, int thigh, int shin) {
    setAngle(3, hip);
    setAngle(4, thigh);
    setAngle(5, shin);
}

void leftRearLeg(int hip, int thigh, int shin) {
    setAngle(6, hip);
    setAngle(7, thigh);
    setAngle(8, shin);
}

void rightFrontLeg(int hip, int thigh, int shin) {
    setAngle1(0, hip);
    setAngle1(1, thigh);
    setAngle1(2, shin);
}

void rightMiddleLeg(int hip, int thigh, int shin) {
    setAngle1(3, hip);
    setAngle1(4, thigh);
    setAngle1(5, shin);
}

void rightRearLeg(int hip, int thigh, int shin) {
    setAngle1(6, hip);
    setAngle1(7, thigh);
    setAngle1(8, shin);
}

// ==================== 初始化 ====================

void initHexapod(void) {
    allLegsStand();
    DEVICE_DELAY_US(DELAY_VERY_LONG);
}

void allLegsStand(void) {
    leftFrontLeg(HIP_MID, THIGH_MID, SHIN_MID);
    leftMiddleLeg(HIP_MID, THIGH_MID, SHIN_MID);
    leftRearLeg(HIP_MID, THIGH_MID, SHIN_MID);
    rightFrontLeg(HIP_MID, THIGH_MID, SHIN_MID);
    rightMiddleLeg(HIP_MID, THIGH_MID, SHIN_MID);
    rightRearLeg(HIP_MID, THIGH_MID, SHIN_MID);
}

void allLegsMiddle(void) {
    allLegsStand();
}

// ==================== 身体姿态 ====================

void bodyUp(void) {
    leftFrontLeg(HIP_MID, THIGH_DOWN, SHIN_DOWN);
    leftMiddleLeg(HIP_MID, THIGH_DOWN, SHIN_DOWN);
    leftRearLeg(HIP_MID, THIGH_DOWN, SHIN_DOWN);
    rightFrontLeg(HIP_MID, THIGH_DOWN, SHIN_DOWN);
    rightMiddleLeg(HIP_MID, THIGH_DOWN, SHIN_DOWN);
    rightRearLeg(HIP_MID, THIGH_DOWN, SHIN_DOWN);
}

void bodyDown(void) {
    leftFrontLeg(HIP_MID, THIGH_UP, SHIN_UP);
    leftMiddleLeg(HIP_MID, THIGH_UP, SHIN_UP);
    leftRearLeg(HIP_MID, THIGH_UP, SHIN_UP);
    rightFrontLeg(HIP_MID, THIGH_UP, SHIN_UP);
    rightMiddleLeg(HIP_MID, THIGH_UP, SHIN_UP);
    rightRearLeg(HIP_MID, THIGH_UP, SHIN_UP);
}

void bodyLeanForward(void) {
    leftFrontLeg(HIP_MID, THIGH_UP, SHIN_UP);
    rightFrontLeg(HIP_MID, THIGH_UP, SHIN_UP);
    leftMiddleLeg(HIP_MID, THIGH_MID, SHIN_MID);
    rightMiddleLeg(HIP_MID, THIGH_MID, SHIN_MID);
    leftRearLeg(HIP_MID, THIGH_DOWN, SHIN_DOWN);
    rightRearLeg(HIP_MID, THIGH_DOWN, SHIN_DOWN);
}

void bodyLeanBackward(void) {
    leftFrontLeg(HIP_MID, THIGH_DOWN, SHIN_DOWN);
    rightFrontLeg(HIP_MID, THIGH_DOWN, SHIN_DOWN);
    leftMiddleLeg(HIP_MID, THIGH_MID, SHIN_MID);
    rightMiddleLeg(HIP_MID, THIGH_MID, SHIN_MID);
    leftRearLeg(HIP_MID, THIGH_UP, SHIN_UP);
    rightRearLeg(HIP_MID, THIGH_UP, SHIN_UP);
}

void bodyLeanLeft(void) {
    leftFrontLeg(HIP_MID, THIGH_UP, SHIN_UP);
    leftMiddleLeg(HIP_MID, THIGH_UP, SHIN_UP);
    leftRearLeg(HIP_MID, THIGH_UP, SHIN_UP);
    rightFrontLeg(HIP_MID, THIGH_DOWN, SHIN_DOWN);
    rightMiddleLeg(HIP_MID, THIGH_DOWN, SHIN_DOWN);
    rightRearLeg(HIP_MID, THIGH_DOWN, SHIN_DOWN);
}

void bodyLeanRight(void) {
    leftFrontLeg(HIP_MID, THIGH_DOWN, SHIN_DOWN);
    leftMiddleLeg(HIP_MID, THIGH_DOWN, SHIN_DOWN);
    leftRearLeg(HIP_MID, THIGH_DOWN, SHIN_DOWN);
    rightFrontLeg(HIP_MID, THIGH_UP, SHIN_UP);
    rightMiddleLeg(HIP_MID, THIGH_UP, SHIN_UP);
    rightRearLeg(HIP_MID, THIGH_UP, SHIN_UP);
}

// ==================== 三角步态 ====================

void tripodGaitForward(int steps, int delay_ms) {
    for(int i = 0; i < steps; i++) {
        // 组A抬起：左前、右中、左后
        leftFrontLeg(HIP_MAX, THIGH_UP, SHIN_UP);
        rightMiddleLeg(HIP_MIN, THIGH_UP, SHIN_UP);
        leftRearLeg(HIP_MAX, THIGH_UP, SHIN_UP);
        // 组B支撑：右前、左中、右后
        rightFrontLeg(HIP_MIN, THIGH_DOWN, SHIN_DOWN);
        leftMiddleLeg(HIP_MIN, THIGH_DOWN, SHIN_DOWN);
        rightRearLeg(HIP_MIN, THIGH_DOWN, SHIN_DOWN);
        DEVICE_DELAY_US(delay_ms * 1000);
        
        // 组A放下，组B抬起
        leftFrontLeg(HIP_MAX, THIGH_DOWN, SHIN_DOWN);
        rightMiddleLeg(HIP_MIN, THIGH_DOWN, SHIN_DOWN);
        leftRearLeg(HIP_MAX, THIGH_DOWN, SHIN_DOWN);
        rightFrontLeg(HIP_MIN, THIGH_UP, SHIN_UP);
        leftMiddleLeg(HIP_MIN, THIGH_UP, SHIN_UP);
        rightRearLeg(HIP_MIN, THIGH_UP, SHIN_UP);
        DEVICE_DELAY_US(delay_ms * 1000);
        
        allLegsStand();
        DEVICE_DELAY_US(DELAY_SHORT);
    }
}

void tripodGaitBackward(int steps, int delay_ms) {
    for(int i = 0; i < steps; i++) {
        // 组A抬起向后
        leftFrontLeg(HIP_MIN, THIGH_UP, SHIN_UP);
        rightMiddleLeg(HIP_MAX, THIGH_UP, SHIN_UP);
        leftRearLeg(HIP_MIN, THIGH_UP, SHIN_UP);
        // 组B支撑向前
        rightFrontLeg(HIP_MAX, THIGH_DOWN, SHIN_DOWN);
        leftMiddleLeg(HIP_MAX, THIGH_DOWN, SHIN_DOWN);
        rightRearLeg(HIP_MAX, THIGH_DOWN, SHIN_DOWN);
        DEVICE_DELAY_US(delay_ms * 1000);
        
        // 组A放下，组B抬起
        leftFrontLeg(HIP_MIN, THIGH_DOWN, SHIN_DOWN);
        rightMiddleLeg(HIP_MAX, THIGH_DOWN, SHIN_DOWN);
        leftRearLeg(HIP_MIN, THIGH_DOWN, SHIN_DOWN);
        rightFrontLeg(HIP_MAX, THIGH_UP, SHIN_UP);
        leftMiddleLeg(HIP_MAX, THIGH_UP, SHIN_UP);
        rightRearLeg(HIP_MAX, THIGH_UP, SHIN_UP);
        DEVICE_DELAY_US(delay_ms * 1000);
        
        allLegsStand();
        DEVICE_DELAY_US(DELAY_SHORT);
    }
}

void tripodGaitLeft(int steps, int delay_ms) {
    for(int i = 0; i < steps; i++) {
        leftFrontLeg(HIP_MIN, THIGH_UP, SHIN_UP);
        leftMiddleLeg(HIP_MIN, THIGH_UP, SHIN_UP);
        leftRearLeg(HIP_MIN, THIGH_UP, SHIN_UP);
        rightFrontLeg(HIP_MAX, THIGH_UP, SHIN_UP);
        rightMiddleLeg(HIP_MAX, THIGH_UP, SHIN_UP);
        rightRearLeg(HIP_MAX, THIGH_UP, SHIN_UP);
        DEVICE_DELAY_US(delay_ms * 1000);
        
        leftFrontLeg(HIP_MIN, THIGH_DOWN, SHIN_DOWN);
        leftMiddleLeg(HIP_MIN, THIGH_DOWN, SHIN_DOWN);
        leftRearLeg(HIP_MIN, THIGH_DOWN, SHIN_DOWN);
        rightFrontLeg(HIP_MAX, THIGH_DOWN, SHIN_DOWN);
        rightMiddleLeg(HIP_MAX, THIGH_DOWN, SHIN_DOWN);
        rightRearLeg(HIP_MAX, THIGH_DOWN, SHIN_DOWN);
        DEVICE_DELAY_US(delay_ms * 500);
        
        allLegsStand();
        DEVICE_DELAY_US(DELAY_SHORT);
    }
}

void tripodGaitRight(int steps, int delay_ms) {
    for(int i = 0; i < steps; i++) {
        leftFrontLeg(HIP_MAX, THIGH_UP, SHIN_UP);
        leftMiddleLeg(HIP_MAX, THIGH_UP, SHIN_UP);
        leftRearLeg(HIP_MAX, THIGH_UP, SHIN_UP);
        rightFrontLeg(HIP_MIN, THIGH_UP, SHIN_UP);
        rightMiddleLeg(HIP_MIN, THIGH_UP, SHIN_UP);
        rightRearLeg(HIP_MIN, THIGH_UP, SHIN_UP);
        DEVICE_DELAY_US(delay_ms * 1000);
        
        leftFrontLeg(HIP_MAX, THIGH_DOWN, SHIN_DOWN);
        leftMiddleLeg(HIP_MAX, THIGH_DOWN, SHIN_DOWN);
        leftRearLeg(HIP_MAX, THIGH_DOWN, SHIN_DOWN);
        rightFrontLeg(HIP_MIN, THIGH_DOWN, SHIN_DOWN);
        rightMiddleLeg(HIP_MIN, THIGH_DOWN, SHIN_DOWN);
        rightRearLeg(HIP_MIN, THIGH_DOWN, SHIN_DOWN);
        DEVICE_DELAY_US(delay_ms * 500);
        
        allLegsStand();
        DEVICE_DELAY_US(DELAY_SHORT);
    }
}

// ==================== 波浪步态 ====================

void waveGaitForward(int steps, int delay_ms) {
    for(int s = 0; s < steps; s++) {
        // 左后
        leftRearLeg(HIP_MAX, THIGH_UP, SHIN_UP);
        DEVICE_DELAY_US(delay_ms * 500);
        leftRearLeg(HIP_MAX, THIGH_DOWN, SHIN_DOWN);
        DEVICE_DELAY_US(delay_ms * 200);
        
        // 左中
        leftMiddleLeg(HIP_MAX, THIGH_UP, SHIN_UP);
        DEVICE_DELAY_US(delay_ms * 500);
        leftMiddleLeg(HIP_MAX, THIGH_DOWN, SHIN_DOWN);
        DEVICE_DELAY_US(delay_ms * 200);
        
        // 左前
        leftFrontLeg(HIP_MAX, THIGH_UP, SHIN_UP);
        DEVICE_DELAY_US(delay_ms * 500);
        leftFrontLeg(HIP_MAX, THIGH_DOWN, SHIN_DOWN);
        DEVICE_DELAY_US(delay_ms * 200);
        
        // 右后
        rightRearLeg(HIP_MAX, THIGH_UP, SHIN_UP);
        DEVICE_DELAY_US(delay_ms * 500);
        rightRearLeg(HIP_MAX, THIGH_DOWN, SHIN_DOWN);
        DEVICE_DELAY_US(delay_ms * 200);
        
        // 右中
        rightMiddleLeg(HIP_MAX, THIGH_UP, SHIN_UP);
        DEVICE_DELAY_US(delay_ms * 500);
        rightMiddleLeg(HIP_MAX, THIGH_DOWN, SHIN_DOWN);
        DEVICE_DELAY_US(delay_ms * 200);
        
        // 右前
        rightFrontLeg(HIP_MAX, THIGH_UP, SHIN_UP);
        DEVICE_DELAY_US(delay_ms * 500);
        rightFrontLeg(HIP_MAX, THIGH_DOWN, SHIN_DOWN);
        DEVICE_DELAY_US(delay_ms * 200);
        
        allLegsStand();
        DEVICE_DELAY_US(delay_ms * 500);
    }
}

void waveGaitBackward(int steps, int delay_ms) {
    for(int s = 0; s < steps; s++) {
        // 右前
        rightFrontLeg(HIP_MIN, THIGH_UP, SHIN_UP);
        DEVICE_DELAY_US(delay_ms * 500);
        rightFrontLeg(HIP_MIN, THIGH_DOWN, SHIN_DOWN);
        DEVICE_DELAY_US(delay_ms * 200);
        
        // 右中
        rightMiddleLeg(HIP_MIN, THIGH_UP, SHIN_UP);
        DEVICE_DELAY_US(delay_ms * 500);
        rightMiddleLeg(HIP_MIN, THIGH_DOWN, SHIN_DOWN);
        DEVICE_DELAY_US(delay_ms * 200);
        
        // 右后
        rightRearLeg(HIP_MIN, THIGH_UP, SHIN_UP);
        DEVICE_DELAY_US(delay_ms * 500);
        rightRearLeg(HIP_MIN, THIGH_DOWN, SHIN_DOWN);
        DEVICE_DELAY_US(delay_ms * 200);
        
        // 左前
        leftFrontLeg(HIP_MIN, THIGH_UP, SHIN_UP);
        DEVICE_DELAY_US(delay_ms * 500);
        leftFrontLeg(HIP_MIN, THIGH_DOWN, SHIN_DOWN);
        DEVICE_DELAY_US(delay_ms * 200);
        
        // 左中
        leftMiddleLeg(HIP_MIN, THIGH_UP, SHIN_UP);
        DEVICE_DELAY_US(delay_ms * 500);
        leftMiddleLeg(HIP_MIN, THIGH_DOWN, SHIN_DOWN);
        DEVICE_DELAY_US(delay_ms * 200);
        
        // 左后
        leftRearLeg(HIP_MIN, THIGH_UP, SHIN_UP);
        DEVICE_DELAY_US(delay_ms * 500);
        leftRearLeg(HIP_MIN, THIGH_DOWN, SHIN_DOWN);
        DEVICE_DELAY_US(delay_ms * 200);
        
        allLegsStand();
        DEVICE_DELAY_US(delay_ms * 500);
    }
}

void waveGaitLeft(int steps, int delay_ms) {
    for(int s = 0; s < steps; s++) {
        // 简化实现：使用三角步态左移
        tripodGaitLeft(1, delay_ms);
    }
}

void waveGaitRight(int steps, int delay_ms) {
    for(int s = 0; s < steps; s++) {
        tripodGaitRight(1, delay_ms);
    }
}

// ==================== 转弯控制 ====================

void turnLeftInPlace(int steps, int delay_ms) {
    for(int i = 0; i < steps; i++) {
        leftFrontLeg(HIP_MIN, THIGH_MID, SHIN_MID);
        leftMiddleLeg(HIP_MIN, THIGH_MID, SHIN_MID);
        leftRearLeg(HIP_MIN, THIGH_MID, SHIN_MID);
        rightFrontLeg(HIP_MAX, THIGH_MID, SHIN_MID);
        rightMiddleLeg(HIP_MAX, THIGH_MID, SHIN_MID);
        rightRearLeg(HIP_MAX, THIGH_MID, SHIN_MID);
        DEVICE_DELAY_US(delay_ms * 1000);
        
        bodyDown();
        DEVICE_DELAY_US(DELAY_MEDIUM);
        allLegsStand();
        DEVICE_DELAY_US(DELAY_MEDIUM);
    }
}

void turnRightInPlace(int steps, int delay_ms) {
    for(int i = 0; i < steps; i++) {
        leftFrontLeg(HIP_MAX, THIGH_MID, SHIN_MID);
        leftMiddleLeg(HIP_MAX, THIGH_MID, SHIN_MID);
        leftRearLeg(HIP_MAX, THIGH_MID, SHIN_MID);
        rightFrontLeg(HIP_MIN, THIGH_MID, SHIN_MID);
        rightMiddleLeg(HIP_MIN, THIGH_MID, SHIN_MID);
        rightRearLeg(HIP_MIN, THIGH_MID, SHIN_MID);
        DEVICE_DELAY_US(delay_ms * 1000);
        
        bodyDown();
        DEVICE_DELAY_US(DELAY_MEDIUM);
        allLegsStand();
        DEVICE_DELAY_US(DELAY_MEDIUM);
    }
}

void turnLeftForward(int steps, int delay_ms) {
    for(int i = 0; i < steps; i++) {
        // 左腿小步，右腿大步
        leftFrontLeg(HIP_MID, THIGH_UP, SHIN_UP);
        leftMiddleLeg(HIP_MID, THIGH_UP, SHIN_UP);
        leftRearLeg(HIP_MID, THIGH_UP, SHIN_UP);
        rightFrontLeg(HIP_MAX, THIGH_UP, SHIN_UP);
        rightMiddleLeg(HIP_MAX, THIGH_UP, SHIN_UP);
        rightRearLeg(HIP_MAX, THIGH_UP, SHIN_UP);
        DEVICE_DELAY_US(delay_ms * 1000);
        
        leftFrontLeg(HIP_MID, THIGH_DOWN, SHIN_DOWN);
        leftMiddleLeg(HIP_MID, THIGH_DOWN, SHIN_DOWN);
        leftRearLeg(HIP_MID, THIGH_DOWN, SHIN_DOWN);
        rightFrontLeg(HIP_MAX, THIGH_DOWN, SHIN_DOWN);
        rightMiddleLeg(HIP_MAX, THIGH_DOWN, SHIN_DOWN);
        rightRearLeg(HIP_MAX, THIGH_DOWN, SHIN_DOWN);
        DEVICE_DELAY_US(delay_ms * 500);
        
        allLegsStand();
        DEVICE_DELAY_US(DELAY_SHORT);
    }
}

void turnRightForward(int steps, int delay_ms) {
    for(int i = 0; i < steps; i++) {
        leftFrontLeg(HIP_MAX, THIGH_UP, SHIN_UP);
        leftMiddleLeg(HIP_MAX, THIGH_UP, SHIN_UP);
        leftRearLeg(HIP_MAX, THIGH_UP, SHIN_UP);
        rightFrontLeg(HIP_MID, THIGH_UP, SHIN_UP);
        rightMiddleLeg(HIP_MID, THIGH_UP, SHIN_UP);
        rightRearLeg(HIP_MID, THIGH_UP, SHIN_UP);
        DEVICE_DELAY_US(delay_ms * 1000);
        
        leftFrontLeg(HIP_MAX, THIGH_DOWN, SHIN_DOWN);
        leftMiddleLeg(HIP_MAX, THIGH_DOWN, SHIN_DOWN);
        leftRearLeg(HIP_MAX, THIGH_DOWN, SHIN_DOWN);
        rightFrontLeg(HIP_MID, THIGH_DOWN, SHIN_DOWN);
        rightMiddleLeg(HIP_MID, THIGH_DOWN, SHIN_DOWN);
        rightRearLeg(HIP_MID, THIGH_DOWN, SHIN_DOWN);
        DEVICE_DELAY_US(delay_ms * 500);
        
        allLegsStand();
        DEVICE_DELAY_US(DELAY_SHORT);
    }
}

void turnLeftBackward(int steps, int delay_ms) {
    for(int i = 0; i < steps; i++) {
        leftFrontLeg(HIP_MID, THIGH_UP, SHIN_UP);
        leftMiddleLeg(HIP_MID, THIGH_UP, SHIN_UP);
        leftRearLeg(HIP_MID, THIGH_UP, SHIN_UP);
        rightFrontLeg(HIP_MIN, THIGH_UP, SHIN_UP);
        rightMiddleLeg(HIP_MIN, THIGH_UP, SHIN_UP);
        rightRearLeg(HIP_MIN, THIGH_UP, SHIN_UP);
        DEVICE_DELAY_US(delay_ms * 1000);
        
        leftFrontLeg(HIP_MID, THIGH_DOWN, SHIN_DOWN);
        leftMiddleLeg(HIP_MID, THIGH_DOWN, SHIN_DOWN);
        leftRearLeg(HIP_MID, THIGH_DOWN, SHIN_DOWN);
        rightFrontLeg(HIP_MIN, THIGH_DOWN, SHIN_DOWN);
        rightMiddleLeg(HIP_MIN, THIGH_DOWN, SHIN_DOWN);
        rightRearLeg(HIP_MIN, THIGH_DOWN, SHIN_DOWN);
        DEVICE_DELAY_US(delay_ms * 500);
        
        allLegsStand();
        DEVICE_DELAY_US(DELAY_SHORT);
    }
}

void turnRightBackward(int steps, int delay_ms) {
    for(int i = 0; i < steps; i++) {
        leftFrontLeg(HIP_MIN, THIGH_UP, SHIN_UP);
        leftMiddleLeg(HIP_MIN, THIGH_UP, SHIN_UP);
        leftRearLeg(HIP_MIN, THIGH_UP, SHIN_UP);
        rightFrontLeg(HIP_MID, THIGH_UP, SHIN_UP);
        rightMiddleLeg(HIP_MID, THIGH_UP, SHIN_UP);
        rightRearLeg(HIP_MID, THIGH_UP, SHIN_UP);
        DEVICE_DELAY_US(delay_ms * 1000);
        
        leftFrontLeg(HIP_MIN, THIGH_DOWN, SHIN_DOWN);
        leftMiddleLeg(HIP_MIN, THIGH_DOWN, SHIN_DOWN);
        leftRearLeg(HIP_MIN, THIGH_DOWN, SHIN_DOWN);
        rightFrontLeg(HIP_MID, THIGH_DOWN, SHIN_DOWN);
        rightMiddleLeg(HIP_MID, THIGH_DOWN, SHIN_DOWN);
        rightRearLeg(HIP_MID, THIGH_DOWN, SHIN_DOWN);
        DEVICE_DELAY_US(delay_ms * 500);
        
        allLegsStand();
        DEVICE_DELAY_US(DELAY_SHORT);
    }
}

// ==================== 单腿控制 ====================

void liftLeg(int leg_id, int duration_ms) {
    switch(leg_id) {
        case 0: leftFrontLeg(HIP_MID, THIGH_UP, SHIN_UP); break;
        case 1: leftMiddleLeg(HIP_MID, THIGH_UP, SHIN_UP); break;
        case 2: leftRearLeg(HIP_MID, THIGH_UP, SHIN_UP); break;
        case 3: rightFrontLeg(HIP_MID, THIGH_UP, SHIN_UP); break;
        case 4: rightMiddleLeg(HIP_MID, THIGH_UP, SHIN_UP); break;
        case 5: rightRearLeg(HIP_MID, THIGH_UP, SHIN_UP); break;
    }
    DEVICE_DELAY_US(duration_ms * 1000);
    allLegsStand();
}

void stepForward(int leg_id, int duration_ms) {
    int t = duration_ms / 3;
    
    switch(leg_id) {
        case 0:
            leftFrontLeg(HIP_MID, THIGH_UP, SHIN_UP);
            DEVICE_DELAY_US(t * 1000);
            leftFrontLeg(HIP_MAX, THIGH_UP, SHIN_UP);
            DEVICE_DELAY_US(t * 1000);
            leftFrontLeg(HIP_MAX, THIGH_DOWN, SHIN_DOWN);
            break;
        case 1:
            leftMiddleLeg(HIP_MID, THIGH_UP, SHIN_UP);
            DEVICE_DELAY_US(t * 1000);
            leftMiddleLeg(HIP_MAX, THIGH_UP, SHIN_UP);
            DEVICE_DELAY_US(t * 1000);
            leftMiddleLeg(HIP_MAX, THIGH_DOWN, SHIN_DOWN);
            break;
        case 2:
            leftRearLeg(HIP_MID, THIGH_UP, SHIN_UP);
            DEVICE_DELAY_US(t * 1000);
            leftRearLeg(HIP_MAX, THIGH_UP, SHIN_UP);
            DEVICE_DELAY_US(t * 1000);
            leftRearLeg(HIP_MAX, THIGH_DOWN, SHIN_DOWN);
            break;
        case 3:
            rightFrontLeg(HIP_MID, THIGH_UP, SHIN_UP);
            DEVICE_DELAY_US(t * 1000);
            rightFrontLeg(HIP_MAX, THIGH_UP, SHIN_UP);
            DEVICE_DELAY_US(t * 1000);
            rightFrontLeg(HIP_MAX, THIGH_DOWN, SHIN_DOWN);
            break;
        case 4:
            rightMiddleLeg(HIP_MID, THIGH_UP, SHIN_UP);
            DEVICE_DELAY_US(t * 1000);
            rightMiddleLeg(HIP_MAX, THIGH_UP, SHIN_UP);
            DEVICE_DELAY_US(t * 1000);
            rightMiddleLeg(HIP_MAX, THIGH_DOWN, SHIN_DOWN);
            break;
        case 5:
            rightRearLeg(HIP_MID, THIGH_UP, SHIN_UP);
            DEVICE_DELAY_US(t * 1000);
            rightRearLeg(HIP_MAX, THIGH_UP, SHIN_UP);
            DEVICE_DELAY_US(t * 1000);
            rightRearLeg(HIP_MAX, THIGH_DOWN, SHIN_DOWN);
            break;
    }
    DEVICE_DELAY_US(t * 1000);
    allLegsStand();
}

void stepBackward(int leg_id, int duration_ms) {
    int t = duration_ms / 3;
    
    switch(leg_id) {
        case 0:
            leftFrontLeg(HIP_MID, THIGH_UP, SHIN_UP);
            DEVICE_DELAY_US(t * 1000);
            leftFrontLeg(HIP_MIN, THIGH_UP, SHIN_UP);
            DEVICE_DELAY_US(t * 1000);
            leftFrontLeg(HIP_MIN, THIGH_DOWN, SHIN_DOWN);
            break;
        case 1:
            leftMiddleLeg(HIP_MID, THIGH_UP, SHIN_UP);
            DEVICE_DELAY_US(t * 1000);
            leftMiddleLeg(HIP_MIN, THIGH_UP, SHIN_UP);
            DEVICE_DELAY_US(t * 1000);
            leftMiddleLeg(HIP_MIN, THIGH_DOWN, SHIN_DOWN);
            break;
        case 2:
            leftRearLeg(HIP_MID, THIGH_UP, SHIN_UP);
            DEVICE_DELAY_US(t * 1000);
            leftRearLeg(HIP_MIN, THIGH_UP, SHIN_UP);
            DEVICE_DELAY_US(t * 1000);
            leftRearLeg(HIP_MIN, THIGH_DOWN, SHIN_DOWN);
            break;
        case 3:
            rightFrontLeg(HIP_MID, THIGH_UP, SHIN_UP);
            DEVICE_DELAY_US(t * 1000);
            rightFrontLeg(HIP_MIN, THIGH_UP, SHIN_UP);
            DEVICE_DELAY_US(t * 1000);
            rightFrontLeg(HIP_MIN, THIGH_DOWN, SHIN_DOWN);
            break;
        case 4:
            rightMiddleLeg(HIP_MID, THIGH_UP, SHIN_UP);
            DEVICE_DELAY_US(t * 1000);
            rightMiddleLeg(HIP_MIN, THIGH_UP, SHIN_UP);
            DEVICE_DELAY_US(t * 1000);
            rightMiddleLeg(HIP_MIN, THIGH_DOWN, SHIN_DOWN);
            break;
        case 5:
            rightRearLeg(HIP_MID, THIGH_UP, SHIN_UP);
            DEVICE_DELAY_US(t * 1000);
            rightRearLeg(HIP_MIN, THIGH_UP, SHIN_UP);
            DEVICE_DELAY_US(t * 1000);
            rightRearLeg(HIP_MIN, THIGH_DOWN, SHIN_DOWN);
            break;
    }
    DEVICE_DELAY_US(t * 1000);
    allLegsStand();
}

void stepLeft(int leg_id, int duration_ms) {
    // 左移通过髋关节实现
    int t = duration_ms / 2;
    
    switch(leg_id) {
        case 0:
            leftFrontLeg(HIP_MID, THIGH_UP, SHIN_UP);
            DEVICE_DELAY_US(t * 1000);
            leftFrontLeg(HIP_MIN, THIGH_UP, SHIN_UP);
            DEVICE_DELAY_US(t * 1000);
            leftFrontLeg(HIP_MIN, THIGH_DOWN, SHIN_DOWN);
            break;
        case 1:
            leftMiddleLeg(HIP_MID, THIGH_UP, SHIN_UP);
            DEVICE_DELAY_US(t * 1000);
            leftMiddleLeg(HIP_MIN, THIGH_UP, SHIN_UP);
            DEVICE_DELAY_US(t * 1000);
            leftMiddleLeg(HIP_MIN, THIGH_DOWN, SHIN_DOWN);
            break;
        case 2:
            leftRearLeg(HIP_MID, THIGH_UP, SHIN_UP);
            DEVICE_DELAY_US(t * 1000);
            leftRearLeg(HIP_MIN, THIGH_UP, SHIN_UP);
            DEVICE_DELAY_US(t * 1000);
            leftRearLeg(HIP_MIN, THIGH_DOWN, SHIN_DOWN);
            break;
        case 3:
            rightFrontLeg(HIP_MID, THIGH_UP, SHIN_UP);
            DEVICE_DELAY_US(t * 1000);
            rightFrontLeg(HIP_MAX, THIGH_UP, SHIN_UP);
            DEVICE_DELAY_US(t * 1000);
            rightFrontLeg(HIP_MAX, THIGH_DOWN, SHIN_DOWN);
            break;
        case 4:
            rightMiddleLeg(HIP_MID, THIGH

*/
