#include "init.h"
#include "yun.h"


#define SERVO_STEP      3
#define SERVO_STEP_DELAY 	800
#define STEP_DELAY_US       800U


#define LEG_HOLD_DELAY_US   100000U
#define LEG_FOOT_DELAY_US   100000U

void Posture1()
{
// ji_back(110, 170, 200, 50, 90, 30);  /* 已注释：yun2(3) 不再提供 ji_back，且 main(1).c 下 yun.c 为死代码 */
     leftFrontLeg(t1, r1, e1);
     rightFrontLeg(t2, r2, e2);
     leftMiddleLeg(t3, r3, e3);
     rightMiddleLeg(t4, r4, e4);
     leftRearLeg(t5, r5, e5);
		 rightRearLeg(t6, r6, e6);
//	

}


void Posture2()
{

     leftFrontLeg(t1, r1, e1);
     rightFrontLeg(t2, r2, e2);
     leftMiddleLeg(t3, r3, e3);
     rightMiddleLeg(t4, r4, e4);
     leftRearLeg(t5, r5, e5);
		 rightRearLeg(t6, r6, e6);
}




void ServoSlowMove(uint8_t isSet1, uint8_t id, int target)
{
    int curr = getServoAngle(isSet1, id);
    if (curr == target) return;

    if (curr < target)
    {
        while (curr < target)
        {
            curr += SERVO_STEP;
            if (isSet1 == 0)
                setAngle(id, curr);
            else
                setAngle1(id, curr);
            DEVICE_DELAY_US(SERVO_STEP_DELAY);
        }
    }
    else
    {
        while (curr > target)
        {
            curr -= SERVO_STEP;
            if (isSet1 == 0)
                setAngle(id, curr);
            else
                setAngle1(id, curr);
            DEVICE_DELAY_US(SERVO_STEP_DELAY);
        }
    }

}

// 快速移动函数
void ServoFastMove(uint8_t isSet1, uint8_t id, int target)
{
    int curr = getServoAngle(isSet1, id);
    if (curr == target) return;

    // 快速参数：大步长、短延时
    const int FAST_STEP = 5;
    const uint32_t FAST_DELAY = 100;

    if (curr < target)
    {
        while (curr < target)
        {
            curr += FAST_STEP;
            if (curr > target) curr = target; // 防止超调
            if (isSet1 == 0)
                setAngle(id, curr);
            else
                setAngle1(id, curr);
            DEVICE_DELAY_US(FAST_DELAY);
        }
    }
    else
    {
        while (curr > target)
        {
            curr -= FAST_STEP;
            if (curr < target) curr = target; // 防止超调
            if (isSet1 == 0)
                setAngle(id, curr);
            else
                setAngle1(id, curr);
            DEVICE_DELAY_US(FAST_DELAY);
        }
    }
}

//基础身位
void reset()
{

    leftFrontLeg(t1, rr1, ee1);
    rightFrontLeg(t2, rr2, ee2);
    leftMiddleLeg(t3, rr3, ee3);
    rightMiddleLeg(t4, rr4, ee4);
    leftRearLeg(t5, rr5, ee5);
    rightRearLeg(t6, rr6, ee6);
    
}

//窄身位
void reset1()
{
//			ji_move(15, 30, 150, 150, 90, 180);
     leftFrontLeg(t1, r1_collapse, e1_collapse);
     rightFrontLeg(t2, r2_collapse, e2_collapse);
     leftMiddleLeg(t3, r3_collapse, e3_collapse);
     rightMiddleLeg(t4, r4_collapse, e4_collapse);
     leftRearLeg(t5, r5_collapse, e5_collapse);
		 rightRearLeg(t6, r6_collapse, e6_collapse);
}

// ==================== 基础腿控制 ====================
//左前腿
void leftFrontLeg(int hip, int thigh, int shin) {
    setAngle(2, shin);
    DEVICE_DELAY_US(500);  
    setAngle(1, thigh);
    DEVICE_DELAY_US(80000);  // 等待摆动完成
    setAngle(0, hip);
    DEVICE_DELAY_US(500);  
}
//左中腿
void leftMiddleLeg(int hip, int thigh, int shin) {
    setAngle(5, shin);
        DEVICE_DELAY_US(500);  
    setAngle(4, thigh);
    DEVICE_DELAY_US(80000);  // 等待摆动完成
    setAngle(3, hip);
        DEVICE_DELAY_US(500);  
}
//左后腿
void leftRearLeg(int hip, int thigh, int shin) {
    setAngle(8, shin);
        DEVICE_DELAY_US(500);  
    setAngle(7, thigh);
    DEVICE_DELAY_US(80000);  // 等待摆动完成
    setAngle(6, hip);
        DEVICE_DELAY_US(500);  
}
//右前腿
void rightFrontLeg(int hip, int thigh, int shin) {
    setAngle1(2, shin);
        DEVICE_DELAY_US(500);  
    setAngle1(1, thigh);
    DEVICE_DELAY_US(80000);  // 等待摆动完成
    setAngle1(0, 270-hip);
        DEVICE_DELAY_US(500);  
}
//右中腿
void rightMiddleLeg(int hip, int thigh, int shin) {
    setAngle1(5, shin);
        DEVICE_DELAY_US(500);  
    setAngle1(4, thigh);
    DEVICE_DELAY_US(80000);  // 等待摆动完成
    setAngle1(3, 270-hip);
        DEVICE_DELAY_US(500);  
}
//右后腿
void rightRearLeg(int hip, int thigh, int shin) {
    setAngle1(8, shin);
        DEVICE_DELAY_US(500);  
    setAngle1(7, thigh);
    DEVICE_DELAY_US(80000);  // 等待摆动完成
    setAngle1(6, 270-hip);
        DEVICE_DELAY_US(500);  
}

//三条腿控制

void four(int a,int b,int c)
{

    // // 替换完成 - 严格对应原角度数值
    // setAngle(2, 162+c);
    // DEVICE_DELAY_US(500);  
    // setAngle(1, 93+b);
    // DEVICE_DELAY_US(500);     
    // setAngle(8, 160+c);
    // DEVICE_DELAY_US(500);  
    // setAngle(7, 93+b);
    // DEVICE_DELAY_US(500);
    // setAngle1(5, 165+c);
    // DEVICE_DELAY_US(500);  
    // setAngle1(4, 98+b);

    // DEVICE_DELAY_US(500000);  // 等待摆动完成
    // setAngle1(3, 132+a);  
    // setAngle(6, 134-a);
    // DEVICE_DELAY_US(500); 
    // setAngle(0, 124-a);
    // DEVICE_DELAY_US(50000);  

    // setAngle(2, 162);
    // DEVICE_DELAY_US(500);  
    // setAngle(1, 93);
    // DEVICE_DELAY_US(500);     
    // setAngle(8, 160);
    // DEVICE_DELAY_US(500);  
    // setAngle(7, 93);
    // DEVICE_DELAY_US(500);
    // setAngle1(5, 165);
    // DEVICE_DELAY_US(500);  
    // setAngle1(4, 98);

    // DEVICE_DELAY_US(500000);  // 等待摆动完成
    // setAngle1(3, 132);  
    // setAngle(6, 134);
    // DEVICE_DELAY_US(500); 
    // setAngle(0, 124);
    // DEVICE_DELAY_US(50000);  

    // setAngle1(2, 160+c);
    // DEVICE_DELAY_US(500);  
    // setAngle1(1, 95+b);
    // DEVICE_DELAY_US(500); 
    // setAngle1(8, 158+c);
    // DEVICE_DELAY_US(500);  
    // setAngle1(7, 98+b);
    // DEVICE_DELAY_US(500); 
    // setAngle(5, 155+c);
    // DEVICE_DELAY_US(500);  
    // setAngle(4, 93+b);

    // DEVICE_DELAY_US(500000);  // 等待摆动完成
    // setAngle(3, 133-a);
    // DEVICE_DELAY_US(500);  
    // setAngle1(6, 134+a);
    // DEVICE_DELAY_US(500);  
    // setAngle1(0, 130+a);
    // DEVICE_DELAY_US(50000);

    // setAngle1(2, 160);
    // DEVICE_DELAY_US(500);  
    // setAngle1(1, 95);
    // DEVICE_DELAY_US(500); 
    // setAngle1(8, 158);
    // DEVICE_DELAY_US(500);  
    // setAngle1(7, 98);
    // DEVICE_DELAY_US(500); 
    // setAngle(5, 155);
    // DEVICE_DELAY_US(500);  
    // setAngle(4, 93);

    // DEVICE_DELAY_US(500000);  // 等待摆动完成
    // setAngle(3, 133);
    // DEVICE_DELAY_US(500);  
    // setAngle1(6, 134);
    // DEVICE_DELAY_US(500);  
    // setAngle1(0, 130);
    // DEVICE_DELAY_US(500);

    setAngle(7, 93+b);
    DEVICE_DELAY_US(500);  
    setAngle(8, 160+c);
    DEVICE_DELAY_US(500);  
    setAngle(6, 134-a);
    DEVICE_DELAY_US(500000);  


    setAngle1(7, 98+b);
    DEVICE_DELAY_US(500); 
    setAngle1(8, 158+c);
    DEVICE_DELAY_US(5000);  // 等待摆动完成
    setAngle1(6, 134+a);
    DEVICE_DELAY_US(50000); 
        

    setAngle(3, 133+20);
    DEVICE_DELAY_US(500000);  
    setAngle1(3, 132-20);
    DEVICE_DELAY_US(500000);  


    setAngle(0, 133+20);
    DEVICE_DELAY_US(500000);  
    setAngle1(0, 132-20);
    DEVICE_DELAY_US(500000);  


      setAngle(7, 93);
    DEVICE_DELAY_US(500);  
    setAngle(8, 160);
    DEVICE_DELAY_US(50000); 
    setAngle1(7, 98);
    DEVICE_DELAY_US(500); 
    setAngle1(8, 158);
    DEVICE_DELAY_US(500000);  // 等待摆动完成

    setAngle(6, 134);
    DEVICE_DELAY_US(50000); 
    
    setAngle1(6, 134);
    DEVICE_DELAY_US(50000);  

    setAngle(4, 98);
    DEVICE_DELAY_US(500);  
    setAngle(5, 155);



    setAngle1(4, 93);
    DEVICE_DELAY_US(500); 
    setAngle1(5, 165);
    DEVICE_DELAY_US(500000);  // 等待摆动完成
    setAngle(3, 133);
    DEVICE_DELAY_US(5000);  
    setAngle1(3, 132);
    DEVICE_DELAY_US(5000);  
    
    setAngle(1, 93+b);
    DEVICE_DELAY_US(500);  
    setAngle(2, 162+c);
    DEVICE_DELAY_US(500);  
    setAngle(0, 124-a);
    DEVICE_DELAY_US(50000);  

    setAngle(1, 93);
    DEVICE_DELAY_US(500);  
    setAngle1(2, 160);
    DEVICE_DELAY_US(500000);  // 等待摆动完成
    setAngle(0, 124);
    DEVICE_DELAY_US(500000);  
}
void fou1(int a,int b,int c)
{

   
    setAngle(7, 93+b);
    DEVICE_DELAY_US(500);  
    setAngle(8, 160+c);
    DEVICE_DELAY_US(500);  
    setAngle(6, 134-a);
    DEVICE_DELAY_US(500000);  

    




    setAngle1(7, 98+b);
    DEVICE_DELAY_US(500); 
    setAngle1(8, 158+c);
    DEVICE_DELAY_US(5000);  // 等待摆动完成
    setAngle1(6, 134+a);
    DEVICE_DELAY_US(50000); 


    setAngle(7, 93);
    DEVICE_DELAY_US(500);  
    setAngle(8, 160);
    DEVICE_DELAY_US(50000); 
    setAngle1(7, 98);
    DEVICE_DELAY_US(500); 
    setAngle1(8, 158);
    DEVICE_DELAY_US(500000);  // 等待摆动完成

    setAngle(6, 134);
    DEVICE_DELAY_US(50000); 
    
    setAngle1(6, 134);
    DEVICE_DELAY_US(50000);  

    // setAngle1(7, 98+b);
    // DEVICE_DELAY_US(500); 
    // setAngle1(8, 158+c);
    // DEVICE_DELAY_US(500000);  // 等待摆动完成
    // setAngle1(6, 134+a);
    // DEVICE_DELAY_US(500000); 



    // setAngle1(7, 98);
    // DEVICE_DELAY_US(500); 
    // setAngle1(8, 158);
    // DEVICE_DELAY_US(500000);  // 等待摆动完成
    // setAngle1(6, 134);
    // DEVICE_DELAY_US(500000);  
    
    // setAngle(7, 93+b);
    // DEVICE_DELAY_US(500);  
    // setAngle(8, 160+c);
    // DEVICE_DELAY_US(500);  
    // setAngle(6, 134-a);
    // DEVICE_DELAY_US(500000);  

    

    // setAngle(7, 93);
    // DEVICE_DELAY_US(500);  
    // setAngle(8, 160);
    // DEVICE_DELAY_US(500000);  
    // setAngle(6, 134);
    // DEVICE_DELAY_US(500000); 

}
void fou2(int a,int b,int c)
{
    setAngle(4, 98+b);
    DEVICE_DELAY_US(500);  
    setAngle(5, 155+c);
    DEVICE_DELAY_US(50000);  // 等待摆动完成
    setAngle(3, 133-a);
    DEVICE_DELAY_US(500000);  
    
    setAngle1(4, 93+b);
    DEVICE_DELAY_US(500); 
    setAngle1(5, 165+c);
    DEVICE_DELAY_US(50000);  // 等待摆动完成
    setAngle1(3, 132+a);
    DEVICE_DELAY_US(500000);  
   
    setAngle(4, 98);
    DEVICE_DELAY_US(500);  
    setAngle(5, 155);



    setAngle1(4, 93);
    DEVICE_DELAY_US(500); 
    setAngle1(5, 165);
    DEVICE_DELAY_US(500000);  // 等待摆动完成
    setAngle(3, 133);
    DEVICE_DELAY_US(5000);  
    setAngle1(3, 132);
    DEVICE_DELAY_US(5000);  

    //     setAngle1(4, 93+b);
    // DEVICE_DELAY_US(500); 
    // setAngle1(5, 165+c);
    // DEVICE_DELAY_US(50000);  // 等待摆动完成
    // setAngle1(3, 132+a);
    // DEVICE_DELAY_US(500000);  
   
    // setAngle1(4, 93);
    // DEVICE_DELAY_US(500); 
    // setAngle1(5, 165);
    // DEVICE_DELAY_US(500000);  // 等待摆动完成
    // setAngle1(3, 132);
    // DEVICE_DELAY_US(500000);  

    //   setAngle(4, 98+b);
    // DEVICE_DELAY_US(500);  
    // setAngle(5, 155+c);
    // DEVICE_DELAY_US(50000);  // 等待摆动完成
    // setAngle(3, 133-a);
    // DEVICE_DELAY_US(500000);  

    // setAngle(4, 98);
    // DEVICE_DELAY_US(500);  
    // setAngle(5, 155);
    // DEVICE_DELAY_US(500000);  // 等待摆动完成 
    // setAngle(3, 133);
    // DEVICE_DELAY_US(500000);  



    

    
}


void fou3(int a,int b,int c)
{



    setAngle1(1, 95+b);
    DEVICE_DELAY_US(500); 
    setAngle1(2, 160+c);
    DEVICE_DELAY_US(50000);  // 等待摆动完成
    setAngle1(0, 130+a);
    DEVICE_DELAY_US(500000);  
    
    setAngle1(1, 95);
    DEVICE_DELAY_US(500); 
    setAngle1(2, 160);
    DEVICE_DELAY_US(500000);  // 等待摆动完成
    setAngle1(0, 130);
    DEVICE_DELAY_US(500000);  

    setAngle(1, 93+b);
    DEVICE_DELAY_US(500);  
    setAngle(2, 162+c);
    DEVICE_DELAY_US(500);  
    setAngle(0, 124-a);
    DEVICE_DELAY_US(50000);  

    setAngle(1, 93);
    DEVICE_DELAY_US(500);  
    setAngle1(2, 160);
    DEVICE_DELAY_US(500000);  // 等待摆动完成
    setAngle(0, 124);
    DEVICE_DELAY_US(500000);  

    // setAngle(1, 93+b);
    // DEVICE_DELAY_US(500);  
    // setAngle(2, 162+c);
    // DEVICE_DELAY_US(500);  
    // setAngle(0, 124-a);
    // DEVICE_DELAY_US(500000);  

    // setAngle(1, 93);
    // DEVICE_DELAY_US(500);  
    // setAngle1(2, 160);
    // DEVICE_DELAY_US(500000);  // 等待摆动完成
    // setAngle(0, 124);
    // DEVICE_DELAY_US(500000);  


    // setAngle1(1, 95+b);
    // DEVICE_DELAY_US(500); 
    // setAngle1(2, 160+c);
    // DEVICE_DELAY_US(50000);  // 等待摆动完成
    // setAngle1(0, 130+a);
    // DEVICE_DELAY_US(500000);  
    
    // setAngle1(1, 95);
    // DEVICE_DELAY_US(500); 
    // setAngle1(2, 160);
    // DEVICE_DELAY_US(500000);  // 等待摆动完成
    // setAngle1(0, 130);
    // DEVICE_DELAY_US(500000);  
    
}

void zuot(int a,int b,int c)
{
        leftFrontLeg(a, b, c);
        rightMiddleLeg(270-a, b, c);
        leftRearLeg(a, b, c);

    
}
void yout(int a,int b,int c)
{
       rightFrontLeg(a, b, c);
        leftMiddleLeg(270-a, b, c);
        rightRearLeg(a, b, c);

    
}



// ==================== 初始化 ====================

void initHexapod(void) {
    allLegsStand();
    DEVICE_DELAY_US(DELAY_VERY_LONG);
}

void allLegsStand(void) {
        Posture1();
}

void allLegsMiddle(void) {
    leftFrontLeg(t1+15, r1+10, e1+20);
    rightMiddleLeg(t4+15, r3+10, e3+20);
    leftRearLeg(t5+15, r5+10, e5+20);
    
    // rightFrontLeg(t2,  r2, e2);
    // leftMiddleLeg(t3,  r4, e4);
    // rightRearLeg(t6,  r6, e6);
    
    DEVICE_DELAY_US(100000);

    reset();

    rightFrontLeg(t2+15,  r2+10, e2+20);
    leftMiddleLeg(t3+15,  r4+10, e4+20);
    rightRearLeg(t6+15,  r6+10, e6+20);

    // leftFrontLeg(t1, r1, e1);
    // rightMiddleLeg(t4, r3, e3);
    // leftRearLeg(t5,  r5, e5);

    reset();

    DEVICE_DELAY_US(100000);

    rightFrontLeg(t2+15,  r2+10, e2+20);
    leftMiddleLeg(t3+15,  r4+10, e4+20);
    rightRearLeg(t6+15,  r6+10, e6+20);

    // leftFrontLeg(t1, r1, e1);
    // rightMiddleLeg(t4, r3, e3);
    // leftRearLeg(t5,  r5, e5);
    
    reset();

    DEVICE_DELAY_US(100000);

    leftFrontLeg(t1+15, r1+10, e1+20);
    rightMiddleLeg(t4+15, r3+10, e3+20);
    leftRearLeg(t5+15, r5+10, e5+20);
    
    // rightFrontLeg(t2,  r2, e2);
    // leftMiddleLeg(t3,  r4, e4);
    // rightRearLeg(t6,  r6, e6);
    
    reset();
    DEVICE_DELAY_US(400000);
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
//自旋
void set_rotate()
{

    leftFrontLeg(t1, rrr1, eee1);
    rightMiddleLeg(t4, rrr4, eee4);
    leftRearLeg(t5, rrr5, eee5);
    rightFrontLeg(t2,  rrr2, eee2);
    leftMiddleLeg(t3,  rrr3, eee3);
    rightRearLeg(t6,  rrr6, eee6);
    
    DEVICE_DELAY_US(100000);

    leftFrontLeg(t1+30, rrr1+20, eee1);
    rightMiddleLeg(t4+40, rrr4+20, eee4);
    leftRearLeg(t5+30, rrr5+20, eee5);
    
    DEVICE_DELAY_US(100000);
    
    leftFrontLeg(t1, rrr1, eee1);
    rightMiddleLeg(t4, rrr4, eee4);
    leftRearLeg(t5, rrr5, eee5);
    rightFrontLeg(t2,  rrr2, eee2);
    leftMiddleLeg(t3,  rrr3, eee3);
    rightRearLeg(t6,  rrr6, eee6);

    DEVICE_DELAY_US(100000);    
    rightFrontLeg(t2-30,  rrr2+20, eee2);
    leftMiddleLeg(t3+40,  rrr3+20, eee3);
    rightRearLeg(t6-30,  rrr6+20, eee6);
    DEVICE_DELAY_US(100000);
    
    leftFrontLeg(t1, rrr1, eee1);
    rightMiddleLeg(t4, rrr4, eee4);
    leftRearLeg(t5, rrr5, eee5);
    rightFrontLeg(t2,  rrr2, eee2);
    leftMiddleLeg(t3,  rrr3, eee3);
    rightRearLeg(t6,  rrr6, eee6);
    
}

void set_rotat()
{

    leftFrontLeg(t1, rrr1, eee1);
    rightMiddleLeg(t4, rrr4, eee4);
    leftRearLeg(t5, rrr5, eee5);
    rightFrontLeg(t2,  rrr2, eee2);
    leftMiddleLeg(t3,  rrr3, eee3);
    rightRearLeg(t6,  rrr6, eee6);
    
    DEVICE_DELAY_US(100000);

    leftFrontLeg(t1-30, rrr1+20, eee1);
    rightMiddleLeg(t4-40, rrr4+20, eee4);
    leftRearLeg(t5-30, rrr5+20, eee5);
    
    DEVICE_DELAY_US(100000);
    
    leftFrontLeg(t1, rrr1, eee1);
    rightMiddleLeg(t4, rrr4, eee4);
    leftRearLeg(t5, rrr5, eee5);
    rightFrontLeg(t2,  rrr2, eee2);
    leftMiddleLeg(t3,  rrr3, eee3);
    rightRearLeg(t6,  rrr6, eee6);

    DEVICE_DELAY_US(100000);    
    rightFrontLeg(t2+30,  rrr2+20, eee2);
    leftMiddleLeg(t3-40,  rrr3+20, eee3);
    rightRearLeg(t6+30,  rrr6+20, eee6);
    DEVICE_DELAY_US(100000);
    
    leftFrontLeg(t1, rrr1, eee1);
    rightMiddleLeg(t4, rrr4, eee4);
    leftRearLeg(t5, rrr5, eee5);
    rightFrontLeg(t2,  rrr2, eee2);
    leftMiddleLeg(t3,  rrr3, eee3);
    rightRearLeg(t6,  rrr6, eee6);
    
}
//横移
void set_rotat1()
{

    leftFrontLeg(ttt1, rrr1, eee1);
    rightMiddleLeg(ttt4, rrr4, eee4);
    leftRearLeg(ttt5, rrr5, eee5);
    rightFrontLeg(ttt2,  rrr2, eee2);
    leftMiddleLeg(ttt3,  rrr3, eee3);
    rightRearLeg(ttt6,  rrr6, eee6);
    
    DEVICE_DELAY_US(100000);

    leftFrontLeg(ttt1+30, rrr1+20, eee1);
    rightMiddleLeg(ttt4+40, rrr4+20, eee4);
    leftRearLeg(ttt5+30, rrr5+20, eee5);
    
    DEVICE_DELAY_US(100000);
    
    leftFrontLeg(ttt1, rrr1, eee1);
    rightMiddleLeg(ttt4, rrr4, eee4);
    leftRearLeg(ttt5, rrr5, eee5);
    rightFrontLeg(ttt2,  rrr2, eee2);
    leftMiddleLeg(ttt3,  rrr3, eee3);
    rightRearLeg(ttt6,  rrr6, eee6);

    DEVICE_DELAY_US(100000);    
    rightFrontLeg(ttt2-30,  rrr2+20, eee2);
    leftMiddleLeg(ttt3+40,  rrr3+20, eee3);
    rightRearLeg(ttt6-30,  rrr6+20, eee6);
    DEVICE_DELAY_US(100000);
    
    leftFrontLeg(ttt1, rrr1, eee1);
    rightMiddleLeg(ttt4, rrr4, eee4);
    leftRearLeg(ttt5, rrr5, eee5);
    rightFrontLeg(ttt2,  rrr2, eee2);
    leftMiddleLeg(ttt3,  rrr3, eee3);
    rightRearLeg(ttt6,  rrr6, eee6);
    
}

void zz(int a,int b,int c,float d)
{
    leftFrontLeg(t1, rr1-40, ee1+30);
    rightFrontLeg(t2, rr2-40, ee2+30);
    leftMiddleLeg(t3, rr3-40, ee3+30);
    rightMiddleLeg(t4, rr4-40, ee4+30);
    leftRearLeg(t5, rr5-40, ee5+30);
    rightRearLeg(t6, rr6-40, ee6+30);
    
    leftFrontLeg(t1+a, r1+b, e1+c);
    rightMiddleLeg(t4+a, r4+b, e4+c);
    leftRearLeg(t5+a, r5+b, e5+c);
    

    
    DEVICE_DELAY_US(100000);

    leftFrontLeg(t1, rr1-40, ee1+30);
    rightFrontLeg(t2, rr2-40, ee2+30);
    leftMiddleLeg(t3, rr3-40, ee3+30);
    rightMiddleLeg(t4, rr4-40, ee4+30);
    leftRearLeg(t5, rr5-40, ee5+30);
    rightRearLeg(t6, rr6-40, ee6+30);
    
    DEVICE_DELAY_US(100000);
    
    rightFrontLeg(t2+a,  r2+b, e2+c);
    leftMiddleLeg(t3+a,  r3+b, e3+c);
    rightRearLeg(t6+a,  r6+b, e6+c);
    DEVICE_DELAY_US(100000);


    
    leftFrontLeg(t1, rr1-40, ee1+30);
    rightFrontLeg(t2, rr2-40, ee2+30);
    leftMiddleLeg(t3, rr3-40, ee3+30);
    rightMiddleLeg(t4, rr4-40, ee4+30);
    leftRearLeg(t5, rr5-40, ee5+30);
    rightRearLeg(t6, rr6-40, ee6+30);
    
    DEVICE_DELAY_US(100000);

    
}

// ==================== 三角步态 ====================


// ==================== 三角步态 ====================

void tripodGaitForward(int steps, float delay_ms) {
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



void set_step_size(int a,int b,int c,float d) {
    leftFrontLeg(t1+a, r1+b, e1+c);
    rightMiddleLeg(t4+a, r4+b, e4+c);
    leftRearLeg(t5+a, r5+b, e5+c);
    

    
    DEVICE_DELAY_US(100000);

    reset();
    DEVICE_DELAY_US(100000);
    
    rightFrontLeg(t2+a,  r2+b, e2+c);
    leftMiddleLeg(t3+a,  r3+b, e3+c);
    rightRearLeg(t6+a,  r6+b, e6+c);
    DEVICE_DELAY_US(100000);


    reset();

    DEVICE_DELAY_US(100000);

    rightFrontLeg(t2+a,  r2+b, e2+c);
    leftMiddleLeg(t3+a,  r3+b, e3+c);
    rightRearLeg(t6+a,  r6+b, e6+c);
    DEVICE_DELAY_US(100000);

    
    reset();

    DEVICE_DELAY_US(100000);

    leftFrontLeg(t1+a, r1+b, e1+c);
    rightMiddleLeg(t4+a, r4+b, e4+c);
    leftRearLeg(t5+a, r5+b, e5+c);
    DEVICE_DELAY_US(100000);    

    
    reset();
    DEVICE_DELAY_US(400000);
}

//a=0 b=80 c=0 d=100
void set_step_h(int a,int b,int c,float d) {
    leftFrontLeg(t1+a, rr1-40+b, ee1+30+c);
    rightMiddleLeg(t4+a, rr3-40+b, ee3+30+c);
    leftRearLeg(t5+a, rr5-40+b, ee5+30+c);
    

    
    DEVICE_DELAY_US(100000);

    reset1();
    DEVICE_DELAY_US(100000);
    
    rightFrontLeg(t2+a,  rr2-40+b, ee2+30+c);
    leftMiddleLeg(t3+a,  rr4-40+b, ee4+30+c);
    rightRearLeg(t6+a,  rr6-40+b, ee6+30+c);
    DEVICE_DELAY_US(100000);


    reset1();

    // DEVICE_DELAY_US(100000);

    // rightFrontLeg(t2+a,  rr2+b, ee2+c);
    // leftMiddleLeg(t3+a,  rr4+b, ee4+c);
    // rightRearLeg(t6+a,  rr6+b, ee6+c);
    // DEVICE_DELAY_US(100000);

    
    // reset1();

    // DEVICE_DELAY_US(100000);

    // leftFrontLeg(t1+a, rr1+b, ee1+c);
    // rightMiddleLeg(t4+a, rr3+b, ee3+c);
    // leftRearLeg(t5+a, rr5+b, ee5+c);
    // DEVICE_DELAY_US(100000);    

    // reset1();
    DEVICE_DELAY_US(400000);
}

// ==================== 波浪步态 ====================

void waveGaitForward(int steps, int delay_ms) {
    int s;
    for(s = 0; s < steps; s++) {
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
        DEVICE_DELAY_US(delay_ms * 200.0f);
        
        allLegsStand();
        DEVICE_DELAY_US(delay_ms * 500);
    }
}

void waveGaitBackward(int steps, int delay_ms) {
    int s;
    for(s = 0; s < steps; s++) {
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
    int s;
    for(s = 0; s < steps; s++) {
        // 简化实现：使用三角步态左移
        tripodGaitLeft(1, delay_ms);
    }
}

void waveGaitRight(int steps, int delay_ms) {
    int s;
    for(s = 0; s < steps; s++) {
        tripodGaitRight(1, delay_ms);
    }
}

// ==================== 转弯控制 ====================

void turnLeftInPlace(int steps, int delay_ms) {
    int i;
    for(i = 0; i < steps; i++) {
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
    int i;
    for(i = 0; i < steps; i++) {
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
    int i;
    for(i = 0; i < steps; i++) {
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
    int i;
    for(i = 0; i < steps; i++) {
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
    int i;
    for(i = 0; i < steps; i++) {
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
    int i;
    for(i = 0; i < steps; i++) {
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

void stepRight(int leg_id, int duration_ms) {
    int t = duration_ms / 2;
    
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

void waveLeg(int leg_id, int times) {
    int i;
    for(i = 0; i < times; i++) {
        stepForward(leg_id, 500);
        stepBackward(leg_id, 500);
    }
}

// ==================== 特殊动作 ====================

void nodHead(int times) {
    int i;
    for(i = 0; i < times; i++) {
        leftFrontLeg(HIP_MID, THIGH_UP, SHIN_UP);
        rightFrontLeg(HIP_MID, THIGH_UP, SHIN_UP);
        DEVICE_DELAY_US(DELAY_LONG);
        
        leftFrontLeg(HIP_MID, THIGH_DOWN, SHIN_DOWN);
        rightFrontLeg(HIP_MID, THIGH_DOWN, SHIN_DOWN);
        DEVICE_DELAY_US(DELAY_LONG);
    }
    allLegsStand();
}

void shakeHead(int times) {
    int i;
    for(i = 0; i < times; i++) {
        leftFrontLeg(HIP_MAX, THIGH_MID, SHIN_MID);
        rightFrontLeg(HIP_MIN, THIGH_MID, SHIN_MID);
        DEVICE_DELAY_US(DELAY_MEDIUM);
        
        leftFrontLeg(HIP_MIN, THIGH_MID, SHIN_MID);
        rightFrontLeg(HIP_MAX, THIGH_MID, SHIN_MID);
        DEVICE_DELAY_US(DELAY_MEDIUM);
    }
    allLegsStand();
}

void raiseBody(void) {
    bodyUp();
}

void squatDown(void) {
    bodyDown();
}

void pushUp(int times) {
    int i;
    for(i = 0; i < times; i++) {
        bodyDown();
        DEVICE_DELAY_US(DELAY_LONG);
        bodyUp();
        DEVICE_DELAY_US(DELAY_LONG);
    }
}

void dance(int steps) {
    int i;
    for(i = 0; i < steps; i++) {
        turnLeftInPlace(1, 300);
        turnRightInPlace(1, 300);
        nodHead(1);
        shakeHead(1);
        bodyLeanLeft();
        DEVICE_DELAY_US(DELAY_LONG);
        bodyLeanRight();
        DEVICE_DELAY_US(DELAY_LONG);
    }
    allLegsStand();
}

// ==================== 步态组合 ====================

void walkForward(int steps, int speed) {
    if(speed > 200) {
        tripodGaitForward(steps, speed);
    } else {
        waveGaitForward(steps, speed);
    }
}

void walkBackward(int steps, int speed) {
    if(speed > 200) {
        tripodGaitBackward(steps, speed);
    } else {
        waveGaitBackward(steps, speed);
    }
}

void walkLeft(int steps, int speed) {
    tripodGaitLeft(steps, speed);
}

void walkRight(int steps, int speed) {
    tripodGaitRight(steps, speed);
}

void rotateLeft(int steps, int speed) {
    turnLeftInPlace(steps, speed);
}

void rotateRight(int steps, int speed) {
    turnRightInPlace(steps, speed);
}

// ==================== 调试函数 ====================

void testAllJoints(void) {
    int leg;
    for(leg = 0; leg < 6; leg++) {
        testLeg(leg);
    }
}

void testLeg(int leg_id) {
    int angle;
    
    // 测试髋关节
    for(angle = HIP_MIN; angle <= HIP_MAX; angle += 10) {
        switch(leg_id) {
            case 0: setAngle(0, angle); break;
            case 1: setAngle(3, angle); break;
            case 2: setAngle(6, angle); break;
            case 3: setAngle1(0, angle); break;
            case 4: setAngle1(3, angle); break;
            case 5: setAngle1(6, angle); break;
        }
        DEVICE_DELAY_US(DELAY_SHORT);
    }
    DEVICE_DELAY_US(DELAY_LONG);
    
    // 测试大腿
    for(angle = THIGH_UP; angle <= THIGH_DOWN; angle += 10) {
        switch(leg_id) {
            case 0: setAngle(1, angle); break;
            case 1: setAngle(4, angle); break;
            case 2: setAngle(7, angle); break;
            case 3: setAngle1(1, angle); break;
            case 4: setAngle1(4, angle); break;
            case 5: setAngle1(7, angle); break;
        }
        DEVICE_DELAY_US(DELAY_SHORT);
    }
    DEVICE_DELAY_US(DELAY_LONG);
    
    // 测试小腿
    for(angle = SHIN_UP; angle <= SHIN_DOWN; angle += 10) {
        switch(leg_id) {
            case 0: setAngle(2, angle); break;
            case 1: setAngle(5, angle); break;
            case 2: setAngle(8, angle); break;
            case 3: setAngle1(2, angle); break;
            case 4: setAngle1(5, angle); break;
            case 5: setAngle1(8, angle); break;
        }
        DEVICE_DELAY_US(DELAY_SHORT);
    }
    
    allLegsStand();
}

void calibrateLegs(void) {
    int leg;
    
    allLegsStand();
    DEVICE_DELAY_US(DELAY_VERY_LONG);
    
    for(leg = 0; leg < 6; leg++) {
        liftLeg(leg, 500);
        DEVICE_DELAY_US(DELAY_LONG);
    }
}


/*

#include "hexapod.h"

void main() {
    // ==================== 初始化 ====================
    initHexapod();              // 初始化所有腿，回到站立姿态
    DEVICE_DELAY_US(2000000);    // 等待2秒
    
    // ==================== 基本姿态演示 ====================
    // 身体升高
    bodyUp();
    DEVICE_DELAY_US(2000000);
    
    // 身体降低
    bodyDown();
    DEVICE_DELAY_US(2000000);
    
    // 身体前倾
    bodyLeanForward();
    DEVICE_DELAY_US(2000000);
    
    // 身体后倾
    bodyLeanBackward();
    DEVICE_DELAY_US(2000000);
    
    // 身体左倾
    bodyLeanLeft();
    DEVICE_DELAY_US(2000000);
    
    // 身体右倾
    bodyLeanRight();
    DEVICE_DELAY_US(2000000);
    
    // 回到站立姿态
    allLegsStand();
    DEVICE_DELAY_US(2000000);
    
    // ==================== 行走演示 ====================
    // 三角步态前进（快速）
    // 参数：步数，每步延时(ms)
    tripodGaitForward(5, 300);   // 前进5步，每步300ms
    DEVICE_DELAY_US(3000000);
    
    // 三角步态后退
    tripodGaitBackward(3, 300);
    DEVICE_DELAY_US(3000000);
    
    // 三角步态左移
    tripodGaitLeft(3, 400);
    DEVICE_DELAY_US(3000000);
    
    // 三角步态右移
    tripodGaitRight(3, 400);
    DEVICE_DELAY_US(3000000);
    
    // ==================== 波浪步态（慢速） ====================
    waveGaitForward(2, 600);     // 波浪步态前进2步
    DEVICE_DELAY_US(3000000);
    
    waveGaitBackward(2, 600);
    DEVICE_DELAY_US(3000000);
    
    // ==================== 转弯 ====================
    // 原地左转
    turnLeftInPlace(3, 500);     // 左转3步
    DEVICE_DELAY_US(2000000);
    
    // 原地右转
    turnRightInPlace(3, 500);
    DEVICE_DELAY_US(2000000);
    
    // 左转前进
    turnLeftForward(3, 400);
    DEVICE_DELAY_US(2000000);
    
    // 右转前进
    turnRightForward(3, 400);
    DEVICE_DELAY_US(2000000);
    
    // ==================== 单腿控制 ====================
    // 抬起指定腿
    liftLeg(0, 1000);            // 抬起左前腿1秒
    DEVICE_DELAY_US(1000000);
    
    liftLeg(3, 1000);            // 抬起右前腿1秒
    DEVICE_DELAY_US(1000000);
    
    // 单腿向前跨步
    stepForward(0, 1000);        // 左前腿向前跨步
    DEVICE_DELAY_US(1000000);
    
    stepForward(3, 1000);        // 右前腿向前跨步
    DEVICE_DELAY_US(1000000);
    
    // 单腿向后跨步
    stepBackward(2, 1000);       // 左后腿向后跨步
    DEVICE_DELAY_US(1000000);
    
    // 单腿左移
    stepLeft(0, 800);            // 左前腿左移
    DEVICE_DELAY_US(1000000);
    
    // 单腿右移
    stepRight(0, 800);           // 左前腿右移
    DEVICE_DELAY_US(1000000);
    
    // 单腿摆动
    waveLeg(0, 3);               // 左前腿摆动3次
    DEVICE_DELAY_US(2000000);
    
    // ==================== 特殊动作 ====================
    // 点头
    nodHead(3);                  // 点头3次
    DEVICE_DELAY_US(2000000);
    
    // 摇头
    shakeHead(3);                // 摇头3次
    DEVICE_DELAY_US(2000000);
    
    // 俯卧撑
    pushUp(3);                   // 俯卧撑3次
    DEVICE_DELAY_US(2000000);
    
    // 跳舞
    dance(2);                    // 跳舞2个循环
    DEVICE_DELAY_US(3000000);
    
    // ==================== 智能步态组合 ====================
    // walkForward会自动根据速度选择步态
    // 速度 >200 用三角步态（快），<200 用波浪步态（慢）
    walkForward(5, 300);         // 快速前进
    DEVICE_DELAY_US(3000000);
    
    walkForward(3, 150);         // 慢速前进
    DEVICE_DELAY_US(3000000);
    
    walkBackward(3, 300);        // 快速后退
    DEVICE_DELAY_US(3000000);
    
    walkLeft(3, 400);            // 左移
    DEVICE_DELAY_US(3000000);
    
    walkRight(3, 400);           // 右移
    DEVICE_DELAY_US(3000000);
    
    rotateLeft(3, 500);          // 左旋转
    DEVICE_DELAY_US(3000000);
    
    rotateRight(3, 500);         // 右旋转
    DEVICE_DELAY_US(3000000);
    
    // ==================== 调试功能 ====================
    // 测试所有关节
    testAllJoints();
    DEVICE_DELAY_US(3000000);
    
    // 测试指定腿
    testLeg(0);                  // 测试左前腿
    DEVICE_DELAY_US(2000000);
    
    // 校准所有腿
    calibrateLegs();
    
    // ==================== 结束 ====================
    // 最后回到站立姿态
    allLegsStand();
    
    // 无限循环保持姿态
    while(1) {
        DEVICE_DELAY_US(1000000);
    }
}

void reset1()
{

     leftFrontLeg(t1, r1_collapse, e1_collapse);
     rightFrontLeg(t2, r2_collapse, e2_collapse);
     leftMiddleLeg(t3, r3_collapse, e3_collapse);
     rightMiddleLeg(t4, r4_collapse, e4_collapse);
     leftRearLeg(t5, r5_collapse, e5_collapse);
		 rightRearLeg(t6, r6_collapse, e6_collapse);
}

*/

//窄前进
void x12(int a,int b,int c)
{

	//======== A相抬腿摆动 ========
	//髋部
	ServoSlowMove(0, 1, r1_collapse+b);
	ServoSlowMove(1, 4, r3_collapse+b);	
	ServoSlowMove(0, 7, r5_collapse+b);		
	DEVICE_DELAY_US(STEP_DELAY_US);	

	//股骨抬腿
	ServoSlowMove(0, 2, e1_collapse+c);
	ServoSlowMove(1, 5, e3_collapse+c);	
	ServoSlowMove(0, 8, e5_collapse+c);	
	DEVICE_DELAY_US(STEP_DELAY_US);		

	//胫骨（注意3号是 t3-a）
	ServoSlowMove(0, 0, t1+a);
	ServoSlowMove(1, 3, t3-a);
	ServoSlowMove(0, 6, t5+a);
	DEVICE_DELAY_US(STEP_DELAY_US);	

	//======== A相全部回零 ========
	ServoSlowMove(0, 1, r1_collapse);
	ServoSlowMove(1, 4, r3_collapse);	
	ServoSlowMove(0, 7, r5_collapse);		
	DEVICE_DELAY_US(STEP_DELAY_US);	

	ServoSlowMove(0, 2, e1_collapse);
	ServoSlowMove(1, 5, e3_collapse);	
	ServoSlowMove(0, 8, e5_collapse);	
	DEVICE_DELAY_US(LEG_HOLD_DELAY_US);
		
	//胫骨统一复位基准，强制缓慢回原点
    setAngle(0, t1);
    setAngle1(3,t3);
    setAngle(6, t5);
	DEVICE_DELAY_US(LEG_FOOT_DELAY_US);	

	//======== B相抬腿摆动 ========
	ServoSlowMove(1, 1, r2_collapse+b);
	ServoSlowMove(0, 4, r4_collapse+b);	
	ServoSlowMove(1, 7, r6_collapse+b);		
	DEVICE_DELAY_US(STEP_DELAY_US);	

	ServoSlowMove(1, 2, e2_collapse+c);
	ServoSlowMove(0, 5, e4_collapse+c);	
	ServoSlowMove(1, 8, e6_collapse+c);	
	DEVICE_DELAY_US(STEP_DELAY_US);	

	ServoSlowMove(1, 0, t2-a);
	ServoSlowMove(0, 3, t6+a);
	ServoSlowMove(1, 6, t4-a);
	DEVICE_DELAY_US(STEP_DELAY_US);	

	//======== B相全部回零 ========
	ServoSlowMove(1, 1, r2_collapse);
	ServoSlowMove(0, 4, r6_collapse);	
	ServoSlowMove(1, 7, r4_collapse);		
	DEVICE_DELAY_US(STEP_DELAY_US);	

	ServoSlowMove(1, 2, e2_collapse);
	ServoSlowMove(0, 5, e6_collapse);	
	ServoSlowMove(1, 8, e4_collapse);	
	DEVICE_DELAY_US(LEG_HOLD_DELAY_US);
		
	ServoSlowMove(1, 0, t2);
	ServoSlowMove(0, 3, t6);
	ServoSlowMove(1, 6, t4);
	DEVICE_DELAY_US(LEG_FOOT_DELAY_US);	
}

//直行后退
void x1(int a,int b,int c)
{

	//======== A相抬腿摆动 ========
	//髋部
	ServoSlowMove(0, 1, rr1+b);
	ServoSlowMove(1, 4, rr3+b);	
	ServoSlowMove(0, 7, rr5+b);		
	DEVICE_DELAY_US(STEP_DELAY_US);	

	//股骨抬腿
	ServoSlowMove(0, 2, ee1+c);
	ServoSlowMove(1, 5, ee3+c);	
	ServoSlowMove(0, 8, ee5+c);	
	DEVICE_DELAY_US(STEP_DELAY_US);		

	//胫骨（注意3号是 t3-a）
	ServoSlowMove(0, 0, t1+a);
	ServoSlowMove(1, 3, t3-a);
	ServoSlowMove(0, 6, t5+a);
	DEVICE_DELAY_US(STEP_DELAY_US);	

	//======== A相全部回零 ========
	ServoSlowMove(0, 1, r1);
	ServoSlowMove(1, 4, r3);	
	ServoSlowMove(0, 7, r5);		
	DEVICE_DELAY_US(STEP_DELAY_US);	

	ServoSlowMove(0, 2, e1);
	ServoSlowMove(1, 5, e3);	
	ServoSlowMove(0, 8, e5);	
	DEVICE_DELAY_US(LEG_HOLD_DELAY_US);
		
	//胫骨统一复位基准，强制缓慢回原点
    setAngle(0, t1);
    setAngle1(3,t3);
    setAngle(6, t5);
	DEVICE_DELAY_US(LEG_FOOT_DELAY_US);	

	//======== B相抬腿摆动 ========
	ServoSlowMove(1, 1, rr2+b);
	ServoSlowMove(0, 4, rr4+b);	
	ServoSlowMove(1, 7, rr6+b);		
	DEVICE_DELAY_US(STEP_DELAY_US);	

	ServoSlowMove(1, 2, ee2+c);
	ServoSlowMove(0, 5, ee4+c);	
	ServoSlowMove(1, 8, ee6+c);	
	DEVICE_DELAY_US(STEP_DELAY_US);	

	ServoSlowMove(1, 0, t2-a);
	ServoSlowMove(0, 3, t6+a);
	ServoSlowMove(1, 6, t4-a);
	DEVICE_DELAY_US(STEP_DELAY_US);	

	//======== B相全部回零 ========
	ServoSlowMove(1, 1, r2);
	ServoSlowMove(0, 4, r6);	
	ServoSlowMove(1, 7, r4);		
	DEVICE_DELAY_US(STEP_DELAY_US);	

	ServoSlowMove(1, 2, e2);
	ServoSlowMove(0, 5, e6);	
	ServoSlowMove(1, 8, e4);	
	DEVICE_DELAY_US(LEG_HOLD_DELAY_US);
		
	ServoSlowMove(1, 0, t2);
	ServoSlowMove(0, 3, t6);
	ServoSlowMove(1, 6, t4);
	DEVICE_DELAY_US(LEG_FOOT_DELAY_US);	
}

void x11(int a,int b,int c)
{
	//======== A相抬腿摆动 ========
	//髋部
	ServoFastMove(0, 1, rr1+b);
	ServoFastMove(1, 4, rr3+b);	
	ServoFastMove(0, 7, rr5+b);		
	DEVICE_DELAY_US(STEP_DELAY_US);	

	//股骨抬腿
	ServoFastMove(0, 2, ee1+c);
	ServoFastMove(1, 5, ee3+c);	
	ServoFastMove(0, 8, ee5+c);	
	DEVICE_DELAY_US(STEP_DELAY_US);		

	//胫骨（注意3号是 t3-a）
	ServoFastMove(0, 0, t1+a);
	ServoFastMove(1, 3, t3-a);
	ServoFastMove(0, 6, t5+a);
	DEVICE_DELAY_US(STEP_DELAY_US);	

	//======== A相全部回零 ========
	ServoFastMove(0, 1, r1);
	ServoFastMove(1, 4, r3);	
	ServoFastMove(0, 7, r5);		
	DEVICE_DELAY_US(STEP_DELAY_US);	

	ServoFastMove(0, 2, e1);
	ServoFastMove(1, 5, e3);	
	ServoFastMove(0, 8, e5);	
	DEVICE_DELAY_US(LEG_HOLD_DELAY_US);
		
	//胫骨统一复位基准，强制快速回原点
    setAngle(0, t1);
    setAngle1(3,t3);
    setAngle(6, t5);
	DEVICE_DELAY_US(LEG_FOOT_DELAY_US);	

	//======== B相抬腿摆动 ========
	ServoFastMove(1, 1, rr2+b);
	ServoFastMove(0, 4, rr4+b);	
	ServoFastMove(1, 7, rr6+b);		
	DEVICE_DELAY_US(STEP_DELAY_US);	

	ServoFastMove(1, 2, ee2+c);
	ServoFastMove(0, 5, ee4+c);	
	ServoFastMove(1, 8, ee6+c);	
	DEVICE_DELAY_US(STEP_DELAY_US);	

	ServoFastMove(1, 0, t2-a);
	ServoFastMove(0, 3, t6+a);
	ServoFastMove(1, 6, t4-a);
	DEVICE_DELAY_US(STEP_DELAY_US);	

	//======== B相全部回零 ========
	ServoFastMove(1, 1, r2);
	ServoFastMove(0, 4, r6);	
	ServoFastMove(1, 7, r4);		
	DEVICE_DELAY_US(STEP_DELAY_US);	

	ServoFastMove(1, 2, e2);
	ServoFastMove(0, 5, e6);	
	ServoFastMove(1, 8, e4);	
	DEVICE_DELAY_US(LEG_HOLD_DELAY_US);
		
	ServoFastMove(1, 0, t2);
	ServoFastMove(0, 3, t6);
	ServoFastMove(1, 6, t4);
	DEVICE_DELAY_US(LEG_FOOT_DELAY_US);	
}

//左右转
void x2(int a,int b,int c)
{
	//======== A相抬腿摆动 ========
	//髋部
	ServoSlowMove(0, 1, rr1+b);
	ServoSlowMove(1, 4, rr3+b);	
	ServoSlowMove(0, 7, rr5+b);		
	DEVICE_DELAY_US(STEP_DELAY_US);	

	//股骨抬腿
	ServoSlowMove(0, 2, ee1+c);
	ServoSlowMove(1, 5, ee3+c);	
	ServoSlowMove(0, 8, ee5+c);	
	DEVICE_DELAY_US(STEP_DELAY_US);		

	//胫骨（注意3号是 t3-a）
	ServoSlowMove(0, 0, t1+a);
	ServoSlowMove(1, 3, t3+a);
	ServoSlowMove(0, 6, t5+a);
	DEVICE_DELAY_US(STEP_DELAY_US);	

	//======== A相全部回零 ========
	ServoSlowMove(0, 1, r1);
	ServoSlowMove(1, 4, r3);	
	ServoSlowMove(0, 7, r5);		
	DEVICE_DELAY_US(STEP_DELAY_US);	

	ServoSlowMove(0, 2, e1);
	ServoSlowMove(1, 5, e3);	
	ServoSlowMove(0, 8, e5);	
	DEVICE_DELAY_US(LEG_HOLD_DELAY_US);
		
	//胫骨统一复位基准，强制缓慢回原点
    setAngle(0, t1);
    setAngle1(3,t3);
    setAngle(6, t5);
	DEVICE_DELAY_US(LEG_FOOT_DELAY_US);	

	//======== B相抬腿摆动 ========
	ServoSlowMove(1, 1, rr2+b);
	ServoSlowMove(0, 4, rr4+b);	
	ServoSlowMove(1, 7, rr6+b);		
	DEVICE_DELAY_US(STEP_DELAY_US);	

	ServoSlowMove(1, 2, ee2+c);
	ServoSlowMove(0, 5, ee4+c);	
	ServoSlowMove(1, 8, ee6+c);	
	DEVICE_DELAY_US(STEP_DELAY_US);	

	ServoSlowMove(1, 0, t2+a);
	ServoSlowMove(0, 3, t6+a);
	ServoSlowMove(1, 6, t4+a);
	DEVICE_DELAY_US(STEP_DELAY_US);	

	//======== B相全部回零 ========
	ServoSlowMove(1, 1, r2);
	ServoSlowMove(0, 4, r6);	
	ServoSlowMove(1, 7, r4);		
	DEVICE_DELAY_US(STEP_DELAY_US);	

	ServoSlowMove(1, 2, e2);
	ServoSlowMove(0, 5, e6);	
	ServoSlowMove(1, 8, e4);	
	DEVICE_DELAY_US(LEG_HOLD_DELAY_US);
		
	ServoSlowMove(1, 0, t2);
	ServoSlowMove(0, 3, t6);
	ServoSlowMove(1, 6, t4);
	DEVICE_DELAY_US(LEG_FOOT_DELAY_US);	
}
//横移

// a:髋侧向幅度 b:抬腿高度 c:胫骨补偿
void x3(int a,int b,int c)
{
    int dir = 1;
    if(a < 0)
    {
        dir = -1;
        a = -a;
    }
		ServoSlowMove(1, 1, 1);
		ServoSlowMove(0, 4, r6);	
		ServoSlowMove(1, 5, e5);	

		
		
		
}

void x4(int a,int b,int c)
{
		//======== A相抬腿摆动 ========
	//髋部
	ServoSlowMove(0, 1, r1_collapse+b);
	ServoSlowMove(1, 4, r4_collapse+b);	
	ServoSlowMove(0, 7, r5_collapse+b);		
	DEVICE_DELAY_US(STEP_DELAY_US);	

	//股骨抬腿
	ServoSlowMove(0, 2, e1_collapse+c);
	ServoSlowMove(1, 5, e4_collapse+c);	
	ServoSlowMove(0, 8, e5_collapse+c);	
	DEVICE_DELAY_US(STEP_DELAY_US);		

	//胫骨（注意3号是 t3-a）
	ServoSlowMove(0, 0, t1+a);
	ServoSlowMove(1, 3, t3-a);
	ServoSlowMove(0, 6, t5+a);
	DEVICE_DELAY_US(STEP_DELAY_US);	

	//======== A相全部回零 ========
	ServoSlowMove(0, 1, r1_collapse);
	ServoSlowMove(1, 4, r4_collapse);	
	ServoSlowMove(0, 7, r5_collapse);		
	DEVICE_DELAY_US(STEP_DELAY_US);	

	ServoSlowMove(0, 2, e1_collapse);
	ServoSlowMove(1, 5, e4_collapse);	
	ServoSlowMove(0, 8, e5_collapse);	
	DEVICE_DELAY_US(LEG_HOLD_DELAY_US);
		
	//胫骨统一复位基准，强制缓慢回原点
    setAngle(0, t1);
    setAngle1(3,t3);
    setAngle(6, t5);
	DEVICE_DELAY_US(LEG_FOOT_DELAY_US);	

	//======== B相抬腿摆动 ========
	ServoSlowMove(1, 1, r2_collapse+b);
	ServoSlowMove(0, 4, r3_collapse+b);	
	ServoSlowMove(1, 7, r6_collapse+b);		
	DEVICE_DELAY_US(STEP_DELAY_US);	

	ServoSlowMove(1, 2, e2_collapse+c);
	ServoSlowMove(0, 5, e3_collapse+c);	
	ServoSlowMove(1, 8, e6_collapse+c);	
	DEVICE_DELAY_US(STEP_DELAY_US);	

	ServoSlowMove(1, 0, t2-a);
	ServoSlowMove(0, 3, t3+a);
	ServoSlowMove(1, 6, t6-a);
	DEVICE_DELAY_US(STEP_DELAY_US);	

	//======== B相全部回零 ========
	ServoSlowMove(1, 1, r2_collapse);
	ServoSlowMove(0, 4, r3_collapse);	
	ServoSlowMove(1, 7, r6_collapse);		
	DEVICE_DELAY_US(STEP_DELAY_US);	

	ServoSlowMove(1, 2, e2_collapse);
	ServoSlowMove(0, 5, e3_collapse);	
	ServoSlowMove(1, 8, e6_collapse);	
	DEVICE_DELAY_US(LEG_HOLD_DELAY_US);
		
	ServoSlowMove(1, 0, t2);
	ServoSlowMove(0, 3, t3);
	ServoSlowMove(1, 6, t6);

	DEVICE_DELAY_US(LEG_FOOT_DELAY_US);	

	
}

void HexUp(uint16_t c_offset)
{
    // A组三足同步抬股骨
	ServoSlowMove(0, 1, rr1+c_offset);
	ServoSlowMove(1, 4, rr3+c_offset);	
	ServoSlowMove(0, 7, rr5+c_offset);	
    DEVICE_DELAY_US(STEP_DELAY_US);

    // B组三足同步抬股骨
	ServoSlowMove(1, 1, rr2+c_offset);
	ServoSlowMove(0, 4, rr4+c_offset);	
	ServoSlowMove(1, 7, rr6+c_offset);		
    DEVICE_DELAY_US(LEG_HOLD_DELAY_US);
		ServoSlowMove(0, 1, rr1-c_offset);
	ServoSlowMove(1, 4, rr3-c_offset);	
	ServoSlowMove(0, 7, rr5-c_offset);	
    DEVICE_DELAY_US(STEP_DELAY_US);

    // B组三足同步抬股骨
	ServoSlowMove(1, 1, rr2-c_offset);
	ServoSlowMove(0, 4, rr4-c_offset);	
	ServoSlowMove(1, 7, rr6-c_offset);		
    DEVICE_DELAY_US(LEG_HOLD_DELAY_US);
}

// a胫骨步幅 b髋偏移 c抬升高度
//波浪
void x5(int a, int b, int c)
{
    //==================== 第一条腿 左右成对 抬腿前摆 ====================
    ServoSlowMove(0, 0, t1 + a);  //左边第一条腿第一个关节
    ServoSlowMove(1, 0, t2 - a);  //右边第一条腿第一个关节
	DEVICE_DELAY_US(STEP_DELAY_US);		
    ServoSlowMove(0, 1, rr1 + b); //左边第一条腿第二个关节	
    ServoSlowMove(1, 1, rr2 + b); //右边第一条腿第二个关节
	DEVICE_DELAY_US(STEP_DELAY_US);	
    ServoSlowMove(0, 2, ee1 + c); //左边第一条腿第三个关节	
    ServoSlowMove(1, 2, ee2 + c); //右边第一条腿第三个关节	
  
	DEVICE_DELAY_US(STEP_DELAY_US);	
    //第一条腿落地复位 
    ServoSlowMove(0, 0, t1);
    ServoSlowMove(1, 0, t2);
    ServoSlowMove(0, 1, rr1);
    ServoSlowMove(1, 1, rr2);
    ServoSlowMove(0, 2, ee1);
    ServoSlowMove(1, 2, ee2);
    DEVICE_DELAY_US(STEP_DELAY_US);

    //==================== 第二条腿 左右成对 抬腿前摆 ====================
    ServoSlowMove(0, 3, t6 + a);  //左边第二条腿第一个关节
    ServoSlowMove(1, 3, t3 - a);  //右边第二条腿第一个关节
	DEVICE_DELAY_US(STEP_DELAY_US);	
    ServoSlowMove(0, 4, rr4 + b); //左边第二条腿第二个关节
    ServoSlowMove(1, 4, rr3 + b); //右边第二条腿第二个关节
	DEVICE_DELAY_US(STEP_DELAY_US);	
    ServoSlowMove(0, 5, ee4 + c); //左边第二条腿第三个关节
    ServoSlowMove(1, 5, ee3 + c); //右边第二条腿第三个关节
    DEVICE_DELAY_US(STEP_DELAY_US);

    //第二条腿落地复位
    ServoSlowMove(0, 3, t6);
    ServoSlowMove(1, 3, t3);
    ServoSlowMove(0, 4, rr4);
    ServoSlowMove(1, 4, rr3);
    ServoSlowMove(0, 5, ee4);
    ServoSlowMove(1, 5, ee3);
    DEVICE_DELAY_US(STEP_DELAY_US);

    //==================== 第三条腿 左右成对 抬腿前摆 ====================
    ServoSlowMove(0, 6, t5 + a);  //左边第三条腿第一个关节
    ServoSlowMove(1, 6, t4 - a);  //右边第三条腿第一个关节

    ServoSlowMove(0, 7, rr5 + b); //左边第三条腿第二个关节
    ServoSlowMove(1, 7, rr6 + b); //右边第三条腿第二个关节

    ServoSlowMove(0, 8, ee5 + c); //左边第三条腿第三个关节
    ServoSlowMove(1, 8, ee6 + c); //右边第三条腿第三个关节
    DEVICE_DELAY_US(STEP_DELAY_US);

    //第三条腿落地复位
    ServoSlowMove(0, 6, t5);
    ServoSlowMove(1, 6, t4);
    ServoSlowMove(0, 7, rr5);
    ServoSlowMove(1, 7, rr6);
    ServoSlowMove(0, 8, ee5);
    ServoSlowMove(1, 8, ee6);
    DEVICE_DELAY_US(STEP_DELAY_US);
}


#define STEP_DELAY_US     15000
#define LEG_HOLD_DELAY_US 18000
#define LEG_FOOT_DELAY_US 15000

//单腿抬升摆动函数
void Hexapod_Ripple_Lift(uint8_t legNo, int a, int b, int c)
{
	switch(legNo)
	{
		case 0: //左1 RR
			//髋
			ServoSlowMove(0, 1, rr1 + b);
			DEVICE_DELAY_US(STEP_DELAY_US);
			//股骨
			ServoSlowMove(0, 2, ee1 + c);
			DEVICE_DELAY_US(STEP_DELAY_US);
			//胫骨
			ServoSlowMove(0, 0, t1 + a);
			DEVICE_DELAY_US(STEP_DELAY_US);
			//回零落地
			ServoSlowMove(0, 1, rr1);
			DEVICE_DELAY_US(STEP_DELAY_US);
			ServoSlowMove(0, 2, ee1);
			DEVICE_DELAY_US(LEG_HOLD_DELAY_US);
			setAngle(0, t1);
			DEVICE_DELAY_US(LEG_FOOT_DELAY_US);
			break;
		case 1: //右2 RM
			ServoSlowMove(1, 4, rr3 + b);
			DEVICE_DELAY_US(STEP_DELAY_US);
			ServoSlowMove(1, 5, ee3 + c);
			DEVICE_DELAY_US(STEP_DELAY_US);
			ServoSlowMove(1, 3, t3 - a);
			DEVICE_DELAY_US(STEP_DELAY_US);
			ServoSlowMove(1, 4, rr3);
			DEVICE_DELAY_US(STEP_DELAY_US);
			ServoSlowMove(1, 5, ee3);
			DEVICE_DELAY_US(LEG_HOLD_DELAY_US);
			setAngle1(3, t3);
			DEVICE_DELAY_US(LEG_FOOT_DELAY_US);
			break;
		case 2: //左3 RF
			ServoSlowMove(0, 7, rr5 + b);
			DEVICE_DELAY_US(STEP_DELAY_US);
			ServoSlowMove(0, 8, ee5 + c);
			DEVICE_DELAY_US(STEP_DELAY_US);
			ServoSlowMove(0, 6, t5 + a);
			DEVICE_DELAY_US(STEP_DELAY_US);
			ServoSlowMove(0, 7, rr5);
			DEVICE_DELAY_US(STEP_DELAY_US);
			ServoSlowMove(0, 8, ee5);
			DEVICE_DELAY_US(LEG_HOLD_DELAY_US);
			setAngle(6, t5);
			DEVICE_DELAY_US(LEG_FOOT_DELAY_US);
			break;
		case 3: //右1 LR
			ServoSlowMove(1, 1, rr2 + b);
			DEVICE_DELAY_US(STEP_DELAY_US);
			ServoSlowMove(1, 2, ee2 + c);
			DEVICE_DELAY_US(STEP_DELAY_US);
			ServoSlowMove(1, 0, t2 - a);
			DEVICE_DELAY_US(STEP_DELAY_US);
			ServoSlowMove(1, 1, rr2);
			DEVICE_DELAY_US(STEP_DELAY_US);
			ServoSlowMove(1, 2, ee2);
			DEVICE_DELAY_US(LEG_HOLD_DELAY_US);
			ServoSlowMove(1, 0, t2);
			DEVICE_DELAY_US(LEG_FOOT_DELAY_US);
			break;
		case 4: //左2 LM
			ServoSlowMove(0, 4, rr4 + b);
			DEVICE_DELAY_US(STEP_DELAY_US);
			ServoSlowMove(0, 5, ee4 + c);
			DEVICE_DELAY_US(STEP_DELAY_US);
			ServoSlowMove(0, 3, t6 + a);
			DEVICE_DELAY_US(STEP_DELAY_US);
			ServoSlowMove(0, 4, rr4);
			DEVICE_DELAY_US(STEP_DELAY_US);
			ServoSlowMove(0, 5, ee4);
			DEVICE_DELAY_US(LEG_HOLD_DELAY_US);
			ServoSlowMove(0, 3, t6);
			DEVICE_DELAY_US(LEG_FOOT_DELAY_US);
			break;
		case 5: //右3 LF
			ServoSlowMove(1, 7, rr6 + b);
			DEVICE_DELAY_US(STEP_DELAY_US);
			ServoSlowMove(1, 8, ee6 + c);
			DEVICE_DELAY_US(STEP_DELAY_US);
			ServoSlowMove(1, 6, t4 - a);
			DEVICE_DELAY_US(STEP_DELAY_US);
			ServoSlowMove(1, 7, rr6);
			DEVICE_DELAY_US(STEP_DELAY_US);
			ServoSlowMove(1, 8, ee6);
			DEVICE_DELAY_US(LEG_HOLD_DELAY_US);
			ServoSlowMove(1, 6, t4);
			DEVICE_DELAY_US(LEG_FOOT_DELAY_US);
			break;
	}
}

//24步波浪步态，单腿依次抬起，任意时刻仅1腿离地，5腿支撑
void Hexapod_Wave24(int a, int b, int c)
{
    Hexapod_Ripple_Lift(0, a, b, c);
    Hexapod_Ripple_Lift(1, a, b, c);
    Hexapod_Ripple_Lift(2, a, b, c);
    Hexapod_Ripple_Lift(3, a, b, c);
    Hexapod_Ripple_Lift(4, a, b, c);
    Hexapod_Ripple_Lift(5, a, b, c);
}




//参照
void x515()
{

//A相腿：左1、右2、左3
ServoSlowMove(0, 0, t1+20);  //左边第一条腿第一个关节
ServoSlowMove(1, 3, t3+20);  //右边第二条腿第一个关节
ServoSlowMove(0, 6, t5+20);  //左边第三条腿第一个关节
DEVICE_DELAY_US(STEP_DELAY_US);

//==================== 第2关节（髋部RR） ====================
//A相腿：左1、右2、左3
ServoSlowMove(0, 1, rr1+70); //左边第一条腿第二个关节
ServoSlowMove(1, 4, rr3+70); //右边第二条腿第二个关节
ServoSlowMove(0, 7, rr5+70); //左边第三条腿第二个关节
DEVICE_DELAY_US(STEP_DELAY_US);
	
//A相腿：左1、右2、左3
ServoSlowMove(0, 2, ee1+40); //左边第一条腿第三个关节
ServoSlowMove(1, 5, ee3+40); //右边第二条腿第三个关节
ServoSlowMove(0, 8, ee5+40); //左边第三条腿第三个关节
DEVICE_DELAY_US(STEP_DELAY_US);
DEVICE_DELAY_US(STEP_DELAY_US);

//==================== 第1关节（胫骨） ====================
//A相腿：左1、右2、左3
ServoSlowMove(0, 0, t1);  //左边第一条腿第一个关节
ServoSlowMove(1, 3, t3);  //右边第二条腿第一个关节
ServoSlowMove(0, 6, t5);  //左边第三条腿第一个关节
DEVICE_DELAY_US(STEP_DELAY_US);

//==================== 第2关节（髋部RR） ====================
//A相腿：左1、右2、左3
ServoSlowMove(0, 1, rr1+50); //左边第一条腿第二个关节
ServoSlowMove(1, 4, rr3+50); //右边第二条腿第二个关节
ServoSlowMove(0, 7, rr5+50); //左边第三条腿第二个关节
DEVICE_DELAY_US(STEP_DELAY_US);
	
//A相腿：左1、右2、左3
ServoSlowMove(0, 2, ee1+20); //左边第一条腿第三个关节
ServoSlowMove(1, 5, ee3+20); //右边第二条腿第三个关节
ServoSlowMove(0, 8, ee5+20); //左边第三条腿第三个关节
DEVICE_DELAY_US(STEP_DELAY_US);
DEVICE_DELAY_US(STEP_DELAY_US);




//B相腿：右1、左2、右3
ServoSlowMove(1, 1, rr2+70); //右边第一条腿第二个关节
ServoSlowMove(0, 4, rr4+70); //左边第二条腿第二个关节
ServoSlowMove(1, 7, rr6+70); //右边第三条腿第二个关节
DEVICE_DELAY_US(STEP_DELAY_US);


//B相腿：右1、左2、右3
ServoSlowMove(1, 0, t2-20);  //右边第一条腿第一个关节
ServoSlowMove(0, 3, t6-20);  //左边第二条腿第一个关节
ServoSlowMove(1, 6, t4-20);  //右边第三条腿第一个关节
DEVICE_DELAY_US(STEP_DELAY_US);
//==================== 第3关节（股骨EE抬腿） ====================


//B相腿：右1、左2、右3
ServoSlowMove(1, 2, ee2+40); //右边第一条腿第三个关节
ServoSlowMove(0, 5, ee4+40); //左边第二条腿第三个关节
ServoSlowMove(1, 8, ee6+40); //右边第三条腿第三个关节
DEVICE_DELAY_US(STEP_DELAY_US);
DEVICE_DELAY_US(STEP_DELAY_US);

//B相腿：右1、左2、右3
ServoSlowMove(1, 1, rr2+50); //右边第一条腿第二个关节
ServoSlowMove(0, 4, rr4+50); //左边第二条腿第二个关节
ServoSlowMove(1, 7, rr6+50); //右边第三条腿第二个关节
DEVICE_DELAY_US(STEP_DELAY_US);


//B相腿：右1、左2、右3
ServoSlowMove(1, 0, t2);  //右边第一条腿第一个关节
ServoSlowMove(0, 3, t6);  //左边第二条腿第一个关节
ServoSlowMove(1, 6, t4);  //右边第三条腿第一个关节
DEVICE_DELAY_US(STEP_DELAY_US);
//==================== 第3关节（股骨EE抬腿） ====================


//B相腿：右1、左2、右3
ServoSlowMove(1, 2, ee2+20); //右边第一条腿第三个关节
ServoSlowMove(0, 5, ee4+20); //左边第二条腿第三个关节
ServoSlowMove(1, 8, ee6+20); //右边第三条腿第三个关节
DEVICE_DELAY_US(STEP_DELAY_US);

}




//参照
void x555()
{



//==================== 第1关节（胫骨） ====================
//A相腿：左1、右2、左3
ServoSlowMove(0, 0, t1);  //左边第一条腿第一个关节
ServoSlowMove(0, 3, t6);  //左边第二条腿第一个关节
ServoSlowMove(0, 6, t5);  //左边第三条腿第一个关节
DEVICE_DELAY_US(STEP_DELAY_US);

//B相腿：右1、左2、右3
ServoSlowMove(1, 0, t2);  //右边第一条腿第一个关节
ServoSlowMove(1, 3, t3);  //右边第二条腿第一个关节
ServoSlowMove(1, 6, t4);  //右边第三条腿第一个关节
DEVICE_DELAY_US(STEP_DELAY_US);

//==================== 第2关节（髋部RR） ====================
//A相腿：左1、右2、左3
ServoSlowMove(0, 1, rr1); //左边第一条腿第二个关节
ServoSlowMove(0, 4, rr4); //左边第二条腿第二个关节
ServoSlowMove(0, 7, rr5); //左边第三条腿第二个关节
DEVICE_DELAY_US(STEP_DELAY_US);

//B相腿：右1、左2、右3
ServoSlowMove(1, 1, rr2); //右边第一条腿第二个关节
ServoSlowMove(1, 4, rr3); //右边第二条腿第二个关节
ServoSlowMove(1, 7, rr6); //右边第三条腿第二个关节
DEVICE_DELAY_US(STEP_DELAY_US);

//==================== 第3关节（股骨EE抬腿） ====================
//A相腿：左1、右2、左3
ServoSlowMove(0, 2, ee1); //左边第一条腿第三个关节
ServoSlowMove(0, 5, ee4); //左边第二条腿第三个关节
ServoSlowMove(0, 8, ee5); //左边第三条腿第三个关节
DEVICE_DELAY_US(STEP_DELAY_US);

//B相腿：右1、左2、右3
ServoSlowMove(1, 2, ee2); //右边第一条腿第三个关节
ServoSlowMove(1, 5, ee3); //右边第二条腿第三个关节
ServoSlowMove(1, 8, ee6); //右边第三条腿第三个关节
DEVICE_DELAY_US(STEP_DELAY_US);



}



