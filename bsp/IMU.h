#ifndef __IMU_H
#define __IMU_H

#include <math.h>

#define M_PI  (float)3.1415926535

typedef struct
{
    float x;
    float y;
    float z;
} xyz_f_t;

extern xyz_f_t north, west;
extern volatile float yaw[5];   // 处理航向的增值
//extern float motion6[7];        // 新增这一句

// Mini IMU AHRS 解算的API
void IMU_init(void); // 初始化
void IMU_getYawPitchRoll(float * ypr); // 更新姿态
void IMU_TT_getgyro(float * zsjganda);
void MPU6050_InitAng_Offset(void);
void IMU_getValues(float * values) ;

#endif
//------------------End of File----------------------------