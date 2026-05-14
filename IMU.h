/*
 * IMU.h
 *
 *  Created on: 2026年3月12日
 *      Author: 22051
 */




#ifndef CODE_IMU_H_
#define CODE_IMU_H_


#include "zf_common_typedef.h"

//===================================================类型定义BEG===================================================
typedef struct
{
    float Xdata;
    float Ydata;
    float Zdata;
} gyro_param_t;

typedef struct
{
    float acc_x;                                               // 新增：x轴加速度
    float acc_y;                                               // 新增：y轴加速度
    float acc_z;                                               // 新增：z轴加速度

    float gyro_x;
    float gyro_y;
    float gyro_z;
} IMU_param_t;
//=====================================================================================================

//=======================================================================================================
extern IMU_param_t IMU_Data;
extern gyro_param_t Gyro_Offset;
extern float gyro_Offset_flag;
extern float MAX_IMU_Data_gyro_z;

//=====================================================================================================

//======================================================================================================
float IMU_gyro_Offset_Init(void);
void IMU_YAW_integral(void);
void IMU_Init(void);
//======================================================================================================

#endif /* CODE_IMU_H_ */
