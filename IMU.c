/*
 * IMU.c
 *
 *  Created on: 2026年3月12日
 *      Author: 22051
 */


#include "zf_common_headfile.h"


gyro_param_t Gyro_Offset;       // 零飘参数
IMU_param_t  IMU_Data;          // 加速度 角速度
float MAX_IMU_Data_gyro_z;      // Z轴抖动最大值
float gyro_Offset_flag = 0;     // 标志位


// 零飘初始化
float IMU_gyro_Offset_Init()
{
    Gyro_Offset.Xdata = 0;
    Gyro_Offset.Ydata = 0;
    Gyro_Offset.Zdata = 0;

    for(uint16_t i = 0; i < 500; i++)
    {

        imu660ra_get_gyro();


        Gyro_Offset.Xdata += imu660ra_gyro_transition(imu660ra_gyro_x);
        Gyro_Offset.Ydata += imu660ra_gyro_transition(imu660ra_gyro_y);
        Gyro_Offset.Zdata += imu660ra_gyro_transition(imu660ra_gyro_z);
        system_delay_ms(5);
    }

    Gyro_Offset.Xdata /= 500;
    Gyro_Offset.Ydata /= 500;
    Gyro_Offset.Zdata /= 500;

    gyro_Offset_flag = 1;
    return gyro_Offset_flag;
}

#define AVG_WINDOW_SIZE 8  // 窗口大小，建议 5-10
static float yaw_buf[AVG_WINDOW_SIZE] = {0};
static uint8 buf_idx = 0;

void IMU_YAW_integral()
{
    imu660ra_get_gyro();

    // 1. 存入新数据
    yaw_buf[buf_idx] = imu660ra_gyro_transition(imu660ra_gyro_z) - Gyro_Offset.Zdata;
    buf_idx = (buf_idx + 1) % AVG_WINDOW_SIZE;

    // 2. 计算窗口内平均值
    float sum = 0;
    for(int i = 0; i < AVG_WINDOW_SIZE; i++) sum += yaw_buf[i];
    float avg_gyro_z = sum / AVG_WINDOW_SIZE;

    // 3. 积分计算
    if(fabs(avg_gyro_z) >= 0.20f) // 平均后死区可以稍微调小一点
    {
        Z_360 -= avg_gyro_z * 0.005f;
        if(Z_360 < 0) Z_360 += 360.0f;
        if(Z_360 >= 360.0f) Z_360 -= 360.0f;
    }
}
//// 在文件头部定义滤波系数和静态变量
//static float filtered_gyro_z = 0.0f;
//#define IMU_LPF_ALPHA  0.2f  // 系数越小越平滑（0.1~0.3），越大跟随性越好
//
//void IMU_YAW_integral()
//{
//    imu660ra_get_gyro();
//
//    // 1. 获取原始去零漂数据
//    float raw_gyro_z = imu660ra_gyro_transition(imu660ra_gyro_z) - Gyro_Offset.Zdata;
//
//    // 2. 一阶低通滤波：本次值 = alpha * 原始值 + (1-alpha) * 上次滤波值
//    filtered_gyro_z = IMU_LPF_ALPHA * raw_gyro_z + (1.0f - IMU_LPF_ALPHA) * filtered_gyro_z;
//
//    // 3. 使用滤波后的值进行死区判断
//    if(fabs(filtered_gyro_z) >= 0.25f)
//    {
//        // 这里的 0.005 对应你 pit_ms_init 的 5ms 中断
//        Z_360 -= filtered_gyro_z * 0.005f;
//
//        if(Z_360 < 0) Z_360 += 360.0f;
//        if(Z_360 >= 360.0f) Z_360 -= 360.0f;
//    }
//}

//// 积分出角度值
//void IMU_YAW_integral()
//{
//
//    imu660ra_get_gyro();
//
//
//    IMU_Data.gyro_z = imu660ra_gyro_transition(imu660ra_gyro_z) - Gyro_Offset.Zdata;
//
//    // 恢复调试用代码（可选）
////    if(IMU_Data.gyro_z > MAX_IMU_Data_gyro_z)
////    {
////        MAX_IMU_Data_gyro_z = IMU_Data.gyro_z;
////    }
//
//    //低通滤波
//    if(fabs(IMU_Data.gyro_z) >= 0.25)
//    {
//        Z_360 -= IMU_Data.gyro_z * 0.005;
//
//        if(Z_360 < 0) Z_360 += 360;
//        if(Z_360 > 360) Z_360 -= 360;
//    }
//}


void IMU_Init()
{

    if(imu660ra_init() != 0)
    {
        zf_log(0, "IMU660RA init failed!");
        return;
    }
    IMU_gyro_Offset_Init();
}

