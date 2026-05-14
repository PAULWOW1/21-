/*
 * PID.h
 *
 *  Created on: 2026年3月13日
 *      Author: 22051
 */


#ifndef CODE_PID_H_
#define CODE_PID_H_


//===================================================类型定义开始===================================================
//typedef struct
//{
//    float       ServePID[3];                                    // 舵机PID
//    float       SpeedPID[3];                                    // 速度PID
//    float       PPDD[4];                                        // 新增：双PD参数（GBK注释）
//    int         Speed_Duty;                                     // 调试的速度
//    // float       Distance;                                       // 删减：换点距离参数（GBK注释）
//    int         Serve_Mid;                                      // 舵机机械可调中值（根据上次跑车的情况来调节下次跑车的中值）
//}Parameter_s;
typedef struct
{
    float Kp;                                                  // 比例系数P
    float Ki;                                                  // 积分系数I
    float Kd;                                                  // 微分系数D
    float imax;                                                // 积分限幅

    float out_p;                                               // KP输出
    float out_i;                                               // KI输出
    float out_d;                                               // KD输出
    float output;                                              // PID输出

    float integrator;                                          // 积分值
    float current_error;                                       // 当前误差
    float last_error;                                          // 上一次误差
    float lastlast_error;                                      // 上上次误差
    float derivative;                                          // 误差微分
    float last_derivative;                                     // 上一次微分（误差-上一次误差）
} PIDController;


// 新增：上位机指令结构体
typedef struct
{
    float target_speed;      // 目标速度（m/s）
    float target_yaw_deg;    // 目标航向角（deg, 0~360）
    uint8_t cmd_valid;       // 0 无效，1 有效
} Host_Cmd;

// 新增：4WS四轮转向协同参数结构体
typedef struct {
    float low_speed_threshold;    // 低速阈值（m/s），默认1.0
    float reverse_ratio;          // 低速后轮反向比例（默认-0.5）必须为负数
    float forward_ratio;          // 高速后轮同向比例（默认0.3） 必须为正数
    float max_steer_angle;        // 最大转向角（°），默认±30
    float max_speed;              // 最大速度（m/s），默认3.0
    float min_speed;              // 最小速度（m/s），默认1.0
    // 双PD参数（逐飞方案核心）
    float kp1;                    // 线性P系数
    float kp2;                    // 非线性P系数
    float kd;                     // D项系数
    float gkd;                    // 陀螺仪阻尼系数
} FourWS_Param;

//===================================================类型定义结束===================================================


//===================================================全局变量开始===================================================
extern PIDController PID_SERVO;                                // 转向 PID控制器
extern PIDController PID_MOTOR;                                // 电机 PID控制器


// 新增全局变量

extern FourWS_Param fourws_param;        // 4WS协同参数

extern float actual_speed;               // 整车实际速度（m/s）
extern float front_steer_angle;          // 前轮实际转角（°）
extern float rear_steer_angle;           // 后轮实际转角（°）
extern double Angle_Error     ;     // 方向角与航向角之差
extern int16  Target_Encoder  ;     // 转速

// 后轮双电机相关变量
extern float rear_left_speed_ratio;      // 左后轮速度比例
extern float rear_right_speed_ratio;     // 右后轮速度比例
extern float rear_left_target_speed;     // 左后轮目标速度（m/s）
extern float rear_right_target_speed;    // 右后轮目标速度（m/s）
extern float base_speed_ratio ;

extern float left_wheel_speed ;  // 左后轮速度（m/s）
extern float right_wheel_speed ; // 右后轮速度（m/s）
extern uint32 sys_ms ;           // 系统毫秒数（SysTick 1ms自增）
//===================================================全局变量结束===================================================


//===================================================函数声明开始===================================================
int   IntClip(int x, int low, int up);                                  // 整数限幅
float FloatClip(float x, float low, float up);  // 浮点数限幅
float Yaw_Error_Wrap(float err);

float PidLocCtrl(PIDController *pid, float error);                      // PID位置式控制算法
float PidIncCtrl(PIDController *pid, float error);                      // PID增量式控制算法
void  PDLocServoCtrl(void);                                             // 转向 PD位置式控制（原函数保留）

// 新增函数声明
void  FourWS_Param_Init(void);                                          // 4WS参数初始化
//void  Host_Cmd_Parse(void);                                           // 上位机指令解析（串口/蓝牙）
void  Update_FourWS_Gain_By_Speed(void);                                // 新增：按速度更新转向参数
float Encoder_To_Speed(void);                                           // 编码器→整车速度换算
void  Motor_Speed_Ctrl(void);                                           // 电机速度闭环控制（重构原PIDIncMotorCtrl）
void  FourWS_Steer_Ctrl(void);                                          // 4WS前后轮协同转向控制


//===================================================函数声明结束===================================================

#endif /* CODE_PID_H_ */
