/*
 * PID.c
 *
 *  Created on: 2026年3月13日
 *      Author: 22051
 */


#include "zf_common_headfile.h"

PIDController PID_MOTOR;  // 电机 PID控制器
// 新增全局变量初始化

FourWS_Param fourws_param = {0};
float actual_speed = 0.0f;
float front_steer_angle = 0.0f;
float rear_steer_angle = 0.0f;
double Angle_Error = 0;       // 方向角与航向角之差
int16  Target_Encoder  =   0;       // 转速
// 后轮双电机相关变量
float rear_left_speed_ratio;   // 左后轮速度比例
float rear_right_speed_ratio;  // 右后轮速度比例
float rear_left_target_speed;  // 左后轮目标速度（m/s）
float rear_right_target_speed; // 右后轮目标速度（m/s）
// 新增全局变量：基础速度比例（0~1）
float base_speed_ratio = 0.0f;
float left_wheel_speed = 0.0f;  // 左后轮速度（m/s）
float right_wheel_speed = 0.0f; // 右后轮速度（m/s）
uint32 sys_ms = 0;           // 系统毫秒数（SysTick 1ms自增）
/****************************************************************************************************
//  @brief      整数限幅
//  @param      x              整数型变量
//  @param      low            下限
//  @param      up             上限
//  @return     int            限幅后变量
****************************************************************************************************/
int IntClip(int x, int low, int up)
{
    return x > up ? up : x < low ? low : x;
}

/****************************************************************************************************
//  @brief      浮点数限幅
//  @param      x              浮点型变量
//  @param      low            下限
//  @param      up             上限
//  @return     float          限幅后变量
****************************************************************************************************/
float FloatClip(float x, float low, float up)
{
    return x > up ? up : x < low ? low : x;
}

/****************************************************************************************************
//  @brief      航向角误差归一化
//  @param      err            原始航向角误差（deg）
//  @return     float          归一化后的误差，范围[-180,180]
****************************************************************************************************/
float Yaw_Error_Wrap(float err)
{
    while(err > 180.0f) err -= 360.0f;
    while(err < -180.0f) err += 360.0f;
    return err;
}



/****************************************************************************************************
//  @brief      位置式PID控制
//  @param      *pid           PID结构体指针
//  @param      error          误差值
//  @return     output         PID输出
****************************************************************************************************/
float PidLocCtrl(PIDController * pid, float error)
{
    pid->integrator += error;
    pid->integrator = FloatClip(pid->integrator, -pid->imax, pid->imax);

    pid->out_p = pid->Kp * error;
    pid->out_i = pid->Ki * pid->integrator;
    pid->out_d = pid->Kd * (error - pid->last_error);
    pid->last_error = error;
    pid->output = pid->out_p + pid->out_i + pid->out_d;

    return pid->output;
}

/****************************************************************************************************
//  @brief      增量式PID控制
//  @param      *pid           PID结构体指针
//  @param      error          误差值
//  @return     output         PID输出
****************************************************************************************************/
float PidIncCtrl(PIDController * pid, float error)
{
    // ===== [修改开始] =====
    // 改为更标准的增量式PID：
    // Δu = Kp*(e(k)-e(k-1)) + Ki*e(k) + Kd*(e(k)-2e(k-1)+e(k-2))
    pid->current_error = error;

    pid->out_p = pid->Kp * (pid->current_error - pid->last_error);
    pid->out_i = pid->Ki * pid->current_error;
    pid->out_d = pid->Kd * (pid->current_error - 2.0f * pid->last_error + pid->lastlast_error);

    pid->output += pid->out_p + pid->out_i + pid->out_d;

    pid->lastlast_error = pid->last_error;
    pid->last_error = pid->current_error;

    return pid->output;
    // ===== [修改结束] =====
}



/****************************************************************************************************
//  @brief      4WS参数初始化（需根据实际车模调试）
****************************************************************************************************/
void FourWS_Param_Init(void)
{
    /* 基础参数 */
    fourws_param.low_speed_threshold = TUNE_LOW_SPEED_THRESHOLD;
    fourws_param.reverse_ratio       = TUNE_REVERSE_RATIO_BASE;
    fourws_param.forward_ratio       = TUNE_FORWARD_RATIO_BASE;
    fourws_param.max_steer_angle     = TUNE_MAX_STEER_ANGLE;
    fourws_param.max_speed           = TUNE_MAX_SPEED;
    fourws_param.min_speed           = TUNE_MIN_SPEED;

    /* 双PD默认值 */
    fourws_param.kp1 = TUNE_STEER_KP1_INIT;
    fourws_param.kp2 = TUNE_STEER_KP2_INIT;
    fourws_param.kd  = TUNE_STEER_KD_INIT;
    fourws_param.gkd = TUNE_STEER_GKD_INIT;

    /* 速度环PID初始化 */
    PID_MOTOR.Kp   = TUNE_MOTOR_KP;
    PID_MOTOR.Ki   = TUNE_MOTOR_KI;
    PID_MOTOR.Kd   = TUNE_MOTOR_KD;
    PID_MOTOR.imax = TUNE_MOTOR_IMAX;

    PID_MOTOR.output = 0.0f;
    PID_MOTOR.last_error = 0.0f;
    PID_MOTOR.lastlast_error = 0.0f;
    PID_MOTOR.last_derivative = 0.0f;
    PID_MOTOR.integrator = 0.0f;
    PID_MOTOR.current_error = 0.0f;

    /* 运行时变量清零 */
    actual_speed = 0.0f;
    front_steer_angle = 0.0f;
    rear_steer_angle = 0.0f;
    left_wheel_speed = 0.0f;
    right_wheel_speed = 0.0f;
    rear_left_speed_ratio = 0.0f;
    rear_right_speed_ratio = 0.0f;
    rear_left_target_speed = 0.0f;
    rear_right_target_speed = 0.0f;
    base_speed_ratio = 0.0f;
}





///****************************************************************************************************
////  @brief      上位机指令解析（示例：串口解析，指令格式"V:2.0,θ:10.0"）
//****************************************************************************************************/
//void Host_Cmd_Parse(void)
//{
//    uint8_t buf[32] = {0};
//    if(usart_read(USART_1, buf, sizeof(buf))) // 替换为实际串口驱动
//    {
//        // 解析目标速度 V:xx.x
//        char *v_ptr = strstr((char*)buf, "V:");
//        // 解析目标转角 θ:xx.x
//        char *theta_ptr = strstr((char*)buf, "θ:");
//        if(v_ptr && theta_ptr)
//        {
//            host_cmd.target_speed = atof(v_ptr + 2);
//            host_cmd.target_steer_angle = atof(theta_ptr + 2);
//            host_cmd.cmd_valid = 1; // 指令有效
//            // 指令限幅
//            host_cmd.target_speed = FloatClip(host_cmd.target_speed,
//                                             fourws_param.min_speed,
//                                             fourws_param.max_speed);
//            host_cmd.target_steer_angle = FloatClip(host_cmd.target_steer_angle,
//                                                    -fourws_param.max_steer_angle,
//                                                    fourws_param.max_steer_angle);
//        }
//        else
//        {
//            host_cmd.cmd_valid = 0; // 指令无效
//        }
//    }
//}

/****************************************************************************************************
//  @brief      按车速更新4WS转向增益（增益调度）
//  @note       低速更灵活，高速更稳定
****************************************************************************************************/
void Update_FourWS_Gain_By_Speed(void)
{
    if(actual_speed < TUNE_GAIN_V1)
    {
        fourws_param.kp1 = TUNE_LOW_KP1;
        fourws_param.kp2 = TUNE_LOW_KP2;
        fourws_param.kd  = TUNE_LOW_KD;
        fourws_param.gkd = TUNE_LOW_GKD;
        fourws_param.forward_ratio = TUNE_LOW_FORWARD_RATIO;
        fourws_param.reverse_ratio = TUNE_LOW_REVERSE_RATIO;
    }
    else if(actual_speed < TUNE_GAIN_V2)
    {
        fourws_param.kp1 = TUNE_MID_KP1;
        fourws_param.kp2 = TUNE_MID_KP2;
        fourws_param.kd  = TUNE_MID_KD;
        fourws_param.gkd = TUNE_MID_GKD;
        fourws_param.forward_ratio = TUNE_MID_FORWARD_RATIO;
        fourws_param.reverse_ratio = TUNE_MID_REVERSE_RATIO;
    }
    else
    {
        fourws_param.kp1 = TUNE_HIGH_KP1;
        fourws_param.kp2 = TUNE_HIGH_KP2;
        fourws_param.kd  = TUNE_HIGH_KD;
        fourws_param.gkd = TUNE_HIGH_GKD;
        fourws_param.forward_ratio = TUNE_HIGH_FORWARD_RATIO;
        fourws_param.reverse_ratio = TUNE_HIGH_REVERSE_RATIO;
    }
}


/****************************************************************************************************
//  @brief      编码器→速度换算（适配后轮差速，区分左右轮）
//  @return     整车实际速度（m/s）
//  @note       转弯时：左/右轮速度不同，整车速度取均值；差速值可验证转向逻辑
****************************************************************************************************/
float Encoder_To_Speed(void)
{
    float encoder_res  = TUNE_ENCODER_RES;
    float gear_ratio   = TUNE_GEAR_RATIO;
    float wheel_radius = TUNE_WHEEL_RADIUS;
    float pi           = TUNE_PI;
    float dt           = TUNE_CTRL_DT;

    float left_circle = (float)abs(Encoder2) / encoder_res / gear_ratio;
    left_wheel_speed = (left_circle * 2.0f * pi * wheel_radius) / dt;

    float right_circle = (float)abs(Encoder1) / encoder_res / gear_ratio;
    right_wheel_speed = (right_circle * 2.0f * pi * wheel_radius) / dt;

    actual_speed = (left_wheel_speed + right_wheel_speed) / 2.0f;

    left_wheel_speed = FloatClip(left_wheel_speed, 0.0f, fourws_param.max_speed);
    right_wheel_speed = FloatClip(right_wheel_speed, 0.0f, fourws_param.max_speed);
    actual_speed = FloatClip(actual_speed, 0.0f, fourws_param.max_speed);

    return actual_speed;
}


/****************************************************************************************************
//  @brief      电机速度闭环控制（仅计算基础速度比例，不直接输出电机）
 * 第一步：检查上位机指令是否有效：如果无效，直接把速度清零。
 * 第二步：拿到目标速度：从 host_cmd.target_speed 里取上位机要的速度。
 * 第三步：根据当前转弯幅度做“弯道降速”，如果方向打得很大，目标速度自动降一点，避免翻车或甩尾。
 * 第四步：用速度 PID 计算当前该输出多大的“基础速度比例”
****************************************************************************************************/
void Motor_Speed_Ctrl(void)
{
    // 1. 指令无效时停止电机
    if(host_cmd.cmd_valid == 0)
    {
        base_speed_ratio = 0.0f; // 基础速度比例归零
        PID_MOTOR.output = 0.0f;
        PID_MOTOR.last_error = 0.0f;
        PID_MOTOR.lastlast_error = 0.0f;
        PID_MOTOR.last_derivative = 0.0f;
        return;
    }


    // 2. 使用上位机给定的目标速度，而不是仅根据转角反推目标速度
    float target_speed = FloatClip(host_cmd.target_speed,
            fourws_param.min_speed,
            fourws_param.max_speed);


    // 3. 弯道速度修正：转角越大，目标速度越低
    float steer_ratio = fabs(front_steer_angle) / fourws_param.max_steer_angle;
    steer_ratio = FloatClip(steer_ratio, 0.0f, 1.0f);

    //表示方向打满时，只保留 70% 的目标速度
    float turn_speed_factor = 1.0f - 0.15f * steer_ratio;
    turn_speed_factor = FloatClip(turn_speed_factor, 0.7f, 1.0f);

    //根据转弯修正后的目标速度
    float corrected_target_speed = target_speed * turn_speed_factor;
    corrected_target_speed = FloatClip(corrected_target_speed,
            fourws_param.min_speed,
            fourws_param.max_speed);


    // 4. 增量式PID计算基础速度比例（0~1）
    // 计算速度偏差：修正后目标速度 - 实际速度
    float speed_error = corrected_target_speed - actual_speed;
    PidIncCtrl(&PID_MOTOR, speed_error);

    // 基础速度比例只表示“速度幅值”
    PID_MOTOR.output = FloatClip(PID_MOTOR.output, 0.0f, PWM_DUTY_MAX);

    //归一化
    base_speed_ratio = PID_MOTOR.output / PWM_DUTY_MAX;
    base_speed_ratio = FloatClip(base_speed_ratio, 0.0f, 1.0f);
}

/****************************************************************************************************
//  @brief      4WS前后轮协同转向控制（核心）
 ****************************************************************************************************/
void FourWS_Steer_Ctrl(void)
{
    static float last_steer_error = 0.0f;
    // 先按当前速度更新参数
    Update_FourWS_Gain_By_Speed();

    // 1. 数据预处理：指令无效时默认回正
    if(host_cmd.cmd_valid == 0)
    {
        front_steer_angle = 0.0f;
        rear_left_speed_ratio = 0.0f;
        rear_right_speed_ratio = 0.0f;
        rear_left_target_speed = 0.0f;
        rear_right_target_speed = 0.0f;

        Servo_Set(SERVO_MOTOR_MID);
        REAR_MOTOR_Set_Speed(0.0f, 0.0f);

        last_steer_error = 0.0f;
        return;
    }

    // 2. 计算转向偏差：目标航向角 - 当前航向角
    float steer_error = Yaw_Error_Wrap(host_cmd.target_yaw_deg - Z_360);


    // 3. 双PD计算前轮基础转角（逐飞方案核心）
    float linear_p = steer_error * fourws_param.kp1;                    // 线性P
    float nonlinear_p = steer_error * fabs(steer_error) * fourws_param.kp2; // 非线性P
    float d_term = (steer_error - last_steer_error) * fourws_param.kd;  // D项（误差微分）
    float gyro_damping =    IMU_Data.gyro_z * fourws_param.gkd;   // 陀螺仪阻尼

    // 前轮基础转角（限幅前）
    float front_angle_raw = linear_p + nonlinear_p + d_term - gyro_damping;


    // 4. 前轮转角限幅
    front_steer_angle = FloatClip(front_angle_raw,
            -fourws_param.max_steer_angle,
            fourws_param.max_steer_angle);
    Servo_Angle = SERVO_MOTOR_MID - front_steer_angle;

    // 5. 速度分层计算后轮差速比例
    // rear_diff_ratio：后轮差速比例（-1~1，负数=左慢右快（右转），正数=左快右慢（左转））
    float rear_diff_ratio = 0.0f;
    if(actual_speed <= fourws_param.low_speed_threshold)
    {
        // 低速：后轮反向差速（增强转向灵活性）
        // 前轮左转→后轮左慢右快；前轮右转→后轮左快右慢
        rear_diff_ratio = (front_steer_angle / fourws_param.max_steer_angle) * fourws_param.reverse_ratio;
    }
    else
    {
        // 高速：后轮同向差速（减弱差速，保证直线稳定性）
        rear_diff_ratio = (front_steer_angle / fourws_param.max_steer_angle) * fourws_param.forward_ratio;
    }

    // 6. 后轮差速比例限幅（避免差速过大导致单侧电机停转/反转）
    rear_diff_ratio = FloatClip(rear_diff_ratio, -2.0f, 2.0f); // 最大差速100%

    // 7. 直线行驶：后轮差速归零（转角偏差<10°时）
//    if(fabs(steer_error) < 1.0f)
//    {
//        rear_diff_ratio = 0.0f;
//    }

    float left_ratio = base_speed_ratio * (1.0f - rear_diff_ratio);
    float right_ratio =  base_speed_ratio * (1.0f + rear_diff_ratio);

    // 8.2 后轮双电机差速输出
    // 左后轮速度比例 = 基础比例 × (1 + 差速比例)
    //float left_ratio = base_speed_ratio * (1.0f - rear_diff_ratio);
    // 右后轮速度比例 = 基础比例 × (1 - 差速比例)
    //float right_ratio = base_speed_ratio * (1.0f + rear_diff_ratio);
    // 限幅：避免速度比例为负

    //更新全局变量
    //rear_left_speed_ratio = left_ratio;
    //rear_right_speed_ratio = right_ratio;
    //rear_left_target_speed = rear_left_speed_ratio * fourws_param.max_speed;
    //rear_right_target_speed = rear_right_speed_ratio * fourws_param.max_speed;



    // 8. 执行转向输出（替换为实际舵机驱动）
    // 前轮转向输出
    Servo_Set(Servo_Angle);
    // 后轮转向输出
    REAR_MOTOR_Set_Speed(left_ratio, right_ratio);

    // 9. 更新误差缓存
    last_steer_error = steer_error;
}



