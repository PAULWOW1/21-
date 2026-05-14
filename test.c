/*
 * test.c
 *
 *  Created on: 2026年3月18日
 *      Author: 22051
 */
#include "zf_common_headfile.h"

float Test_Encoder_To_Speed(void)
{
    float encoder_res  = TUNE_ENCODER_RES;
    float gear_ratio   = TUNE_GEAR_RATIO;
    float wheel_radius = TUNE_WHEEL_RADIUS;
    float pi           = TUNE_PI;
    float dt           = TUNE_CTRL_DT;

    float left_circle = (float)abs(Encoder1) / encoder_res / gear_ratio;
    left_wheel_speed = (left_circle * 2.0f * pi * wheel_radius) / dt;


    actual_speed = left_wheel_speed ;
    actual_speed = FloatClip(actual_speed, 0.0f, fourws_param.max_speed);

    return actual_speed;
}
void Test_Motor_Speed(void){
    // 1. 指令无效时停止电机
      if(host_cmd.cmd_valid == 0)
      {
          base_speed_ratio = 0.0f; // 基础速度比例归零
          PID_MOTOR.output = 0.0f;
          PID_MOTOR.last_error = 0.0f;
          PID_MOTOR.lastlast_error = 0.0f;
          PID_MOTOR.last_derivative = 0.0f;
          REAR_MOTOR_Ctrl(REAR_RIGHT_MOTOR, 0);
          return;
      }

      // 2. 使用上位机给定的目标速度，而不是仅根据转角反推目标速度
      float target_speed = FloatClip(host_cmd.target_speed,
              fourws_param.min_speed,
              fourws_param.max_speed);


      // 4. 增量式PID计算基础速度比例（0~1）
      // 计算速度偏差：修正后目标速度 - 实际速度
      float speed_error = target_speed - actual_speed;
      PidIncCtrl(&PID_MOTOR, speed_error);

      // 这里不再允许负占空比进入基础速度b比例，基础速度比例只表示“速度幅值”
      PID_MOTOR.output = FloatClip(PID_MOTOR.output, 0.0f, PWM_DUTY_MAX);

      //归一化
      base_speed_ratio = PID_MOTOR.output / PWM_DUTY_MAX;
      base_speed_ratio = FloatClip(base_speed_ratio, 0.0f, 1.0f);


      int16 right_percent = (int16)(base_speed_ratio * 100.0f);

      REAR_MOTOR_Ctrl(REAR_RIGHT_MOTOR, right_percent);

}

void Sim_Stop_Car(void)
{
    host_cmd.cmd_valid = 0;
    host_cmd.target_speed = 0.0f;
    host_cmd.target_yaw_deg = Z_360;

    PID_MOTOR.output = 0.0f;
    PID_MOTOR.current_error = 0.0f;
    PID_MOTOR.last_error = 0.0f;
    PID_MOTOR.lastlast_error = 0.0f;
    PID_MOTOR.integrator = 0.0f;
    PID_MOTOR.derivative = 0.0f;
    PID_MOTOR.last_derivative = 0.0f;

    base_speed_ratio = 0.0f;
    front_steer_angle = 0.0f;

    REAR_MOTOR_Set_Speed(0.0f, 0.0f);
    Servo_Set(SERVO_MOTOR_MID);
}

void Sim_Set_Cmd(float speed, float yaw_deg)
{
    host_cmd.target_speed = FloatClip(speed, fourws_param.min_speed, fourws_param.max_speed);
//    if (yaw_deg > 360.0f ) yaw_deg -= 360.0f;
//                  if(yaw_deg < 0.0f)yaw_deg += 360.0f;
    host_cmd.target_yaw_deg = yaw_deg;
    host_cmd.cmd_valid = 1;
}

void Host_Cmd_Sim_Task(void)
{
    static Sim_Mode mode = SIM_IDLE;
    static uint32 stage_start_ms = 0;
    static float yaw_ref = 0;

    switch(mode)
    {
        case SIM_IDLE:
            Sim_Stop_Car();
            yaw_ref = Z_360;
            stage_start_ms = system_getval_ms();
            mode = SIM_STRAIGHT_1;
            break;

        case SIM_STRAIGHT_1:
            Sim_Set_Cmd(0.2f, Z_360);      // 第一段直行
            if(system_getval_ms() - stage_start_ms >= 1000)
            {
                stage_start_ms = system_getval_ms();
                yaw_ref += 90.0f;
                mode = SIM_TURN_1;
            }
            break;

        case SIM_TURN_1:
            Sim_Set_Cmd(0.4f, yaw_ref);   // 右转弯
            if(system_getval_ms() - stage_start_ms >= 1000)
            {
                stage_start_ms = system_getval_ms();
                mode = SIM_STRAIGHT_1;
            }
            break;

        default:
            mode = SIM_IDLE;
            break;
    }
}



void Host_Cmd_Sim_Avoid_Task(void)
{
    static Avoid_Mode mode = AVOID_IDLE;
    static uint32 stage_start_ms = 0;
    static float yaw_ref = 0.0f;

    switch(mode)
    {
        case AVOID_IDLE:
            Sim_Stop_Car();
            yaw_ref = Z_360;                 // 记录当前航向为“原直行方向”
            stage_start_ms = system_getval_ms();
            mode = AVOID_STRAIGHT_1;
            break;

        case AVOID_STRAIGHT_1:
            Sim_Set_Cmd(0.4f, yaw_ref);      // 先直行接近障碍物
            if(system_getval_ms() - stage_start_ms >= 900)
            {
                stage_start_ms = system_getval_ms();
                mode = AVOID_OUT;
            }
            break;

        case AVOID_OUT:
            Sim_Set_Cmd(0.4f, yaw_ref + 30.0f);   // 向右绕出去
            if(system_getval_ms() - stage_start_ms >= 300)
            {
                stage_start_ms = system_getval_ms();
                mode = AVOID_BACK;
            }
            break;

        case AVOID_BACK:
            Sim_Set_Cmd(0.4f, yaw_ref - 30.0f);   // 向左拉回来，回到原路径附近
            if(system_getval_ms() - stage_start_ms >= 300)
            {
                stage_start_ms = system_getval_ms();
                mode = AVOID_STRAIGHT_2;
            }
            break;

        case AVOID_STRAIGHT_2:
            Sim_Set_Cmd(0.4f, yaw_ref);           // 恢复原航向继续直行
            if(system_getval_ms() - stage_start_ms >= 900)
            {
                stage_start_ms = system_getval_ms();
                mode = AVOID_STOP_HOLD;
            }
            break;

        case AVOID_STOP_HOLD:
            Sim_Stop_Car();
            if(system_getval_ms() - stage_start_ms >= 100000)
            {
                stage_start_ms = system_getval_ms();
                mode = AVOID_IDLE;                // 循环测试
            }
            break;

        default:
            mode = AVOID_IDLE;
            break;
    }
}
