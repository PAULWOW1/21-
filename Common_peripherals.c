/*
 * conv_car.c
 *
 *  Created on: 2026年3月11日
 *      Author: 22051
 */

#include "zf_common_headfile.h"


int16 Servo_Angle     = SERVO_MOTOR_MID;
int16 Encoder1;
int16 Encoder2;
float System_Time     = 0;
uint8 LED_Buzzer_Flag = 0;
// 全局变量：保存左右后轮当前PWM值（缓变用）
static int16 rear_left_current_pwm = 0;
static int16 rear_right_current_pwm = 0;

void CPU0_Base_Init()
{
      //IMU先校准零漂，先放着不动一会
      MOTOR_Init();                                                   // 电机初始化
      IMU_Init();                                                     // IMU初始化
      SERVO_Init();                                                   // 舵机初始化
      encoder_quad_init(ENCODER_1_TIM, ENCODER_1_A,ENCODER_1_B);
      encoder_quad_init(ENCODER_2_TIM, ENCODER_2_A,ENCODER_2_B);      // 编码器初始化
}
void CPU0_Ctrl_Init(){
    pit_ms_init(CCU60_CH0, 5);                           // 中断，IMU数据采集
    pit_ms_init(CCU60_CH1, 5);                           // 中断 编码器、舵机电机PID
}

void CPU0_Uart_Init(){
    uart_init(UART_2, 115200, UART2_TX_P10_5, UART2_RX_P10_6);
    uart_comm_init();
}

void CPU1_Init()
{
    Buzzer_Init();                                                  // 蜂鸣器初始化
    KEY_Init();                                                     // 按键初始化
    key_init(10);                                                   // 按键初始化

    ips200_Init();                                                  // 屏幕初始化
}

void ips200_Init()
{
    ips200_init(IPS200_TYPE);
    ips200_set_color(RGB565_WHITE, RGB565_BLACK);                   // 护眼模式
    ips200_full(RGB565_BLACK);
}


void MOTOR_Init()
{
    gpio_init(DIR_R1, GPO, 1, GPO_PUSH_PULL);
    pwm_init (PWM_R1, 17000, 0);
    gpio_init(DIR_L1, GPO, 1, GPO_PUSH_PULL);
    pwm_init (PWM_L1, 17000, 0);
}
/****************************************************************************************************
//  @brief      后轮双电机差速控制函数
//  @param      motor_id            电机ID：REAR_LEFT_MOTOR(0)/REAR_RIGHT_MOTOR(1)
//  @param      motor_duty_percent  目标占空比百分比：-100 ~ 100
//                                  正负代表方向，绝对值代表速度
//  @note       内部自动换算为 PWM 原始值，并带缓变输出
****************************************************************************************************/
void REAR_MOTOR_Ctrl(uint8_t motor_id, int16 motor_duty_percent)
{
    int16 target_percent = (int16)IntClip(motor_duty_percent, -30, 30);
    int16 target_pwm = (int16)((float)target_percent * (float)PWM_DUTY_MAX / 100.0f);

    int16 *current_pwm = 0;

    if(motor_id == REAR_LEFT_MOTOR)
    {
        current_pwm = &rear_left_current_pwm;
    }
    else if(motor_id == REAR_RIGHT_MOTOR)
    {
        current_pwm = &rear_right_current_pwm;
    }
    else
    {
        return;
    }

    int16 step = 100;

    if(target_pwm < *current_pwm)
    {
        int16 diff = *current_pwm - target_pwm;
        *current_pwm -= (diff > step) ? step : diff;
    }
    else if(target_pwm > *current_pwm)
    {
        int16 diff = target_pwm - *current_pwm;
        *current_pwm += (diff > step) ? step : diff;
    }

    if(motor_id == REAR_LEFT_MOTOR)
    {
        if(*current_pwm >= 0)
        {
            gpio_set_level(DIR_L1, 0);
            pwm_set_duty(PWM_L1, (uint32)(*current_pwm));
        }
        else
        {
            gpio_set_level(DIR_L1, 1);
            pwm_set_duty(PWM_L1, (uint32)(-(*current_pwm)));
        }
    }
    else if(motor_id == REAR_RIGHT_MOTOR)
    {
        if(*current_pwm >= 0)
        {
            gpio_set_level(DIR_R1, 1);
            pwm_set_duty(PWM_R1, (uint32)(*current_pwm));
        }
        else
        {
            gpio_set_level(DIR_R1, 0);
            pwm_set_duty(PWM_R1, (uint32)(-(*current_pwm)));
        }
    }
}


/****************************************************************************************************
//  @brief      后轮双电机速度比例控制
//  @param      left_speed_ratio    左后轮速度比例：-1.0 ~ 1.0
//  @param      right_speed_ratio   右后轮速度比例：-1.0 ~ 1.0
//  @note       比例会先限幅，再转换为百分比给 REAR_MOTOR_Ctrl
****************************************************************************************************/
void REAR_MOTOR_Set_Speed(float left_speed_ratio, float right_speed_ratio)
{
    // 1) 比例限幅
    left_speed_ratio = FloatClip(left_speed_ratio, -1.0f, 1.0f);
    right_speed_ratio = FloatClip(right_speed_ratio, -1.0f, 1.0f);

    // 2) 比例 -> 百分比
    int16 left_percent = (int16)(left_speed_ratio * 100.0f);
    int16 right_percent = (int16)(right_speed_ratio * 100.0f);

    // 3) 调用底层控制
    REAR_MOTOR_Ctrl(REAR_LEFT_MOTOR, left_percent);
    REAR_MOTOR_Ctrl(REAR_RIGHT_MOTOR, right_percent);
}


void Encoder_Get()
{
    Encoder1 = -encoder_get_count(ENCODER_1_TIM );                         // 采集对应编码器数据
    encoder_clear_count(ENCODER_1_TIM );                                  // 清除对应计数
    Encoder2 = encoder_get_count(ENCODER_2_TIM );                         // 采集对应编码器数据
    encoder_clear_count(ENCODER_2_TIM );

}

// 舵机初始化
void SERVO_Init(void)
{
    pwm_init(SERVO_MOTOR_PWM, SERVO_MOTOR_FREQ, (uint32)SERVO_MOTOR_DUTY(SERVO_MOTOR_MID));// 引脚，舵机频率，占空比
}

// 舵机驱动测试
void Servo_SetTest(int16 angle)
{
    pwm_set_duty(SERVO_MOTOR_PWM, (uint32)SERVO_MOTOR_DUTY(angle));
}

// 舵机驱动
void Servo_Set(int16 angle)
{
    // 舵机限幅
    if(angle > SERVO_MOTOR_LMAX) {angle = SERVO_MOTOR_LMAX;}
    if(angle < SERVO_MOTOR_RMAX) {angle = SERVO_MOTOR_RMAX;}

    pwm_set_duty(SERVO_MOTOR_PWM, (uint32)SERVO_MOTOR_DUTY(angle));
}

// 蜂鸣器初始化
void Buzzer_Init()
{
    gpio_init(BUZZER_PIN, GPO, 0, GPO_PUSH_PULL);
}

// 蜂鸣器自检函数
void Buzzer_Check(int time)
{
    gpio_set_level(BUZZER_PIN, 1);
    system_delay_ms(time);
    gpio_set_level(BUZZER_PIN, 0);
}

// 按键初始化
void KEY_Init()
{
    gpio_init(LED1, GPO,GPIO_HIGH, GPO_PUSH_PULL);// 初始化  LED1输出 默认高电平 推挽输出模式
    gpio_init(LED2, GPO,GPIO_HIGH, GPO_PUSH_PULL);// 初始化  LED2输出 默认高电平 推挽输出模式
   // gpio_init(LED3, GPO,GPIO_HIGH, GPO_PUSH_PULL);// 初始化  LED3输出 默认高电平 推挽输出模式
   // gpio_init(LED4, GPO,GPIO_HIGH, GPO_PUSH_PULL);// 初始化  LED4输出 默认高电平 推挽输出模式

    gpio_init(KEY1, GPI, GPIO_HIGH, GPI_PULL_UP);// 初始化  KEY1输入 默认高电平 上拉输入
    gpio_init(KEY2, GPI, GPIO_HIGH, GPI_PULL_UP);// 初始化  KEY2输入 默认高电平 上拉输入
    gpio_init(KEY3, GPI, GPIO_HIGH, GPI_PULL_UP);// 初始化  KEY3输入 默认高电平 上拉输入
    gpio_init(KEY4, GPI, GPIO_HIGH, GPI_PULL_UP);// 初始化  KEY4输入 默认高电平 上拉输入


    gpio_init(SWITCH1, GPI,GPIO_HIGH, GPI_FLOATING_IN);// 初始化  SWITCH1输出 默认高电平 浮空输入
    gpio_init(SWITCH2, GPI,GPIO_HIGH, GPI_FLOATING_IN);// 初始化  SWITCH2输出 默认高电平 浮空输入

}


void System_Time_Count()
{
    System_Time += 0.005;
}

void LED_Buzzer_Flag_Ctrl(gpio_pin_enum pin)
{
    switch(pin)
    {
        case LED1      : LED_Buzzer_Flag = 1; break;
        case LED2      : LED_Buzzer_Flag = 2; break;
        //case LED3      : LED_Buzzer_Flag = 3; break;
        //case LED4      : LED_Buzzer_Flag = 4; break;
        case BUZZER_PIN: LED_Buzzer_Flag = 5; break;
        default: break;
    }
}

void LED_Buzzer_Ctrl()
{
    switch (LED_Buzzer_Flag)
    {
        case 1: gpio_set_level(LED1, 0); system_delay_ms(500); gpio_set_level(LED1, 1); LED_Buzzer_Flag = 0; break;
        case 2: gpio_set_level(LED2, 0); system_delay_ms(500); gpio_set_level(LED2, 1); LED_Buzzer_Flag = 0; break;
        //case 3: gpio_set_level(LED3, 0); system_delay_ms(500); gpio_set_level(LED3, 1); LED_Buzzer_Flag = 0; break;
        //case 4: gpio_set_level(LED4, 0); system_delay_ms(500); gpio_set_level(LED4, 1); LED_Buzzer_Flag = 0; break;
        case 5: Buzzer_Check(100); LED_Buzzer_Flag = 0; break;
        default: break;
    }
}
