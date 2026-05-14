/*
 * Common_peripherals.h
 *
 *  Created on: 2026年3月12日
 *      Author: 22051
 */

#ifndef CODE_COMMON_PERIPHERALS_H_
#define CODE_COMMON_PERIPHERALS_H_



//===================================================宏定义BEG===================================================
#define REAR_LEFT_MOTOR    0  // 左后轮电机ID
#define REAR_RIGHT_MOTOR   1   // 右后轮电机ID

#define WIRELESS_UART_ENABLE     (0)                         // 0: 不启用无线串口  1: 启用无线串口
#define WIFI_UART_ENABLE         (0)                         // 0: 不启用WIFI串口  1: 启用WIFI串口  遥控器、无线串口、WIFI串口只能启用一个
#define MOTOR_LOOP_ENABLE        (0)                         // 0: 开环控制        1: 闭环PID控制

#define IPS200_TYPE     (IPS200_TYPE_SPI)
// 双排排针 MCU 并口两寸屏 这里宏定义填写 IPS200_TYPE_PARALLEL8
// 单排排针 SPI 两寸屏     这里宏定义填写 IPS200_TYPE_SPI

#define BUZZER_PIN              (P33_10)                     // 蜂鸣器控制引脚

#define LED1                    (P20_9)                      // LED1 控制引脚
#define LED2                    (P20_8)                      // LED2 控制引脚
//#define LED3                    (P21_5)                      // LED3 控制引脚
//#define LED4                    (P21_4)                      // LED4 控制引脚

#define KEY1                    (P20_6)                      // 按键1 控制引脚
#define KEY2                    (P20_7)                      // 按键2 控制引脚
#define KEY3                    (P11_2)                      // 按键3 控制引脚
#define KEY4                    (P11_3)                      // 按键4 控制引脚

#define SWITCH1                 (P33_11)                     // 开关1 控制引脚
#define SWITCH2                 (P33_12 )                     // 开关2 控制引脚

#define PWM_CHANGE_MAX      1000
#define MAX_DUTY            50


#define ENCODER_1_TIM           TIM4_ENCODER
#define ENCODER_1_A         TIM4_ENCODER_CH1_P02_8
#define ENCODER_1_B         TIM4_ENCODER_CH2_P00_9
#define ENCODER_2_TIM           (TIM2_ENCODER)
#define ENCODER_2_A         (TIM2_ENCODER_CH1_P33_7)
#define ENCODER_2_B         (TIM2_ENCODER_CH2_P33_6)

//学习板有刷电机2
//#define DIR_R1              (P02_4) //损坏
//#define PWM_R1              (ATOM0_CH5_P02_5)
//#define DIR_L1              (P02_6)
//#define PWM_L1              (ATOM0_CH7_P02_7)

//新主板有刷
#define DIR_R1              (P21_2)
#define PWM_R1              (ATOM0_CH1_P21_3)
#define DIR_L1              (P21_4)
#define PWM_L1              (ATOM0_CH3_P21_5)

//学习板无刷驱动1
//#define DIR_R1              (P33_6)
//#define PWM_R1              (ATOM0_CH1_P33_7)
//#define DIR_L1              (P02_4)
//#define PWM_L1              (ATOM0_CH3_P02_5)



#define SERVO_MOTOR_PWM             (ATOM1_CH1_P33_9)        // 定义主板上舵机对应引脚
#define SERVO_MOTOR_FREQ            (50)                    // 定义主板上舵机频率  请务必注意范围 50-300

#define SERVO_MOTOR_RMAX            (75)
#define SERVO_MOTOR_MID             (93.65)                 //93.75左  94左  93.5右 93.625右 93.68左
#define SERVO_MOTOR_LMAX            (109)

#define SERVO_MOTOR_RMIN_DUTY       (SERVO_MOTOR_DUTY(SERVO_MOTOR_RMAX))     // 右，定义主板上舵机活动范围 占空比
#define SERVO_MOTOR_MID_DUTY        (SERVO_MOTOR_DUTY(SERVO_MOTOR_MID))      // 中值 占空比
#define SERVO_MOTOR_LMIN_DUTY       (SERVO_MOTOR_DUTY(SERVO_MOTOR_LMAX))     // 左，定义主板上舵机活动范围 占空比
#define SERVO_MOTOR_DUTY(x)         ((float)PWM_DUTY_MAX/(1000.0/(float)SERVO_MOTOR_FREQ)*(0.5+(float)(x)/90.0))
//===================================================宏定义END===================================================


//===================================================全局变量BEG===================================================
extern int16 Encoder1;
extern int16 Encoder2;     // 编码器计数值
extern int16 Servo_Angle;                                      // 舵机角度
extern float System_Time;                                      // 系统时间
extern uint8 LED_Buzzer_Flag;                                  // 标志
//===================================================全局变量END===================================================


//===================================================函数声明BEG===================================================
void CPU0_Base_Init(void);                                         // CPU0 初始化
void CPU0_Ctrl_Init(void);
void CPU0_Uart_Init(void);
void CPU1_Init(void);                                          // CPU1 初始化
void ips200_Init(void);                                        // 屏幕初始化
void Oscilloscope_Init(uint8 Channel_Num);                     // 无线串口初始化
void MOTOR_Init(void);                                         // 电机初始化
int IntClip(int x, int low, int up);
void REAR_MOTOR_Ctrl(uint8_t motor_id, int16 MOTOR_PWM);
void REAR_MOTOR_Set_Speed(float left_speed_ratio, float right_speed_ratio);
void Encoder_Get(void);                                        // 编码器读取
void SERVO_Init(void);                                         // 舵机初始化
void Servo_SetTest(int16 angle);                               // 舵机驱动，用于调试
void Servo_Set(int16 angle);                                   // 舵机驱动
void Buzzer_Init(void);                                        // 蜂鸣器初始化
void Buzzer_Check(int time);                                   // 蜂鸣器自检函数
void KEY_Init(void);                                           // 按键初始化
void System_Time_Count(void);                                  // 系统时间计时
void LED_Buzzer_Flag_Ctrl(gpio_pin_enum pin);                  // LED、蜂鸣器控制
void LED_Buzzer_Ctrl(void);                                    // LED、蜂鸣器控制
//===================================================函数声明END===================================================




#endif /* CODE_COMMON_PERIPHERALS_H_ */
