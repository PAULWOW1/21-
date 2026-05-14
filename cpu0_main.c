/*********************************************************************************************************************
* TC264 Opensourec Library 即（TC264 开源库）是一个基于官方 SDK 接口的第三方开源库
* Copyright (c) 2022 SEEKFREE 逐飞科技
*
* 本文件是 TC264 开源库的一部分
*
* TC264 开源库 是免费软件
* 您可以根据自由软件基金会发布的 GPL（GNU General Public License，即 GNU通用公共许可证）的条款
* 即 GPL 的第3版（即 GPL3.0）或（您选择的）任何后来的版本，重新发布和/或修改它
*
* 本开源库的发布是希望它能发挥作用，但并未对其作任何的保证
* 甚至没有隐含的适销性或适合特定用途的保证
* 更多细节请参见 GPL
*
* 您应该在收到本开源库的同时收到一份 GPL 的副本
* 如果没有，请参阅<https://www.gnu.org/licenses/>
*
* 额外注明：
* 本开源库使用 GPL3.0 开源许可证协议 以上许可申明为译文版本
* 许可申明英文版在 libraries/doc 文件夹下的 GPL3_permission_statement.txt 文件中
* 许可证副本在 libraries 文件夹下 即该文件夹下的 LICENSE 文件
* 欢迎各位使用并传播本程序 但修改内容时必须保留逐飞科技的版权声明（即本声明）
*
* 文件名称          cpu0_main
* 公司名称          成都逐飞科技有限公司
* 版本信息          查看 libraries/doc 文件夹内 version 文件 版本说明
* 开发环境          ADS v1.10.2
* 适用平台          TC264D
* 店铺链接          https://seekfree.taobao.com/
*
* 修改记录
* 日期              作者                备注
* 2022-09-15       pudding            first version
*
********************************************************************************************************************/
#include "zf_common_headfile.h"
#pragma section all "cpu0_dsram"
// 将本语句与#pragma section all restore语句之间的全局变量都放在CPU0的RAM中

// 本例程是开源库空工程 可用作移植或者测试各类内外设
// 本例程是开源库空工程 可用作移植或者测试各类内外设
// 本例程是开源库空工程 可用作移植或者测试各类内外设

// **************************** 代码区域 ****************************


float man=0;

int core0_main(void)
{
    clock_init();                   // 获取时钟频率<务必保留>
    debug_init();                   // 初始化默认调试串口
    // 此处编写用户代码 例如外设初始化代码等
    system_delay_ms(250);

    CPU0_Base_Init();
    FourWS_Param_Init();
    system_delay_ms(500);

    CPU0_Uart_Init();
    CPU0_Ctrl_Init();
    system_delay_ms(500);

    // 此处编写用户代码 例如外设初始化代码等
    cpu_wait_event_ready();         // 等待所有核心初始化完毕
    system_delay_ms(1500);
   // man=Z_360;
    while (TRUE)
    {

        // if(frame_ok==1){
           // printf ("%.2f,%.2f \r\n",host_cmd.target_speed,host_cmd.target_yaw_deg);
            // 在计算 CRC 之前或之后添加
            //printf("crc_data[0] value: 0x%02X\r\n,0x%02X\r\n,0x%02X\r\n,0x%02X\r\n", crc_data_1[0],crc_data_1[1],crc_data_1[2],crc_data_1[3]);

        // }
        // printf("man");

    //    Host_Cmd_Sim_Task();
      //  Host_Cmd_Sim_Avoid_Task();
        //Servo_Set(100);
       // printf("z=%.2f\r\n",Z_360);
//        gpio_set_level(DIR_R1, 0);
//        pwm_set_duty(PWM_R1,1000);
//
//        REAR_MOTOR_Ctrl(0,15);
//        REAR_MOTOR_Ctrl(1,15);


//        REAR_MOTOR_Ctrl(REAR_LEFT_MOTOR, 10);
//        REAR_MOTOR_Ctrl(REAR_RIGHT_MOTOR, 10);
        //
        //
        //            REAR_MOTOR_Ctrl(REAR_LEFT_MOTOR,10 );
        //           system_delay_ms(1000);
//                       host_cmd.cmd_valid = 1;
//                       host_cmd.target_speed = 0.5f;
//                      host_cmd.target_yaw_deg =Z_360 ;
//                      system_delay_ms(1000);
//                      host_cmd.target_yaw_deg =Z_360 + 90;
              //         printf ("%.2f,%.2f \r\n",right_wheel_speed,left_wheel_speed);

        //  printf("ENCODER_1 :%d .ENCODER_3 :%d .\r\n ",Encoder1,Encoder2);
        //                      key_scanner();
        //                     Host_Cmd_Simulate();
        //                     system_delay_ms(1000);
        //  printf("actual_speed = %f,host_cmd.cmd_valid = %d,target= %.2f PID_MOTOR.output = %f",actual_speed,host_cmd.cmd_valid,host_cmd.target_speed,PID_MOTOR.output);
    }
}

#pragma section all restore
// **************************** 代码区域 ****************************
