/*
 * global_data.c
 *
 *  Created on: 2026年4月5日
 *      Author: s
 */

#include "zf_common_headfile.h"

// 【修改点】在这里定义跨核共享变量
#pragma section all "cpu_common"  // 这一句告诉编译器：下面的变量放在共享内存(LMU)
volatile Host_Cmd host_cmd ;
volatile float Z_360 ;
volatile uint8 frame_ok ;
#pragma section all restore       // 恢复默认设置
