/*
 * Uart_CRC.h
 *
 * Created on: 2026年3月24日
 * Author: Gemini (Fixed version)
 */

#ifndef UART_CRC_H_
#define UART_CRC_H_

#include "zf_common_headfile.h"

/* =========================================================
 * 通信协议宏定义 (需与发送端严格对应)
 * ========================================================= */
#define UART_COMM_PORT            (UART_2)         // 串口号，根据实际修改
#define UART_COMM_FRAME_LEN       8                // 固定帧长 8 字节
#define UART_COMM_FRAME_HEAD      0x41             // 帧头 'A'
#define UART_COMM_FRAME_MID       0x42             // 分隔符 'B'
#define UART_COMM_FRAME_TAIL      0x43             // 帧尾 'C'

#define UART_COMM_SPEED_SCALE     100.0f           // 速度缩放比例 (0.5 -> 50)
#define UART_COMM_ANGLE_SCALE     100.0f           // 角度缩放比例 (30.0 -> 3000)

#define UART_COMM_RX_FIFO_SIZE    128              // 接收 FIFO 大小
#define UART_COMM_PARSE_BUF_SIZE  64               // 解析缓冲区大小

/* =========================================================
 * 数据结构定义
 * ========================================================= */
typedef struct
{
    float target_speed;    // 解析后的目标速度
    float target_yaw_deg;  // 解析后的目标角度
    uint8 cmd_valid;       // 指令有效标志位
} host_command_t;

/* =========================================================
 * 外部变量声明
 * ========================================================= */

extern fifo_struct uart_comm_rx_fifo;

/* =========================================================
 * 函数接口声明
 * ========================================================= */

/**
 * @brief 初始化串口通信模块
 */
void uart_comm_init(void);

/**
 * @brief 轮询方式读取串口数据到 FIFO (非中断模式使用)
 */
void uart_comm_poll_rx_to_fifo(void);

/**
 * @brief 接收中断回调函数中使用，压入单个字节
 */
void uart_comm_push_rx_byte(uint8 ch);

/**
 * @brief 核心解析函数：从 FIFO 提取并解析完整数据帧
 * @return uint8 1:成功解析一帧, 0:未解析到有效帧
 */
uint8 uart_comm_process_frame(void);

/**
 * @brief 发送原始整数数据帧
 */
void uart_comm_send_frame_raw(uint16 speed_raw, int16 angle_raw);

/**
 * @brief 发送浮点数据帧 (自动进行缩放转换)
 */
void uart_comm_send_frame_float(float speed, float angle_deg);

/**
 * @brief CRC8 计算函数 (Poly: 0x07)
 */
uint8 uart_comm_crc8(const uint8 *data, uint8 len);

#endif /* UART_CRC_H_ */
