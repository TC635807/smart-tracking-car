/**
  ******************************************************************************
  * @file    bsp_uart.h
  * @brief   USART1 调试串口：命令接收 + 编码器/轮速上报
  * @note    USART1 (PA9-TX / PA10-RX) 由 CubeMX 初始化为 115200-8-N-1，
  *          接收中断优先级 5（与 USART3 相同）。
  *          中断只把字节搬进环形缓冲，命令在任务里用 Debug_Uart_Process() 解析；
  *          命令表见 bsp_uart.c 文件头。
  ******************************************************************************
  */

#ifndef __BSP_UART_H
#define __BSP_UART_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* 命令扫描周期（ms），串口任务按这个周期调用 Debug_Uart_Process() */
#define UART_CMD_SCAN_PERIOD_MS         10u

/* 编码器/轮速/VOFA+ 波形上报周期（ms），由串口任务分频调用（50ms = 20Hz） */
#define UART_ENCODER_REPORT_PERIOD_MS   50u

/* 发送缓冲区大小与单次发送超时（ms） */
#define UART_TX_BUF_SIZE                320u
#define UART_TX_TIMEOUT_MS              50u

/* 接收环形缓冲大小（字节），必须是 2 的幂 */
#define UART_RX_BUF_SIZE                256u

/* 单条命令最大长度（不含 '\0'），超长整行丢弃 */
#define UART_CMD_MAX_LEN                64u

/**
  * @brief  调试串口初始化（创建发送互斥量并开启接收中断）
  * @note   必须在 MX_USART1_UART_Init() 之后、FreeRTOS 调度器启动之前调用。
  */
void Debug_Uart_Init(void);

/**
  * @brief  取出接收缓冲里的字节并执行完整命令
  * @note   需按 UART_CMD_SCAN_PERIOD_MS 周期调用（串口任务里）
  */
void Debug_Uart_Process(void);

/**
  * @brief  按上报开关输出一行编码器/轮速 + 一行底盘状态
  * @note   由串口任务分频调用；开关用命令 "R 0" / "R 1" 控制
  */
void Debug_Uart_ReportPeriodic(void);

/**
  * @brief  立即输出一行底盘状态（命令 Q）
  */
void Debug_Uart_ReportStatus(void);

/**
  * @brief  通过 USART1 发送字符串
  * @param  str 以 '\0' 结尾的字符串
  */
void Debug_SendString(const char *str);

/**
  * @brief  格式化并通过 USART1 发送（线程安全，支持 %d %ld %.3f 等格式）
  * @param  fmt 格式字符串
  * @retval 实际发送的字节数，失败返回 -1
  */
int Debug_Printf(const char *fmt, ...);

#ifdef __cplusplus
}
#endif

#endif /* __BSP_UART_H */
