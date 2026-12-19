/**
  ******************************************************************************
  * @file    bsp_bluetooth.h
  * @brief   蓝牙串口驱动（USART3 / PB10-TX / PB11-RX / 9600-8-N-1）
  * @note    模块：WHEELTEC 蓝牙模块（JDY-33 方案）。协议分两层：
  *            1) 单字节遥控（与例程一致）
  *               0x41 前进   0x42 后退   0x43 左转   0x44 右转
  *               0x45 左前   0x46 右前   0x47 左后   0x48 右后
  *               0x5A 停止
  *            2) 以 '!' 开头的 ASCII 命令，例如 "!P 30\r\n"、"!V 0.3\r\n"、
  *               "!U 1500\r\n"、"!Q\r\n"、"!D\r\n"、"!T 1\r\n"。
  *               命令含义见 User/cmd.h（与 USART1 调试口完全一致）。
  *
  *           PID 遥测帧（!T 1 打开，默认 100ms 一帧，二进制小端）：
  *             AA 55 | type=0x01 | len=24 | 12 x int16 | XOR
  *             通道0: 目标rpm, 实测rpm, out*100, pout*100, iout*100, dout*100
  *             通道1: 同上
  *             XOR = type ^ len ^ payload 所有字节
  ******************************************************************************
  */

#ifndef __BSP_BLUETOOTH_H
#define __BSP_BLUETOOTH_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "usart.h"

/* 接收环形缓冲大小（字节），必须是 2 的幂 */
#define BT_RX_BUF_SIZE          256u

/* 发送超时（ms） */
#define BT_TX_TIMEOUT_MS        50u

/* 命令最大长度（不含 '!' 和换行） */
#define BT_CMD_MAX_LEN          64u

/* 单字节遥控无帧头：等待一段串口空闲后再确认，防止模块状态文字中的 A~H 被执行。
 * 30 ms 大于 9600 波特率下状态字符串的字节间隔，小于上位机 40 ms 重发间隔。 */
#define BT_REMOTE_BURST_GAP_MS  30u
#define BT_STATUS_MAX_LEN       80u

/* 遥控速度/角速度 */
#define BT_REMOTE_SPEED_MPS     0.30f
#define BT_REMOTE_YAW_RADS      1.00f

/* PID 遥测帧周期（ms） */
#define BT_TELEMETRY_PERIOD_MS  100u

/* 默认名称常量；当前启动流程不申请改名，模块保留已保存的名称。 */
#define BT_DEFAULT_NAME         "ackman"

/* 名称长度上限与 AT 时序（模块上电后要等一会儿才响应 AT，给足 800ms）
 * 模块是 WHEELTEC 蓝牙（JDY-33 方案），出厂 SPP 名 WHEELTEC、BLE 名 WHEELTEC-IOS。
 * 改名指令都不带 '='：
 *   SPP 名称：AT+NAME<名称>   （安卓搜到的经典蓝牙名）
 *   BLE 名称：AT+NAMB<名称>   （iPhone 只能搜到 BLE，手册原文就是 NAMB）
 * 改完发 AT+RESET 模块自己复位，名字立即生效，不用手动断电。 */
#define BT_NAME_MAX_LEN         18u
#define BT_AT_BOOT_DELAY_MS     800u
#define BT_AT_REPLY_DELAY_MS    100u
#define BT_AT_REPLY_WAIT_MS     500u
#define BT_AT_RESET_WAIT_MS     600u

/* 遥测帧常量 */
#define BT_TELEM_HEAD0          0xAAu
#define BT_TELEM_HEAD1          0x55u
#define BT_TELEM_TYPE_PID       0x01u
#define BT_TELEM_PID_LEN        24u

/**
  * @brief  初始化蓝牙串口并把收发状态清零，随后开启接收中断
  * @note   必须在 MX_USART3_UART_Init() 之后调用
  */
void Bluetooth_Init(void);

/* OLED读取缓存名称（查询失败为Unknown）及连接状态；名称只读查询，不自动改名。
 * 状态来自模块CONNECTED/DISCONNECTED通知，收到真实命令亦可确认已连接。
 * 未接模块STATE引脚时，完全静默的链路丢失不能仅靠这些通知立即检测。 */
const char *Bluetooth_Name(void);
uint8_t Bluetooth_Connected(void);

/**
  * @brief  设置蓝牙模块名称（SPP: AT+NAME<name>，BLE: AT+NAMB<name>）
  * @note   在 init() 里调用，但只登记名称：不延时、不碰串口、不申请互斥量，
  *         不会拖慢启动。真正的 AT 指令由蓝牙任务在调度器启动后发送一次，
  *         发完自动 AT+RESET 让名字立即生效。名称超过 BT_NAME_MAX_LEN 会被截断。
  */
void Bluetooth_SetName(const char *name);

/**
  * @brief  立即改名：SPP 用 AT+NAME、BLE 用 AT+NAMB，都发一遍（运行中调试用）
  * @param  reply      收到的模块回显，可为 NULL
  * @param  reply_size 回显缓冲大小
  * @retval 1 = 模块有回复，0 = 超时无回复
  */
uint8_t Bluetooth_AtSetName(const char *name, char *reply, uint16_t reply_size);

/**
  * @brief  让模块复位（AT+RESET），改名后调用可立即生效，无需手动断电
  */
void Bluetooth_Reset(void);

/**
  * @brief  处理接收缓冲里的字节：单字节遥控 + '!' 开头的 ASCII 命令
  * @note   由蓝牙任务周期调用（10ms）
  */
void Bluetooth_Process(void);

/**
  * @brief  按 BT_TELEMETRY_PERIOD_MS 周期发送 PID 遥测帧（!T 1 打开后）
  */
void Bluetooth_TelemetryTick(void);

/**
  * @brief  环形缓冲里还有多少字节没被读走
  */
uint16_t Bluetooth_Available(void);

/**
  * @brief  从环形缓冲读一个字节
  * @retval 0~255 表示读到的数据，-1 表示缓冲为空
  */
int Bluetooth_ReadByte(void);

/**
  * @brief  通过蓝牙串口发送一段数据（任务上下文中调用）
  */
void Bluetooth_Send(const uint8_t *data, uint16_t len);

/**
  * @brief  通过蓝牙串口发送字符串
  */
void Bluetooth_SendString(const char *str);

/**
  * @brief  格式化并通过蓝牙串口发送（命令回显用）
  */
void Bluetooth_Printf(const char *fmt, ...);

/**
  * @brief  蓝牙接收完成回调（由 bsp_uart.c 中的 HAL 回调分发，中断上下文）
  * @param  huart 触发中断的串口句柄，非 USART3 时直接返回
  */
void Bluetooth_RxCallback(UART_HandleTypeDef *huart);

/**
  * @brief  蓝牙串口错误回调（由 bsp_uart.c 中的 HAL 回调分发，中断上下文）
  * @param  huart 触发中断的串口句柄，非 USART3 时直接返回
  */
void Bluetooth_ErrorCallback(UART_HandleTypeDef *huart);

#ifdef __cplusplus
}
#endif

#endif /* __BSP_BLUETOOTH_H */
