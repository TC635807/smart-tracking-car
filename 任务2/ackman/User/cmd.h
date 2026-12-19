/**
  ******************************************************************************
  * @file    cmd.h
  * @brief   串口 / 蓝牙共用命令解析层
  * @note    命令文本与回显走哪个口由 Cmd_Source 决定：
  *            - CMD_SRC_UART1 : USART1 调试口（PA9/PA10，115200）
  *            - CMD_SRC_BT    : USART3 蓝牙口（PB10/PB11，9600）
  *
  *          命令表（大小写不敏感，参数空格分隔）：
  *            P <L> [R]   开环占空比 -100~100 (%)
  *            U <us>      舵机脉宽 800~2200
  *            A <deg>     舵机角度 ±max_angle
  *            V <m/s>     闭环目标线速度 -1.0~1.0
  *            W <rad/s>   闭环目标角速度 -5.0~5.0
  *            C           恢复自动（电机闭环 + 舵机跟逆解）
  *            S           停车
  *            Q           立即上报底盘状态
  *            M <position|incremental>  统一切换双轮算法，RAM生效
  *            K           读取左右轮 kp/ki/kd和PID模式
  *            K <L|R|B> <kp> <ki> <kd>  在线调参，0~1000，RAM生效，重启恢复默认
  *            J <v> <w>   键盘/摇杆闭环控制，无需单字节遥控解锁
  *            D           输出 PID 结构体数据
  *            R <0|1>     周期上报开关（USART1）
  *            T <0|1>     PID 遥测帧开关（仅蓝牙口）
  *            H           帮助
  ******************************************************************************
  */

#ifndef __CMD_H
#define __CMD_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

typedef enum
{
  CMD_SRC_UART1 = 0,   /* USART1 调试口 */
  CMD_SRC_BT           /* USART3 蓝牙口 */
} Cmd_Source;

/**
  * @brief  执行一条命令文本（不含结尾的 '\r' / '\n'）
  * @note   line 会被局部游标分词就地修改，调用方需保证是可写缓冲
  */
void Cmd_ExecLine(Cmd_Source src, char *line);

/**
  * @brief  按命令来源输出一段回显
  */
void Cmd_Printf(Cmd_Source src, const char *fmt, ...);

/**
  * @brief  输出一行底盘状态（命令 Q / 周期上报共用）
  */
void Cmd_ReportStatus(Cmd_Source src);

/**
  * @brief  周期上报（USART1 的 ENC + CHS）是否打开
  */
uint8_t Cmd_ReportEnabled(void);

/**
  * @brief  蓝牙 PID 遥测帧是否打开
  */
uint8_t Cmd_TelemetryEnabled(void);

#ifdef __cplusplus
}
#endif

#endif /* __CMD_H */
