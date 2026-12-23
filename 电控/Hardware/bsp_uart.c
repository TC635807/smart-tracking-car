/**
  ******************************************************************************
  * @file    bsp_uart.c
  * @brief   USART1 调试串口：命令接收 + 编码器/轮速上报
  * @note    中断只把字节搬进环形缓冲；命令解析在 Cmd_ExecLine()（User/cmd.c），
  *          与蓝牙口共用同一套命令。
  *          本文件同时是 USART1 / USART3 两个 HAL 回调的统一入口。
  ******************************************************************************
  */

#include "headfile.h"
#include "cmd.h"
#include "usart.h"
#include "cmsis_os.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

/* ============================ 内部变量 ============================ */
/* 接收环形缓冲（中断写 head，任务读 tail） */
static uint8_t  s_rx_byte;
static uint8_t  s_rx_buf[UART_RX_BUF_SIZE];
static volatile uint16_t s_rx_head;
static volatile uint16_t s_rx_tail;

/* 命令行组装缓冲 */
static char     s_cmd[UART_CMD_MAX_LEN];
static uint16_t s_cmd_len;

/* 发送互斥量：避免多个任务同时格式化 / 发送导致输出交错 */
static osMutexId_t s_tx_mutex = NULL;
static char s_tx_buf[UART_TX_BUF_SIZE];

/* ============================ 发送 ============================ */
static void debug_tx_lock(void)
{
  if (s_tx_mutex != NULL)
  {
    (void)osMutexAcquire(s_tx_mutex, osWaitForever);
  }
}

static void debug_tx_unlock(void)
{
  if (s_tx_mutex != NULL)
  {
    (void)osMutexRelease(s_tx_mutex);
  }
}

void Debug_SendString(const char *str)
{
  size_t len;

  if (str == NULL)
  {
    return;
  }

  len = strlen(str);
  if (len == 0u)
  {
    return;
  }

  debug_tx_lock();
  (void)HAL_UART_Transmit(&huart1, (uint8_t *)str, (uint16_t)len, UART_TX_TIMEOUT_MS);
  debug_tx_unlock();
}

int Debug_Printf(const char *fmt, ...)
{
  va_list ap;
  int len;

  if (fmt == NULL)
  {
    return -1;
  }

  debug_tx_lock();

  va_start(ap, fmt);
  len = vsnprintf(s_tx_buf, sizeof(s_tx_buf), fmt, ap);
  va_end(ap);

  if (len < 0)
  {
    debug_tx_unlock();
    return -1;
  }
  if (len >= (int)sizeof(s_tx_buf))
  {
    len = (int)sizeof(s_tx_buf) - 1;
  }

  if (HAL_UART_Transmit(&huart1, (uint8_t *)s_tx_buf, (uint16_t)len, UART_TX_TIMEOUT_MS) != HAL_OK)
  {
    debug_tx_unlock();
    return -1;
  }

  debug_tx_unlock();
  return len;
}

/* ============================ 接收 ============================ */
static void uart_rx_isr(void)
{
  uint16_t next;

  /* 写入环形缓冲；缓冲满时丢弃新字节，避免覆盖未读数据 */
  next = (uint16_t)((s_rx_head + 1u) % UART_RX_BUF_SIZE);
  if (next != s_rx_tail)
  {
    s_rx_buf[s_rx_head] = s_rx_byte;
    s_rx_head = next;
  }

  /* 重新开启下一字节接收 */
  (void)HAL_UART_Receive_IT(&huart1, &s_rx_byte, 1u);
}

static int uart_read_byte(void)
{
  int byte;

  if (s_rx_head == s_rx_tail)
  {
    return -1;
  }

  byte = (int)s_rx_buf[s_rx_tail];
  s_rx_tail = (uint16_t)((s_rx_tail + 1u) % UART_RX_BUF_SIZE);
  return byte;
}

void Debug_Uart_Init(void)
{
  if (s_tx_mutex == NULL)
  {
    s_tx_mutex = osMutexNew(NULL);
  }

  s_rx_head = 0u;
  s_rx_tail = 0u;
  s_cmd_len = 0u;

  /* 启动单字节中断接收，之后每收一个字节都会进 HAL_UART_RxCpltCallback */
  (void)HAL_UART_Receive_IT(&huart1, &s_rx_byte, 1u);
}

void Debug_Uart_Process(void)
{
  int ch;

  while ((ch = uart_read_byte()) >= 0)
  {
    if ((ch == '\r') || (ch == '\n'))
    {
      if (s_cmd_len > 0u)
      {
        char *line = s_cmd;
        s_cmd[s_cmd_len] = '\0';
        s_cmd_len = 0u;
        /* 兼容与蓝牙口一致的 '!' 前缀，使 USB 和蓝牙文本指令完全通用 */
        if (line[0] == '!')
        {
          line++;
        }
        if (line[0] != '\0')
        {
          Cmd_ExecLine(CMD_SRC_UART1, line);
        }
      }
    }
    else if (s_cmd_len < (UART_CMD_MAX_LEN - 1u))
    {
      s_cmd[s_cmd_len] = (char)ch;
      s_cmd_len++;
    }
    else
    {
      /* 超长丢弃整行，等下一个换行重新开始 */
      s_cmd_len = 0u;
    }
  }
}

/* ============================ 上报 ============================ */
void Debug_Uart_ReportStatus(void)
{
  Cmd_ReportStatus(CMD_SRC_UART1);
}

void Debug_Uart_ReportPeriodic(void)
{
  uint8_t mode = Cmd_ReportEnabled();

  if (mode == 0u)
  {
    return;
  }

  /* 模式 3：100Hz 测速毛刺实验高速遥测帧（每 10ms 一帧，与 PID 控制周期同步）
   * SPD:<t_ms>,<mode>,<L_cnt>,<L_d>,<L_raw>,<L_rpm>,<L_tgt>,<L_out>,<R_cnt>,<R_d>,<R_raw>,<R_rpm>,<R_tgt>,<R_out>
   */
  if (mode == 3u)
  {
    Encoder_Data_t enc_l, enc_r;
    uint32_t t_ms;
    uint8_t fmode;
    float l_tgt, l_out, r_tgt, r_out;

    taskENTER_CRITICAL();
    t_ms  = HAL_GetTick();
    fmode = (uint8_t)Encoder_GetSpeedMode();
    l_tgt = CAR_MOTOR[0].TARGET_RPM;
    l_out = MOTOR_PID_RPM[0].output;
    r_tgt = CAR_MOTOR[1].TARGET_RPM;
    r_out = MOTOR_PID_RPM[1].output;
    taskEXIT_CRITICAL();

    Encoder_GetSnapshot(ENCODER_LEFT, &enc_l);
    Encoder_GetSnapshot(ENCODER_RIGHT, &enc_r);

    Debug_Printf("SPD:%lu,%u,%ld,%d,%.1f,%.1f,%.1f,%.1f,%ld,%d,%.1f,%.1f,%.1f,%.1f\r\n",
                 (unsigned long)t_ms,
                 (unsigned)fmode,
                 (long)enc_l.total_counts,
                 (int)enc_l.delta_counts,
                 (double)enc_l.rpm_raw,
                 (double)enc_l.rpm,
                 (double)l_tgt,
                 (double)l_out,
                 (long)enc_r.total_counts,
                 (int)enc_r.delta_counts,
                 (double)enc_r.rpm_raw,
                 (double)enc_r.rpm,
                 (double)r_tgt,
                 (double)r_out);
    return;
  }

  /* 模式 2（默认）：VOFA+ FireWater 波形格式（14 通道：左轮 7 路 + 右轮 7 路）
   * 通道 0~6  (左轮): tgt_rpm, real_rpm, err, P, I, D, out(%)
   * 通道 7~13 (右轮): tgt_rpm, real_rpm, err, P, I, D, out(%)
   */
  if (mode == 2u)
  {
    Debug_Printf("PID:%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f\r\n",
                 (double)MOTOR_PID_RPM[0].target[NOW],
                 (double)CAR_MOTOR[0].REAL_RPM,
                 (double)MOTOR_PID_RPM[0].err[NOW],
                 (double)MOTOR_PID_RPM[0].pout,
                 (double)MOTOR_PID_RPM[0].iout,
                 (double)MOTOR_PID_RPM[0].dout,
                 (double)MOTOR_PID_RPM[0].output,
                 (double)MOTOR_PID_RPM[1].target[NOW],
                 (double)CAR_MOTOR[1].REAL_RPM,
                 (double)MOTOR_PID_RPM[1].err[NOW],
                 (double)MOTOR_PID_RPM[1].pout,
                 (double)MOTOR_PID_RPM[1].iout,
                 (double)MOTOR_PID_RPM[1].dout,
                 (double)MOTOR_PID_RPM[1].output);
    return;
  }

  /* 模式 1：原有文本格式（ENC + CHS） */
  Debug_Printf("ENC cnt L=%ld R=%ld d L=%d R=%d | v L=%.3f R=%.3f m/s | "
               "rpm L=%.1f R=%.1f\r\n",
               (long)Encoder_GetTotalCounts(ENCODER_LEFT),
               (long)Encoder_GetTotalCounts(ENCODER_RIGHT),
               (int)Encoder_GetDeltaCounts(ENCODER_LEFT),
               (int)Encoder_GetDeltaCounts(ENCODER_RIGHT),
               (double)Encoder_GetSpeedMps(ENCODER_LEFT),
               (double)Encoder_GetSpeedMps(ENCODER_RIGHT),
               (double)Encoder_GetRpm(ENCODER_LEFT),
               (double)Encoder_GetRpm(ENCODER_RIGHT));

  Cmd_ReportStatus(CMD_SRC_UART1);
}

/* ============================ HAL 回调（USART1 + USART3 统一入口） ============================ */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    uart_rx_isr();
  }
  else
  {
    Bluetooth_RxCallback(huart);
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    /* 溢出等错误会终止接收，这里清标志后重新开启 */
    __HAL_UART_CLEAR_OREFLAG(huart);
    (void)HAL_UART_Receive_IT(&huart1, &s_rx_byte, 1u);
  }
  else
  {
    Bluetooth_ErrorCallback(huart);
  }
}
