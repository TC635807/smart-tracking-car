/**
  ******************************************************************************
  * @file    bsp_bluetooth.c
  * @brief   蓝牙串口驱动（USART3 / PB10-TX / PB11-RX / 9600-8-N-1）
  * @note    中断里只做搬运：收到一个字节就放进环形缓冲并立刻重新开启接收。
  *          任务里 Bluetooth_Process() 负责：
  *            - 单字节遥控 0x41~0x48 / 0x5A（与例程一致）
  *            - '!' 开头的 ASCII 命令，交给 Cmd_ExecLine() 执行
  *          Bluetooth_TelemetryTick() 按周期发送 PID 遥测帧。
  ******************************************************************************
  */

#include "headfile.h"
#include "cmd.h"
#include "bsp_bluetooth.h"
#include "usart.h"
#include "cmsis_os.h"
#include "FreeRTOS.h"
#include "task.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

/* ============================ 内部变量 ============================ */
static uint8_t  s_rx_byte;                     /* 中断单字节接收暂存 */
static uint8_t  s_rx_buf[BT_RX_BUF_SIZE];      /* 环形缓冲 */
static volatile uint16_t s_rx_head;            /* 写指针（中断里改） */
static volatile uint16_t s_rx_tail;            /* 读指针（任务里改） */

static char     s_cmd[BT_CMD_MAX_LEN];         /* ASCII 命令组装缓冲 */
static uint16_t s_cmd_len;
static uint8_t  s_cmd_active;                  /* 1 = 正在接收 '!' 命令 */

/* 遥控解锁（与 WHEELTEC 例程一致）：
 * 模块在蓝牙连接时会输出 "+CONNECTING<<MAC" / "CONNECTED" 等状态字符串，
 * 其中 C/E/D 等字节正好落在遥控码 0x41~0x48 里。未解锁前只统计连续 0x41，
 * 连续 5 次才进入遥控，其它字节一律不动作。 */
static uint8_t  s_remote_armed;                /* 0 = 未解锁，1 = 可遥控 */
static uint8_t  s_arm_count;                   /* 连续 0x41 计数 */

/* 无帧头数据先缓存整段，不能边收到状态文字边执行其中的方向字母。 */
static char s_raw[BT_STATUS_MAX_LEN];
static uint16_t s_raw_len;
static uint8_t s_raw_invalid;
static uint32_t s_raw_last_tick;
static uint8_t s_disconnect_quiet;
static volatile uint8_t s_bt_connected;
static char s_device_name[BT_NAME_MAX_LEN + 1u] = "Unknown";
static uint8_t s_identity_attempts;
static uint8_t s_identity_phase; /* 0=空闲，1=等待通知配置回复，2=等待名称回复 */
static uint32_t s_identity_last_tick;

/* ============================ 内部函数声明 ============================ */
static void bt_remote_control(uint8_t code);
static void bt_send_pid_telemetry(void);

/* ============================ 初始化 / AT 指令 ============================ */
void Bluetooth_Init(void)
{
  s_rx_head = 0u;
  s_rx_tail = 0u;
  s_cmd_len = 0u;
  s_cmd_active = 0u;
  s_remote_armed = 0u;
  s_arm_count = 0u;
  s_raw_len = 0u;
  s_raw_invalid = 0u;
  s_raw_last_tick = 0u;
  s_disconnect_quiet = 0u;
  s_bt_connected = 0u;
  strcpy(s_device_name, "Unknown");
  s_identity_attempts = 0u;
  s_identity_phase = 0u;
  s_identity_last_tick = HAL_GetTick();

  /* 启动单字节中断接收，之后每收一个字节都会进 HAL_UART_RxCpltCallback */
  (void)HAL_UART_Receive_IT(&huart3, &s_rx_byte, 1u);
}

/* 拼 AT 指令：prefix（如 "AT+NAME"）+ param + "\r\n"，都不带 '=' */
static uint16_t bt_build_cmd(const char *prefix, const char *param, char *out, uint16_t out_size)
{
  uint16_t len = 0u;
  uint16_t i;

  for (i = 0u; (prefix[i] != '\0') && ((uint16_t)(len + 3u) < out_size); i++)
  {
    out[len++] = prefix[i];
  }

  if (param != NULL)
  {
    for (i = 0u; (param[i] != '\0') && (i < BT_NAME_MAX_LEN)
                && ((uint16_t)(len + 3u) < out_size); i++)
    {
      out[len++] = param[i];
    }
  }

  out[len++] = '\r';
  out[len++] = '\n';
  out[len] = '\0';
  return len;
}

/* 发送一条 AT 指令并收集回显；返回 1 表示模块有回复 */
static uint8_t bt_at_command(const char *at, char *reply, uint16_t reply_size, uint32_t wait_ms)
{
  uint16_t len = 0u;
  uint16_t rlen = 0u;
  uint32_t start;

  if (at == NULL)
  {
    return 0u;
  }

  while (at[len] != '\0')
  {
    len++;
  }

  if ((reply != NULL) && (reply_size > 0u))
  {
    reply[0] = '\0';
  }

  /* 丢弃之前的残留字节 */
  while (Bluetooth_ReadByte() >= 0)
  {
  }

  (void)HAL_UART_Transmit(&huart3, (uint8_t *)at, len, BT_TX_TIMEOUT_MS);

  /* 用 RTOS 时基等待，不依赖 HAL 的 TIM6 tick */
  start = osKernelGetTickCount();
  while ((uint32_t)(osKernelGetTickCount() - start) < wait_ms)
  {
    int ch = Bluetooth_ReadByte();

    if (ch < 0)
    {
      osDelay(1);
      continue;
    }

    if ((reply != NULL) && ((uint16_t)(rlen + 1u) < reply_size))
    {
      reply[rlen] = (char)ch;
      rlen++;
      reply[rlen] = '\0';
    }
    else
    {
      rlen++;
    }
  }

  return (uint8_t)((rlen > 0u) ? 1u : 0u);
}

static void bt_sanitize(char *s)
{
  if (s == NULL)
  {
    return;
  }

  for (; *s != '\0'; ++s)
  {
    if ((*s == '\r') || (*s == '\n') || (*s == '\t'))
    {
      *s = ' ';
    }
  }
}

const char *Bluetooth_Name(void)
{
  return s_device_name;
}

uint8_t Bluetooth_Connected(void)
{
  return s_bt_connected;
}

/* 只接受模块查询的名称字段，不能把 +OK 等回复误显示为名称。 */
static void bt_store_name_reply(const char *reply)
{
  const char *name;
  char value[BT_NAME_MAX_LEN + 1u];
  uint8_t n = 0u;
  if (reply == NULL) { return; }
  name = strstr(reply, "+NAME=");
  if (name == NULL) { name = strstr(reply, "+NAME:"); }
  if (name == NULL) { return; }
  name += 6;
  while ((*name == ' ') || (*name == '\t')) { name++; }
  while ((name[n] != '\0') && (name[n] != '\r') && (name[n] != '\n') && (n < BT_NAME_MAX_LEN))
  {
    value[n] = name[n];
    n++;
  }
  if (n == 0u) { return; }
  value[n] = '\0';
  taskENTER_CRITICAL();
  memcpy(s_device_name, value, n + 1u);
  taskEXIT_CRITICAL();
}

/* 调度启动后、未连接且接收空闲时查询实际名称，不执行 AT+NAME<新名称>。
 * 单独打开模块状态通知，使OLED能跟踪连接/断开；不依赖自动改名流程。 */
static void bt_poll_identity(void)
{
  static const char enable[] = "AT+ENLOG1\r\n";
  static const char query[] = "AT+NAME\r\n";
  uint32_t now = HAL_GetTick();
  uint32_t elapsed = now - s_identity_last_tick;
  if (s_bt_connected)
  {
    s_identity_phase = 0u;
    return;
  }
  if ((s_identity_attempts >= 3u) && (s_identity_phase == 0u)) { return; }
  if (s_cmd_active || s_raw_len || s_disconnect_quiet || Bluetooth_Available()) { return; }
  if (s_identity_phase == 0u)
  {
    uint32_t wait_ms = (s_identity_attempts == 0u) ? BT_AT_BOOT_DELAY_MS : 2000u;
    if (elapsed < wait_ms) { return; }
    s_identity_attempts++;
    s_identity_phase = 1u;
    s_identity_last_tick = now;
    (void)HAL_UART_Transmit(&huart3, (uint8_t *)enable, (uint16_t)(sizeof(enable)-1u), BT_TX_TIMEOUT_MS);
  }
  else if ((s_identity_phase == 1u) && (elapsed >= BT_AT_REPLY_DELAY_MS))
  {
    s_identity_phase = 2u;
    s_identity_last_tick = now;
    (void)HAL_UART_Transmit(&huart3, (uint8_t *)query, (uint16_t)(sizeof(query)-1u), BT_TX_TIMEOUT_MS);
  }
  else if ((s_identity_phase == 2u) && (elapsed >= BT_AT_REPLY_WAIT_MS))
  {
    s_identity_phase = 0u;
    s_identity_last_tick = now;
  }
  /* 不等待或直接消费任何RX字节：所有回复/连接提示/命令仍由Bluetooth_Process处理。 */
}

uint8_t Bluetooth_AtSetName(const char *name, char *reply, uint16_t reply_size)
{
  char at[40];
  uint8_t ok;

  if (name == NULL)
  {
    return 0u;
  }

  /* 1) SPP 名称（安卓搜到的经典蓝牙名） */
  (void)bt_build_cmd("AT+NAME", name, at, (uint16_t)sizeof(at));
  ok = bt_at_command(at, reply, reply_size, BT_AT_REPLY_WAIT_MS);

  /* 2) BLE 名称（WHEELTEC 手册写作 AT+NAMB；iOS 只能搜到 BLE） */
  if (ok != 0u)
  {
    osDelay(BT_AT_REPLY_DELAY_MS);
    (void)bt_build_cmd("AT+NAMB", name, at, (uint16_t)sizeof(at));
    (void)bt_at_command(at, NULL, 0u, BT_AT_REPLY_WAIT_MS);
    {
      char current[80];
      if (bt_at_command("AT+NAME\r\n", current, (uint16_t)sizeof(current), BT_AT_REPLY_WAIT_MS))
      {
        bt_store_name_reply(current);
      }
    }
  }

  return ok;
}

void Bluetooth_Reset(void)
{
  /* AT+RESET 让模块重新初始化，新名字立即生效（相当于手动断电重启） */
  s_bt_connected = 0u;
  (void)bt_at_command("AT+RESET\r\n", NULL, 0u, BT_AT_REPLY_WAIT_MS);
  osDelay(BT_AT_RESET_WAIT_MS);
}

/* 上电改名请求：init() 里只登记，真正发 AT 放到蓝牙任务里做。
 * 这样调度器启动前不会有 HAL_Delay / 串口发送 / 互斥量操作，
 * 调试串口 USART1 的上电时序和以前完全一样。 */
static char    s_pending_name[BT_NAME_MAX_LEN + 1u];
static uint8_t s_name_pending;

void Bluetooth_SetName(const char *name)
{
  uint8_t i = 0u;

  if (name == NULL)
  {
    return;
  }

  while ((name[i] != '\0') && (i < BT_NAME_MAX_LEN))
  {
    s_pending_name[i] = name[i];
    i++;
  }
  s_pending_name[i] = '\0';
  s_name_pending = 1u;
}

/* 由蓝牙任务在调度器启动后调用一次：发 AT+NAME 并把结果打到调试串口 */
static void bt_apply_pending_name(void)
{
  char reply[48];
  char at[40];
  uint8_t ok = 0u;
  uint8_t attempt;

  if (s_name_pending == 0u)
  {
    return;
  }
  s_name_pending = 0u;

  /* 等模块上电完成，否则 AT 指令可能被丢掉（此时已在任务上下文，可以延时） */
  osDelay(BT_AT_BOOT_DELAY_MS);

  for (attempt = 0u; (attempt < 3u) && (ok == 0u); attempt++)
  {
    ok = Bluetooth_AtSetName(s_pending_name, reply, (uint16_t)sizeof(reply));
    if (ok == 0u)
    {
      osDelay(200u);
    }
  }

  /* 上电时把结果打到调试串口，方便确认模块到底有没有回 AT */
  if (ok != 0u)
  {
    bt_sanitize(reply);
    Debug_Printf("[BT] set SPP name \"%s\" -> %s\r\n", s_pending_name, reply);

    /* 保留连接状态输出供OLED使用；状态字符串由解析器整段过滤。 */
    osDelay(BT_AT_REPLY_DELAY_MS);
    (void)bt_build_cmd("AT+ENLOG", "1", at, (uint16_t)sizeof(at));
    if (bt_at_command(at, reply, (uint16_t)sizeof(reply), BT_AT_REPLY_WAIT_MS) != 0u)
    {
      bt_sanitize(reply);
      Debug_Printf("[BT] ENLOG -> %s\r\n", reply);
    }
    else
    {
      Debug_Printf("[BT] ENLOG no reply (old firmware?), ignored\r\n");
    }

    /* 读回 SPP / BLE 实际存储的名字，确认两条指令都生效 */
    osDelay(BT_AT_REPLY_DELAY_MS);
    if (bt_at_command("AT+NAME\r\n", reply, (uint16_t)sizeof(reply), BT_AT_REPLY_WAIT_MS) != 0u)
    {
      bt_sanitize(reply);
      Debug_Printf("[BT] SPP name now: %s\r\n", reply);
    }

    osDelay(BT_AT_REPLY_DELAY_MS);
    if (bt_at_command("AT+NAMB\r\n", reply, (uint16_t)sizeof(reply), BT_AT_REPLY_WAIT_MS) != 0u)
    {
      bt_sanitize(reply);
      Debug_Printf("[BT] BLE name now: %s\r\n", reply);
    }

    /* 模块自己复位，名字立即生效，不用再手动断电 */
    Bluetooth_Reset();
    Debug_Printf("[BT] module reset, scan for \"%s\" now\r\n", s_pending_name);
  }
  else
  {
    Debug_Printf("[BT] AT+NAME%s -> NO REPLY (check 9600 / wiring / phone connected)\r\n",
                 s_pending_name);
  }
}

/* ============================ 遥控 ============================ */
static void bt_remote_control(uint8_t code)
{
  float v = 0.0f;
  float w = 0.0f;

  s_bt_connected = 1u; /* 收到真实遥控数据，也是已建立透传连接的证据。 */

  /* 与 WHEELTEC 例程一致：未解锁时只允许用连续 5 次 0x41 进入遥控，
   * 挡掉模块连接时输出的状态字符串（CONNECTED 里有 C/E/D 等遥控码） */
  if (s_remote_armed == 0u)
  {
    if (code == 0x41u)
    {
      s_arm_count++;
      if (s_arm_count >= 5u)
      {
        s_arm_count = 0u;
        s_remote_armed = 1u;
        Debug_Printf("[BT] remote armed (5x forward)\r\n");
      }
    }
    else
    {
      s_arm_count = 0u;
    }
    return;
  }

  switch (code)
  {
    case 0x41u:   /* 前进 */
      v = BT_REMOTE_SPEED_MPS;
      break;
    case 0x42u:   /* 后退 */
      v = -BT_REMOTE_SPEED_MPS;
      break;
    case 0x43u:   /* 左转 */
      v = 0.6f * BT_REMOTE_SPEED_MPS;
      w = BT_REMOTE_YAW_RADS;
      break;
    case 0x44u:   /* 右转 */
      v = 0.6f * BT_REMOTE_SPEED_MPS;
      w = -BT_REMOTE_YAW_RADS;
      break;
    case 0x45u:   /* 左前 */
      v = BT_REMOTE_SPEED_MPS;
      w = BT_REMOTE_YAW_RADS;
      break;
    case 0x46u:   /* 右前 */
      v = BT_REMOTE_SPEED_MPS;
      w = -BT_REMOTE_YAW_RADS;
      break;
    case 0x47u:   /* 左后 */
      v = -0.6f * BT_REMOTE_SPEED_MPS;
      w = BT_REMOTE_YAW_RADS;
      break;
    case 0x48u:   /* 右后 */
      v = -0.6f * BT_REMOTE_SPEED_MPS;
      w = -BT_REMOTE_YAW_RADS;
      break;
    case 0x5Au:   /* 停止（闭环停车） */
      v = 0.0f;
      w = 0.0f;
      break;
    default:
      return;
  }

  /* 遥控一律回到闭环 + 逆解自动控制 */
  chassis.manual_motor = 0u;
  chassis.manual_servo = 0u;
  CAR_MOTOR[0].Motor_Mode = SPEED_CONTROL_MODE;
  CAR_MOTOR[1].Motor_Mode = SPEED_CONTROL_MODE;
  chassis.target_speed = v;
  chassis.target_angular_speed = w;
}

/* 模块报告断开后撤销运动目标；重连必须重新解锁单字节遥控。
 * 不调用改名或 AT 复位，也不改变学生的 PID 参数。 */
static void bt_stop_on_disconnect(void)
{
  uint8_t i;

  s_bt_connected = 0u;
  chassis.target_speed = 0.0f;
  chassis.target_angular_speed = 0.0f;
  chassis.manual_motor = 1u;
  chassis.manual_servo = 0u;
  for (i = 0u; i < 2u; i++)
  {
    CAR_MOTOR[i].TARGET_RPM = 0.0f;
    CAR_MOTOR[i].RPM = 0.0f;
    CAR_MOTOR[i].Motor_Mode = PWM_MODE;
    MOTOR_PID_RPM[i].iout = 0.0f;
    MOTOR_PID_RPM[i].output = 0.0f;
    MOTOR_PID_RPM[i].last_output = 0.0f;
    MOTOR_PID_RPM[i].first_flag = 1u;
  }
  s_remote_armed = 0u;
  s_arm_count = 0u;
  s_cmd_active = 0u;
  s_cmd_len = 0u;
  s_disconnect_quiet = 1u;
  s_raw_last_tick = HAL_GetTick();
  Debug_Printf("[BT] disconnect status: targets cleared, remote locked\r\n");
}

/* 换行、显式 ! 帧头或串口空闲构成段边界；只有整段均为方向码才执行。
 * DISCONNECTED / CONNECTED / +CONNECTING / 地址等包含其它字符，整段丢弃。
 * 超长段也整段丢弃，不能让被截断的后半段重新成为遥控码。 */
static void bt_finish_raw(void)
{
  uint16_t i;

  if (s_raw_len == 0u)
  {
    return;
  }
  s_raw[s_raw_len] = '\0';
  if ((strncmp(s_raw, "+NAME=", 6u) == 0) || (strncmp(s_raw, "+NAME:", 6u) == 0))
  {
    bt_store_name_reply(s_raw);
    s_identity_attempts = 3u;
    s_identity_phase = 0u;
  }
  else if ((strstr(s_raw, "DISCONNECT") != NULL) ||
      (strstr(s_raw, "+DISC") != NULL) ||
      (strstr(s_raw, "LOST") != NULL))
  {
    bt_stop_on_disconnect();
  }
  else if (strstr(s_raw, "CONNECTED") != NULL)
  {
    s_bt_connected = 1u;
  }
  else if (s_raw_invalid == 0u)
  {
    for (i = 0u; i < s_raw_len; i++)
    {
      bt_remote_control((uint8_t)s_raw[i]);
    }
  }
  else
  {
    s_arm_count = 0u;
    Debug_Printf("[BT] ignored module text: %s\r\n", s_raw);
  }
  s_raw_len = 0u;
  s_raw_invalid = 0u;
}

/* ============================ 命令 / 遥控解析 ============================ */
void Bluetooth_Process(void)
{
  int ch;

  /* 上电改名：init() 只登记，这里（调度器已运行）才真正发 AT+NAME，
   * 不影响 USART1 调试口的启动时序 */
  bt_apply_pending_name();

  while ((ch = Bluetooth_ReadByte()) >= 0)
  {
    if (s_disconnect_quiet != 0u)
    {
      /* 丢弃断开提示同一段中剩余的字节，等串口真正空闲后才重新接受命令。 */
      s_raw_last_tick = HAL_GetTick();
      continue;
    }
    if (s_cmd_active != 0u)
    {
      if ((ch == '\r') || (ch == '\n'))
      {
        if (s_cmd_len > 0u)
        {
          s_cmd[s_cmd_len] = '\0';
          s_cmd_len = 0u;
          s_cmd_active = 0u;
          s_bt_connected = 1u;
          Cmd_ExecLine(CMD_SRC_BT, s_cmd);
        }
        else
        {
          s_cmd_active = 0u;
        }
      }
      else if (ch == '!')
      {
        /* 连续收到 '!'，重新开始一行 */
        s_cmd_len = 0u;
      }
      else if (s_cmd_len < (BT_CMD_MAX_LEN - 1u))
      {
        s_cmd[s_cmd_len] = (char)ch;
        s_cmd_len++;
      }
      else
      {
        /* 超长丢弃整行 */
        s_cmd_len = 0u;
        s_cmd_active = 0u;
      }
    }
    else
    {
      if (ch == '!')
      {
        bt_finish_raw();
        if (s_disconnect_quiet == 0u)
        {
          s_cmd_active = 1u;
          s_cmd_len = 0u;
        }
      }
      else if ((ch == '\r') || (ch == '\n'))
      {
        bt_finish_raw();
      }
      else
      {
        s_raw_last_tick = HAL_GetTick();
        if (((ch < 0x41) || (ch > 0x48)) && (ch != 0x5A))
        {
          s_raw_invalid = 1u;
        }
        if (s_raw_len < (BT_STATUS_MAX_LEN - 1u))
        {
          s_raw[s_raw_len++] = (char)ch;
        }
        else
        {
          s_raw_invalid = 1u;
        }
      }
    }
  }

  if ((uint32_t)(HAL_GetTick() - s_raw_last_tick) >= BT_REMOTE_BURST_GAP_MS)
  {
    if (s_disconnect_quiet != 0u)
    {
      s_disconnect_quiet = 0u;
    }
    else
    {
      bt_finish_raw();
    }
  }
  bt_poll_identity();
}

/* ============================ PID 遥测帧 ============================ */
static void telem_put_i16(uint8_t *p, float value)
{
  int32_t v;

  if (value > 32767.0f)
  {
    v = 32767;
  }
  else if (value < -32768.0f)
  {
    v = -32768;
  }
  else
  {
    v = (int32_t)value;
  }

  p[0] = (uint8_t)(v & 0xFF);
  p[1] = (uint8_t)((v >> 8) & 0xFF);
}

static void bt_send_pid_telemetry(void)
{
  uint8_t buf[4u + BT_TELEM_PID_LEN + 1u];
  uint8_t chk = 0u;
  uint8_t i;
  uint8_t *pay = &buf[4];

  buf[0] = BT_TELEM_HEAD0;
  buf[1] = BT_TELEM_HEAD1;
  buf[2] = BT_TELEM_TYPE_PID;
  buf[3] = BT_TELEM_PID_LEN;

  for (i = 0u; i < 2u; i++)
  {
    uint8_t *p = &pay[i * 12u];

    telem_put_i16(&p[0],  CAR_MOTOR[i].TARGET_RPM);
    telem_put_i16(&p[2],  CAR_MOTOR[i].REAL_RPM);
    telem_put_i16(&p[4],  CAR_MOTOR[i].RPM * 100.0f);     /* 实际输出占空比 % */
    telem_put_i16(&p[6],  MOTOR_PID_RPM[i].pout * 100.0f);
    telem_put_i16(&p[8],  MOTOR_PID_RPM[i].iout * 100.0f);
    telem_put_i16(&p[10], MOTOR_PID_RPM[i].dout * 100.0f);
  }

  /* 校验：type ^ len ^ payload */
  chk = buf[2] ^ buf[3];
  for (i = 0u; i < BT_TELEM_PID_LEN; i++)
  {
    chk ^= pay[i];
  }
  buf[4u + BT_TELEM_PID_LEN] = chk;

  Bluetooth_Send(buf, (uint16_t)sizeof(buf));
}

void Bluetooth_TelemetryTick(void)
{
  static uint32_t s_last_ms = 0u;
  uint32_t now;

  if (Cmd_TelemetryEnabled() == 0u)
  {
    return;
  }

  now = HAL_GetTick();
  if ((uint32_t)(now - s_last_ms) < BT_TELEMETRY_PERIOD_MS)
  {
    return;
  }
  s_last_ms = now;

  bt_send_pid_telemetry();
}

/* ============================ 收发接口 ============================ */
uint16_t Bluetooth_Available(void)
{
  return (uint16_t)((s_rx_head + BT_RX_BUF_SIZE - s_rx_tail) % BT_RX_BUF_SIZE);
}

int Bluetooth_ReadByte(void)
{
  int byte;

  if (s_rx_head == s_rx_tail)
  {
    return -1;
  }

  byte = (int)s_rx_buf[s_rx_tail];
  s_rx_tail = (uint16_t)((s_rx_tail + 1u) % BT_RX_BUF_SIZE);
  return byte;
}

void Bluetooth_Send(const uint8_t *data, uint16_t len)
{
  uint32_t baud = huart3.Init.BaudRate;
  uint32_t timeout;
  if ((data == NULL) || (len == 0u)) { return; }
  if (baud == 0u) { baud = 9600u; }
  /* 8N1每字节10位；Q/D长文本在9600下无法于固定50ms内发完。 */
  timeout = ((uint32_t)len * 10000u + baud - 1u) / baud + BT_TX_TIMEOUT_MS;
  (void)HAL_UART_Transmit(&huart3, (uint8_t *)data, len, timeout);
}

void Bluetooth_SendString(const char *str)
{
  uint16_t len = 0u;

  if (str == NULL)
  {
    return;
  }

  while (str[len] != '\0')
  {
    len++;
  }

  Bluetooth_Send((const uint8_t *)str, len);
}

void Bluetooth_Printf(const char *fmt, ...)
{
  static char buf[192];
  va_list ap;
  int len;

  if (fmt == NULL)
  {
    return;
  }

  va_start(ap, fmt);
  len = vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);

  if (len <= 0)
  {
    return;
  }
  if (len >= (int)sizeof(buf))
  {
    len = (int)sizeof(buf) - 1;
  }

  Bluetooth_Send((const uint8_t *)buf, (uint16_t)len);
}

/* ============================ 中断回调（由 bsp_uart.c 分发） ============================ */
void Bluetooth_RxCallback(UART_HandleTypeDef *huart)
{
  uint16_t next;

  if (huart->Instance != USART3)
  {
    return;
  }

  /* 写入环形缓冲；缓冲满时丢弃新字节，避免覆盖未读数据 */
  next = (uint16_t)((s_rx_head + 1u) % BT_RX_BUF_SIZE);
  if (next != s_rx_tail)
  {
    s_rx_buf[s_rx_head] = s_rx_byte;
    s_rx_head = next;
  }

  /* 重新开启下一字节接收 */
  (void)HAL_UART_Receive_IT(&huart3, &s_rx_byte, 1u);
}

void Bluetooth_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance != USART3)
  {
    return;
  }

  /* 溢出等错误会终止接收，这里清标志后重新开启 */
  __HAL_UART_CLEAR_OREFLAG(huart);
  (void)HAL_UART_Receive_IT(&huart3, &s_rx_byte, 1u);
}
