/**
  ******************************************************************************
  * @file    cmd.c
  * @brief   串口 / 蓝牙共用命令解析层
  * @note    命令表见 cmd.h。两个入口（USART1、蓝牙）共用同一套命令，
  *          回显分别走各自的串口。
  ******************************************************************************
  */

#include "headfile.h"
#include "cmd.h"
#include "FreeRTOS.h"
#include "task.h"
#include "bsp_uart.h"
#include "bsp_bluetooth.h"

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ============================ 常量 ============================ */
#define CMD_PRINT_BUF_SIZE      192
#define CMD_SPEED_MAX_MPS       1.0f
#define CMD_YAW_MAX_RADS        5.0f
#define CMD_DUTY_LIMIT          100.0f

/* ============================ 内部变量 ============================ */
/* 两个口各用一块格式化缓冲，避免两个任务互相踩缓冲 */
static char s_tx_buf_uart[CMD_PRINT_BUF_SIZE];
static char s_tx_buf_bt[CMD_PRINT_BUF_SIZE];

static uint8_t s_report_enable = 2u;      /* USART1 周期上报：0=关，1=文本，2=VOFA+波形（默认） */
static uint8_t s_telemetry_enable = 0u;   /* 蓝牙 PID 遥测帧，默认关 */

/* ============================ 内部函数 ============================ */
static float cmd_clampf(float value, float min, float max)
{
  if (value < min)
  {
    return min;
  }
  if (value > max)
  {
    return max;
  }
  return value;
}

static void cmd_set_closed_loop(void)
{
  chassis.manual_motor = 0u;
  CAR_MOTOR[0].Motor_Mode = SPEED_CONTROL_MODE;
  CAR_MOTOR[1].Motor_Mode = SPEED_CONTROL_MODE;
}

static void cmd_set_open_loop(float left, float right)
{
  uint8_t i;
  taskENTER_CRITICAL();
  chassis.manual_motor = 1u;
  for (i = 0u; i < 2u; i++)
  {
    CAR_MOTOR[i].Motor_Mode = PWM_MODE;
    CAR_MOTOR[i].TARGET_RPM = (i == 0u) ? left : right;
    /* 停车/开环恢复闭环时重新建立初值，不沿用旧累计状态。 */
    MOTOR_PID_RPM[i].first_flag = 1u;
    MOTOR_PID_RPM[i].pout = 0.0f;
    MOTOR_PID_RPM[i].iout = 0.0f;
    MOTOR_PID_RPM[i].dout = 0.0f;
    MOTOR_PID_RPM[i].output = 0.0f;
    MOTOR_PID_RPM[i].last_output = 0.0f;
  }
  taskEXIT_CRITICAL();
}

static void cmd_dump_pid(Cmd_Source src)
{
  uint8_t i;

  for (i = 0u; i < 2u; i++)
  {
    const PID_T *pid = &MOTOR_PID_RPM[i];

    Cmd_Printf(src, "[PID%d] kp=%.3f ki=%.3f kd=%.3f kf=%.3f max=%.1f ilim=%.1f\r\n",
               (int)i,
               (double)pid->kp, (double)pid->ki, (double)pid->kd, (double)pid->kf,
               (double)pid->MaxOutput, (double)pid->IntegralLimit);

    Cmd_Printf(src, "       tgt=%.1f real=%.1f err=%.1f p=%.1f i=%.1f d=%.1f out=%.1f\r\n",
               (double)pid->target[NOW],
               (double)pid->measure[NOW],
               (double)pid->err[NOW],
               (double)pid->pout,
               (double)pid->iout,
               (double)pid->dout,
               (double)pid->output);
  }
}

/* 局部游标分词：USART1 和蓝牙任务可并发解析，不共享 strtok 的内部状态。 */
static char *cmd_next_token(char **cursor)
{
  char *token;
  while ((**cursor == ' ') || (**cursor == '\t')) { (*cursor)++; }
  if (**cursor == '\0') { return NULL; }
  token = *cursor;
  while ((**cursor != '\0') && (**cursor != ' ') && (**cursor != '\t')) { (*cursor)++; }
  if (**cursor != '\0') { **cursor = '\0'; (*cursor)++; }
  return token;
}

/* 增益必须是完整、有限的非负数，拒绝 NaN/Inf、负数及尾随垃圾。 */
static uint8_t cmd_parse_gain(const char *text, float *value)
{
  char *end;
  if (text == NULL) { return 0u; }
  *value = strtof(text, &end);
  return (uint8_t)((end != text) && (*end == '\0') &&
                   (*value >= 0.0f) && (*value <= 1000.0f));
}

static void cmd_report_pid_config(Cmd_Source src, uint8_t mask, uint8_t fields)
{
  float gains[2][3];
  pidSt mode;
  uint8_t i;
  taskENTER_CRITICAL();
  mode = MOTOR_PID_RPM[0].mode;
  for (i = 0u; i < 2u; i++)
  {
    gains[i][0] = MOTOR_PID_RPM[i].kp;
    gains[i][1] = MOTOR_PID_RPM[i].ki;
    gains[i][2] = MOTOR_PID_RPM[i].kd;
  }
  taskEXIT_CRITICAL();
  for (i = 0u; i < 2u; i++)
  {
    if ((mask & (1u << i)) == 0u) { continue; }
    if (fields & 1u)
    {
      Cmd_Printf(src, "[PIDCFG %c] kp=%.9g ki=%.9g kd=%.9g\r\n",
                 (i == 0u) ? 'L' : 'R',
                 (double)gains[i][0], (double)gains[i][1], (double)gains[i][2]);
    }
  }
  if (fields & 2u)
  {
    Cmd_Printf(src, "[PIDMODE] %s\r\n", (mode == PID_Incremental) ? "incremental" : "position");
  }
}

/* ============================ 对外接口 ============================ */
void Cmd_Printf(Cmd_Source src, const char *fmt, ...)
{
  va_list ap;
  int len;
  char *buf = (src == CMD_SRC_BT) ? s_tx_buf_bt : s_tx_buf_uart;

  if (fmt == NULL)
  {
    return;
  }

  va_start(ap, fmt);
  len = vsnprintf(buf, CMD_PRINT_BUF_SIZE, fmt, ap);
  va_end(ap);

  if (len <= 0)
  {
    return;
  }
  if (len >= CMD_PRINT_BUF_SIZE)
  {
    len = CMD_PRINT_BUF_SIZE - 1;
  }

  if (src == CMD_SRC_BT)
  {
    Bluetooth_Send((const uint8_t *)buf, (uint16_t)len);
  }
  else
  {
    Debug_SendString(buf);
  }
}

void Cmd_ReportStatus(Cmd_Source src)
{
  Cmd_Printf(src, "CHS v=%.3f w=%.3f | tgt v=%.3f w=%.3f | out L=%.1f R=%.1f%% | "
                  "U=%uus | %s SERVO=%s\r\n",
             (double)chassis.speed,
             (double)chassis.angular_speed,
             (double)chassis.target_speed,
             (double)chassis.target_angular_speed,
             (double)CAR_MOTOR[0].RPM,
             (double)CAR_MOTOR[1].RPM,
             (unsigned)Servo_GetPulseUs(),
             (chassis.manual_motor != 0u) ? "OPEN" : "CLOSED",
             (chassis.manual_servo != 0u) ? "MAN" : "AUTO");
}

uint8_t Cmd_ReportEnabled(void)
{
  return s_report_enable;
}

uint8_t Cmd_TelemetryEnabled(void)
{
  return s_telemetry_enable;
}

void Cmd_ExecLine(Cmd_Source src, char *line)
{
  char *cmd;
  char *arg1;
  char *arg2;
  char *arg3;
  char *arg4;
  char *cursor = line;
  char *p;

  cmd = cmd_next_token(&cursor);
  if (cmd == NULL)
  {
    return;
  }

  /* 命令字转大写，参数保持原样 */
  for (p = cmd; *p != '\0'; ++p)
  {
    if ((*p >= 'a') && (*p <= 'z'))
    {
      *p = (char)(*p - 'a' + 'A');
    }
  }

  arg1 = cmd_next_token(&cursor);
  arg2 = cmd_next_token(&cursor);
  arg3 = cmd_next_token(&cursor);
  arg4 = cmd_next_token(&cursor);

  /* M：双轮共享同一个算法，不接受轮号；切换时同时清除双轮PID历史。 */
  if (strcmp(cmd, "M") == 0)
  {
    pidSt mode;
    uint8_t i;
    if (arg1 == NULL)
    {
      cmd_report_pid_config(src, 3u, 2u);
      return;
    }
    if (arg2 != NULL)
    {
      Cmd_Printf(src, "[ERR] shared mode: M <position|incremental>, no wheel argument\r\n");
      return;
    }
    for (p = arg1; *p != '\0'; ++p)
    {
      if ((*p >= 'a') && (*p <= 'z')) { *p = (char)(*p - 'a' + 'A'); }
    }
    if (strcmp(arg1, "POSITION") == 0) { mode = PID_Position; }
    else if (strcmp(arg1, "INCREMENTAL") == 0) { mode = PID_Incremental; }
    else
    {
      Cmd_Printf(src, "[ERR] mode must be position or incremental\r\n");
      return;
    }
    taskENTER_CRITICAL();
    if ((MOTOR_PID_RPM[0].mode != mode) || (MOTOR_PID_RPM[1].mode != mode))
    {
      for (i = 0u; i < 2u; i++)
      {
        MOTOR_PID_RPM[i].mode = mode;
        MOTOR_PID_RPM[i].first_flag = 1u;
        MOTOR_PID_RPM[i].pout = 0.0f;
        MOTOR_PID_RPM[i].iout = 0.0f;
        MOTOR_PID_RPM[i].dout = 0.0f;
        MOTOR_PID_RPM[i].output = 0.0f;
        MOTOR_PID_RPM[i].last_output = 0.0f;
      }
    }
    taskEXIT_CRITICAL();
    Cmd_Printf(src, "[OK] shared PID mode updated (RAM only)\r\n");
    cmd_report_pid_config(src, 3u, 2u);
    return;
  }

  /* K：读取或修改速度环增益；仅更新 RAM，不改变模式、限幅和目标速度。 */
  if (strcmp(cmd, "K") == 0)
  {
    float kp, ki, kd;
    char wheel;
    uint8_t i;
    if (arg1 == NULL)
    {
      cmd_report_pid_config(src, 3u, 3u);
      return;
    }
    wheel = arg1[0];
    if ((wheel >= 'a') && (wheel <= 'z')) { wheel = (char)(wheel - 'a' + 'A'); }
    if ((arg1[1] != '\0') || ((wheel != 'L') && (wheel != 'R') && (wheel != 'B')) ||
        !cmd_parse_gain(arg2, &kp) || !cmd_parse_gain(arg3, &ki) ||
        !cmd_parse_gain(arg4, &kd) || (cmd_next_token(&cursor) != NULL))
    {
      Cmd_Printf(src, "[ERR] K <L|R|B> <kp> <ki> <kd>, finite gains 0..1000\r\n");
      return;
    }
    taskENTER_CRITICAL();
    for (i = 0u; i < 2u; i++)
    {
      if ((wheel == 'B') || ((wheel == 'L') && (i == 0u)) || ((wheel == 'R') && (i == 1u)))
      {
        pid_reset(&MOTOR_PID_RPM[i], kp, ki, kd);
        MOTOR_PID_RPM[i].pout = 0.0f;
        MOTOR_PID_RPM[i].iout = 0.0f;
        MOTOR_PID_RPM[i].dout = 0.0f;
        MOTOR_PID_RPM[i].output = 0.0f;
        MOTOR_PID_RPM[i].last_output = 0.0f;
      }
    }
    taskEXIT_CRITICAL();
    Cmd_Printf(src, "[OK] PID %c updated (RAM only)\r\n", wheel);
    cmd_report_pid_config(src, (wheel == 'L') ? 1u : ((wheel == 'R') ? 2u : 3u), 1u);
    return;
  }

  /* ---------------- P：后轮开环占空比 ---------------- */
  if (strcmp(cmd, "P") == 0)
  {
    float left;
    float right;

    if (arg1 == NULL)
    {
      Cmd_Printf(src, "[ERR] usage: P <L> [R]  (-100..100 %%)\r\n");
      return;
    }

    left = cmd_clampf((float)atof(arg1), -CMD_DUTY_LIMIT, CMD_DUTY_LIMIT);
    right = (arg2 != NULL)
          ? cmd_clampf((float)atof(arg2), -CMD_DUTY_LIMIT, CMD_DUTY_LIMIT)
          : left;

    cmd_set_open_loop(left, right);
    Cmd_Printf(src, "[OK] OPEN-LOOP L=%.1f%% R=%.1f%%\r\n", (double)left, (double)right);
    return;
  }

  /* ---------------- U：舵机脉宽 ---------------- */
  if (strcmp(cmd, "U") == 0)
  {
    Servo_Params_t sp;
    float us;

    if (arg1 == NULL)
    {
      Cmd_Printf(src, "[ERR] usage: U <us>\r\n");
      return;
    }

    Servo_GetParams(&sp);
    us = cmd_clampf((float)atof(arg1), (float)sp.min_us, (float)sp.max_us);

    chassis.manual_servo = 1u;
    Servo_SetPulseUs((uint16_t)(us + 0.5f));

    Cmd_Printf(src, "[OK] SERVO %uus (manual)\r\n", (unsigned)Servo_GetPulseUs());
    return;
  }

  /* ---------------- A：舵机角度 ---------------- */
  if (strcmp(cmd, "A") == 0)
  {
    Servo_Params_t sp;
    float deg;

    if (arg1 == NULL)
    {
      Cmd_Printf(src, "[ERR] usage: A <deg>\r\n");
      return;
    }

    Servo_GetParams(&sp);
    deg = cmd_clampf((float)atof(arg1), -sp.max_angle_deg, sp.max_angle_deg);

    chassis.manual_servo = 1u;
    Servo_SetAngleDeg(deg);

    Cmd_Printf(src, "[OK] SERVO %.1fdeg -> %uus (manual)\r\n",
               (double)deg, (unsigned)Servo_GetPulseUs());
    return;
  }

  /* ---------------- V：闭环目标线速度 ---------------- */
  if (strcmp(cmd, "V") == 0)
  {
    float v;

    if (arg1 == NULL)
    {
      Cmd_Printf(src, "[ERR] usage: V <m/s>\r\n");
      return;
    }

    v = cmd_clampf((float)atof(arg1), -CMD_SPEED_MAX_MPS, CMD_SPEED_MAX_MPS);
    chassis.target_speed = v;
    cmd_set_closed_loop();

    Cmd_Printf(src, "[OK] CLOSED target v=%.3f m/s w=%.3f rad/s\r\n",
               (double)v, (double)chassis.target_angular_speed);
    return;
  }

  /* ---------------- W：闭环目标角速度 ---------------- */
  if (strcmp(cmd, "W") == 0)
  {
    float w;

    if (arg1 == NULL)
    {
      Cmd_Printf(src, "[ERR] usage: W <rad/s>\r\n");
      return;
    }

    w = cmd_clampf((float)atof(arg1), -CMD_YAW_MAX_RADS, CMD_YAW_MAX_RADS);
    chassis.target_angular_speed = w;
    cmd_set_closed_loop();

    Cmd_Printf(src, "[OK] CLOSED target v=%.3f m/s w=%.3f rad/s\r\n",
               (double)chassis.target_speed, (double)w);
    return;
  }

  /* ---------------- J：线速度 + 角速度一次下发（键盘/摇杆用） ---------------- */
  if (strcmp(cmd, "J") == 0)
  {
    if ((arg1 == NULL) || (arg2 == NULL))
    {
      Cmd_Printf(src, "[ERR] usage: J <v m/s> <w rad/s>\r\n");
      return;
    }

    chassis.target_speed = cmd_clampf((float)atof(arg1), -CMD_SPEED_MAX_MPS, CMD_SPEED_MAX_MPS);
    chassis.target_angular_speed = cmd_clampf((float)atof(arg2), -CMD_YAW_MAX_RADS, CMD_YAW_MAX_RADS);
    chassis.manual_servo = 0u;   /* 键盘接管时舵机交回逆解 */
    cmd_set_closed_loop();

    /* 故意不回显：PC 键盘按住时约 20Hz 连续下发，9600 下回确认会把带宽占满 */
    return;
  }

  /* ---------------- C：恢复自动 ---------------- */
  if (strcmp(cmd, "C") == 0)
  {
    chassis.manual_servo = 0u;
    cmd_set_closed_loop();
    Cmd_Printf(src, "[OK] AUTO: kinematics on, closed-loop\r\n");
    return;
  }

  /* ---------------- S：停车 ---------------- */
  if (strcmp(cmd, "S") == 0)
  {
    chassis.target_speed = 0.0f;
    chassis.target_angular_speed = 0.0f;
    chassis.manual_servo = 0u;
    cmd_set_open_loop(0.0f, 0.0f);
    Cmd_Printf(src, "[OK] STOP (use C or V to resume)\r\n");
    return;
  }

  /* ---------------- Q：底盘状态 ---------------- */
  if (strcmp(cmd, "Q") == 0)
  {
    Cmd_ReportStatus(src);
    return;
  }

  /* ---------------- D：PID 结构体 ---------------- */
  if (strcmp(cmd, "D") == 0)
  {
    cmd_dump_pid(src);
    return;
  }

  /* ---------------- T：PID 遥测帧开关（仅蓝牙） ---------------- */
  if (strcmp(cmd, "T") == 0)
  {
    if (src != CMD_SRC_BT)
    {
      Cmd_Printf(src, "[ERR] T is bluetooth only\r\n");
      return;
    }
    if (arg1 == NULL)
    {
      Cmd_Printf(src, "[ERR] usage: T <0|1>\r\n");
      return;
    }

    s_telemetry_enable = (uint8_t)((atoi(arg1) != 0) ? 1u : 0u);
    Cmd_Printf(src, "[OK] TELEMETRY %s\r\n", (s_telemetry_enable != 0u) ? "ON" : "OFF");
    return;
  }

  /* ---------------- F：测速毛刺改善模式（0=原始5ms, 1=一阶低通LPF, 2=滑动窗口WIN） ---------------- */
  if (strcmp(cmd, "F") == 0)
  {
    Encoder_SpeedMode_t mode;
    const char *names[3] = {"raw", "lpf", "win"};
    if (arg1 == NULL)
    {
      mode = Encoder_GetSpeedMode();
      Cmd_Printf(src, "[FILT] mode=%d(%s) alpha=%.2f win=%u\r\n",
                 (int)mode, names[(mode <= ENCODER_SPEED_WINDOW) ? mode : 0],
                 (double)Encoder_GetLpfAlpha(), (unsigned)Encoder_GetWindowSize());
      return;
    }
    for (p = arg1; *p != '\0'; ++p)
    {
      if ((*p >= 'a') && (*p <= 'z')) { *p = (char)(*p - 'a' + 'A'); }
    }
    if ((strcmp(arg1, "0") == 0) || (strcmp(arg1, "RAW") == 0))
    {
      mode = ENCODER_SPEED_RAW;
    }
    else if ((strcmp(arg1, "1") == 0) || (strcmp(arg1, "LPF") == 0))
    {
      mode = ENCODER_SPEED_LPF;
    }
    else if ((strcmp(arg1, "2") == 0) || (strcmp(arg1, "WIN") == 0))
    {
      mode = ENCODER_SPEED_WINDOW;
    }
    else
    {
      Cmd_Printf(src, "[ERR] usage: F [0|1|2|raw|lpf|win]\r\n");
      return;
    }
    Encoder_SetSpeedMode(mode);
    Cmd_Printf(src, "[OK] FILT mode=%d(%s) alpha=%.2f win=%u\r\n",
               (int)mode, names[mode],
               (double)Encoder_GetLpfAlpha(), (unsigned)Encoder_GetWindowSize());
    return;
  }

  /* ---------------- FA：设置一阶低通滤波系数 alpha (0.02..1.00) ---------------- */
  if (strcmp(cmd, "FA") == 0)
  {
    float alpha;
    if (arg1 == NULL)
    {
      Cmd_Printf(src, "[ERR] usage: FA <alpha 0.02..1.00>\r\n");
      return;
    }
    alpha = (float)atof(arg1);
    Encoder_SetLpfAlpha(alpha);
    Cmd_Printf(src, "[OK] FILT alpha=%.2f\r\n", (double)Encoder_GetLpfAlpha());
    return;
  }

  /* ---------------- FW：设置滑动窗口长度 win (1..20 个 5ms 周期) ---------------- */
  if (strcmp(cmd, "FW") == 0)
  {
    int win;
    if (arg1 == NULL)
    {
      Cmd_Printf(src, "[ERR] usage: FW <win 1..20>\r\n");
      return;
    }
    win = atoi(arg1);
    if (win < 1) { win = 1; }
    if (win > 20) { win = 20; }
    Encoder_SetWindowSize((uint8_t)win);
    Cmd_Printf(src, "[OK] FILT win=%u (%ums)\r\n",
               (unsigned)Encoder_GetWindowSize(),
               (unsigned)Encoder_GetWindowSize() * ENCODER_SAMPLE_PERIOD_MS);
    return;
  }

  /* ---------------- Z：编码器累计计数清零 ---------------- */
  if (strcmp(cmd, "Z") == 0)
  {
    Encoder_Reset(ENCODER_LEFT);
    Encoder_Reset(ENCODER_RIGHT);
    Cmd_Printf(src, "[OK] ENC ZEROED\r\n");
    return;
  }

  /* ---------------- R：周期上报开关（0=关，1=文本20Hz，2=VOFA 20Hz，3=SPD 100Hz） ---------------- */
  if (strcmp(cmd, "R") == 0)
  {
    int mode;
    if (arg1 == NULL)
    {
      Cmd_Printf(src, "[ERR] usage: R <0|1|2|3> (0=off, 1=text, 2=vofa, 3=spd100hz)\r\n");
      return;
    }

    mode = atoi(arg1);
    if (mode <= 0)
    {
      s_report_enable = 0u;
      Cmd_Printf(src, "[OK] REPORT OFF\r\n");
    }
    else if (mode == 2)
    {
      s_report_enable = 2u;
      Cmd_Printf(src, "[OK] REPORT VOFA (FireWater)\r\n");
    }
    else if (mode == 3)
    {
      s_report_enable = 3u;
      Cmd_Printf(src, "[OK] REPORT SPD (100Hz)\r\n");
    }
    else
    {
      s_report_enable = 1u;
      Cmd_Printf(src, "[OK] REPORT TEXT\r\n");
    }
    return;
  }

  /* ---------------- N：设置蓝牙名称（SPP: AT+NAME，BLE: AT+NAMB，改完自动复位） ---------------- */
  if (strcmp(cmd, "N") == 0)
  {
    char reply[48];
    char *q;
    uint8_t ok;

    if (arg1 == NULL)
    {
      Cmd_Printf(src, "[ERR] usage: N <name>  (max 18 chars)\r\n");
      return;
    }

    ok = Bluetooth_AtSetName(arg1, reply, (uint16_t)sizeof(reply));

    /* 回显里的换行换成空格，打印成一行 */
    for (q = reply; *q != '\0'; ++q)
    {
      if ((*q == '\r') || (*q == '\n') || (*q == '\t'))
      {
        *q = ' ';
      }
    }

    if (ok != 0u)
    {
      Cmd_Printf(src, "[OK] BT name -> %s (SPP+BLE), reply: %s\r\n", arg1, reply);

      /* 模块自己复位一下，新名字立即生效，不用手动断电 */
      Bluetooth_Reset();
      Cmd_Printf(src, "[OK] module reset, name active now\r\n");
    }
    else
    {
      Cmd_Printf(src, "[ERR] BT no reply: check module power / 9600 baud / "
                      "PB10-TX to module RX, PB11-RX from module TX\r\n");
    }
    return;
  }

  /* ---------------- H：帮助 ---------------- */
  if (strcmp(cmd, "H") == 0)
  {
    Cmd_Printf(src, "[HELP] M [position|incremental], K [L|R|B kp ki kd], P <L> [R] duty(%%), U <us>, A <deg>, V <m/s>, "
                    "W <rad/s>, J <v> <w> combined, C auto, S stop, Q status, D pid, "
                    "T <0|1> telemetry(BT), N <name> bt-name, R <0|1> report, H help\r\n");
    return;
  }

  Cmd_Printf(src, "[ERR] unknown cmd '%s' (H for help)\r\n", cmd);
}
