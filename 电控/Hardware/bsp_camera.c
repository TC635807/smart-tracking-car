/**
  ******************************************************************************
  * @file    bsp_camera.c
  * @brief   任务三 K210 视觉上位机通信驱动（UART4 / PC11-RX / 115200-8-N-1）
  ******************************************************************************
  */

#include "bsp_camera.h"

#include <string.h>

#ifndef CAMERA_HOST_TEST
#include "headfile.h"
#include "usart.h"
#include "FreeRTOS.h"
#include "task.h"
#endif

/* ============================ 内部变量 ============================ */
#ifndef CAMERA_HOST_TEST
static uint8_t s_rx_byte;
static uint8_t s_rx_buf[CAMERA_RX_BUF_SIZE];
#endif
static volatile uint16_t s_rx_head;
static volatile uint16_t s_rx_tail;

static uint8_t  s_frame[CAMERA_FRAME_LEN];
static uint8_t  s_frame_len;
static uint32_t s_last_byte_ms;

static Camera_Status_t s_status;
static uint8_t s_has_new_cmd;

/* ============================ 内部工具 ============================ */
#ifndef CAMERA_HOST_TEST
static int camera_pop_byte(void)
{
  int value;
  if (s_rx_head == s_rx_tail)
  {
    return -1;
  }
  value = (int)s_rx_buf[s_rx_tail];
  s_rx_tail = (uint16_t)((s_rx_tail + 1u) % CAMERA_RX_BUF_SIZE);
  return value;
}

static void camera_apply_to_chassis(const Camera_Status_t *st)
{
  uint8_t i;

  taskENTER_CRITICAL();
  chassis.ctrl_mode        = CHASSIS_CTRL_CAMERA;
  chassis.camera_mode      = (uint8_t)st->mode;
  chassis.target_speed     = st->emergency ? 0.0f : st->vx_mps;
  chassis.camera_steer_rad = st->vz_rad;
  chassis.target_angular_speed = 0.0f;
  chassis.manual_motor     = 0u;
  chassis.manual_servo     = 0u;

  if (st->emergency != 0u)
  {
    for (i = 0u; i < 2u; i++)
    {
      CAR_MOTOR[i].Motor_Mode = MOTO_OFF;
      CAR_MOTOR[i].TARGET_RPM = 0.0f;
      CAR_MOTOR[i].RPM        = 0.0f;
      MOTOR_PID_RPM[i].first_flag  = 1u;
      MOTOR_PID_RPM[i].pout        = 0.0f;
      MOTOR_PID_RPM[i].iout        = 0.0f;
      MOTOR_PID_RPM[i].dout        = 0.0f;
      MOTOR_PID_RPM[i].output      = 0.0f;
      MOTOR_PID_RPM[i].last_output = 0.0f;
    }
  }
  else
  {
    CAR_MOTOR[0].Motor_Mode = SPEED_CONTROL_MODE;
    CAR_MOTOR[1].Motor_Mode = SPEED_CONTROL_MODE;
  }
  taskEXIT_CRITICAL();
}
#endif

/* ============================ 协议解析状态机 ============================ */
uint8_t Camera_FeedByte(uint8_t byte, uint32_t now_ms)
{
  uint8_t i;
  uint8_t checksum = 0u;
  int16_t vx_raw;
  int16_t vz_raw;

  /* 超过 50ms 未收到下一字节，认为上一半残帧超时，重新同步帧头 */
  if ((s_frame_len > 0u) && ((uint32_t)(now_ms - s_last_byte_ms) > CAMERA_BYTE_TIMEOUT_MS))
  {
    s_frame_len = 0u;
  }
  s_last_byte_ms = now_ms;

  if ((s_frame_len == 0u) && (byte != CAMERA_FRAME_HEAD))
  {
    return 0u;
  }

  s_frame[s_frame_len++] = byte;
  if (s_frame_len < CAMERA_FRAME_LEN)
  {
    return 0u;
  }

  for (i = 0u; i < 9u; i++)
  {
    checksum ^= s_frame[i];
  }

  if ((s_frame[0] != CAMERA_FRAME_HEAD) ||
      (s_frame[1] != CAMERA_PROTOCOL_TAG) ||
      (s_frame[2] > (uint8_t)CAMERA_MODE_LEFT) ||
      (s_frame[5] != 0x00u) ||
      (s_frame[6] != 0x00u) ||
      (s_frame[9] != checksum) ||
      (s_frame[10] != CAMERA_FRAME_TAIL))
  {
    /* 滑动窗口重同步：丢弃最旧字节，允许流内任意偏移立刻重新对齐 */
    s_status.bad_frames++;
    for (i = 0u; i < (CAMERA_FRAME_LEN - 1u); i++)
    {
      s_frame[i] = s_frame[i + 1u];
    }
    s_frame_len = CAMERA_FRAME_LEN - 1u;
    /* 跳过直到下一个可能的 0x7B 帧头，避免无效滑动浪费时间 */
    while ((s_frame_len > 0u) && (s_frame[0] != CAMERA_FRAME_HEAD))
    {
      for (i = 0u; i < (s_frame_len - 1u); i++)
      {
        s_frame[i] = s_frame[i + 1u];
      }
      s_frame_len--;
    }
    return 0u;
  }

  s_frame_len = 0u;

  vx_raw = (int16_t)(((uint16_t)s_frame[3] << 8) | (uint16_t)s_frame[4]);
  vz_raw = (int16_t)(((uint16_t)s_frame[7] << 8) | (uint16_t)s_frame[8]);

  /* 数值合法性检查：拒绝越界命令，保留上次合法值（支持负速度倒车揉库） */
  if ((vx_raw < -CAMERA_MAX_SPEED_MMPS) || (vx_raw > CAMERA_MAX_SPEED_MMPS) ||
      (vz_raw < -CAMERA_MAX_STEER_MRAD) || (vz_raw > CAMERA_MAX_STEER_MRAD))
  {
    s_status.bad_frames++;
    return 0u;
  }

  s_status.rx_frames++;
  s_status.last_frame_ms = now_ms;
  s_status.mode      = (Camera_Mode_t)s_frame[2];
  s_status.vx_mps    = (float)vx_raw * 0.001f;
  s_status.vz_rad    = (float)vz_raw * 0.001f;
  s_status.emergency = (vx_raw == 0) ? 1u : 0u;
  if (s_status.enabled != 0u)
  {
    s_status.active = 1u;
    s_has_new_cmd   = 1u;
  }

  return 1u;
}

/* ============================ 公共接口 ============================ */
void Camera_Init(void)
{
  memset(&s_status, 0, sizeof(s_status));
  s_status.enabled = 1u;
  s_rx_head      = 0u;
  s_rx_tail      = 0u;
  s_frame_len    = 0u;
  s_last_byte_ms = 0u;
  s_has_new_cmd  = 0u;

#ifndef CAMERA_HOST_TEST
  (void)HAL_UART_Receive_IT(&huart4, &s_rx_byte, 1u);
#endif
}

void Camera_Process(void)
{
#ifndef CAMERA_HOST_TEST
  int ch;
  uint32_t now_ms = HAL_GetTick();

  while ((ch = camera_pop_byte()) >= 0)
  {
    (void)Camera_FeedByte((uint8_t)ch, now_ms);
  }

  if (s_has_new_cmd != 0u)
  {
    s_has_new_cmd = 0u;
    if (s_status.enabled != 0u)
    {
      camera_apply_to_chassis(&s_status);
    }
  }
  else if ((s_status.active != 0u) && (s_status.emergency == 0u) &&
           ((uint32_t)(now_ms - s_status.last_frame_ms) > CAMERA_LINK_TIMEOUT_MS))
  {
    /* 超过 1 秒未收到上位机新帧：自动切入安全停车并回中舵机 */
    s_status.emergency = 1u;
    s_status.vx_mps    = 0.0f;
    s_status.vz_rad    = 0.0f;
    camera_apply_to_chassis(&s_status);
  }
#endif
}

void Camera_SetEnabled(uint8_t enable)
{
  s_status.enabled = (enable != 0u) ? 1u : 0u;
  if (s_status.enabled == 0u)
  {
    s_status.active = 0u;
    s_has_new_cmd   = 0u;
  }
}

uint8_t Camera_IsEnabled(void)
{
  return s_status.enabled;
}

void Camera_ReleaseControl(void)
{
  s_status.active = 0u;
  s_has_new_cmd   = 0u;
}

void Camera_GetStatus(Camera_Status_t *out)
{
  if (out == NULL)
  {
    return;
  }
#ifndef CAMERA_HOST_TEST
  taskENTER_CRITICAL();
#endif
  *out = s_status;
#ifndef CAMERA_HOST_TEST
  taskEXIT_CRITICAL();
#endif
}

const char *Camera_LinkText(void)
{
  if (s_status.active != 0u)
  {
    return (s_status.emergency != 0u) ? "C4:STOP" : "C4:RUN";
  }
  if ((s_status.rx_bytes > 0u) && (s_status.rx_frames == 0u))
  {
    return "C4:BYTES";
  }
  if (s_status.rx_frames > 0u)
  {
    return (s_status.emergency != 0u) ? "C4:IDLE" : "C4:HOLD";
  }
  return "LINKING...";
}

/* ============================ HAL 回调 ============================ */
#ifndef CAMERA_HOST_TEST
void Camera_RxCallback(UART_HandleTypeDef *huart)
{
  uint16_t next;

  if (huart->Instance != UART4)
  {
    return;
  }

  s_status.rx_bytes++;
  next = (uint16_t)((s_rx_head + 1u) % CAMERA_RX_BUF_SIZE);
  if (next != s_rx_tail)
  {
    s_rx_buf[s_rx_head] = s_rx_byte;
    s_rx_head = next;
  }

  (void)HAL_UART_Receive_IT(&huart4, &s_rx_byte, 1u);
}

void Camera_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance != UART4)
  {
    return;
  }

  s_status.rx_errors++;
  __HAL_UART_CLEAR_OREFLAG(huart);
  __HAL_UART_CLEAR_FEFLAG(huart);
  __HAL_UART_CLEAR_NEFLAG(huart);
  __HAL_UART_CLEAR_PEFLAG(huart);
  (void)HAL_UART_Receive_IT(&huart4, &s_rx_byte, 1u);
}
#endif
