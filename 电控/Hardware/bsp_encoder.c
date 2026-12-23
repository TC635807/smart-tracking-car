/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    bsp_encoder.c
  * @brief   编码器读取与轮速换算
  ******************************************************************************
  */
/* USER CODE END Header */

#include "bsp_encoder.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

/* ============================ 内部变量 ============================ */
typedef struct
{
  TIM_HandleTypeDef *htim;
  int8_t             dir;   /* +1 / -1，用于修正安装方向 */
} Encoder_Hw_t;

static const Encoder_Hw_t s_hw[2] =
{
  { &htim4, ENCODER_LEFT_DIR  },   /* 左轮：TIM4 CH1/CH2 -> PB6/PB7 */
  { &htim8, ENCODER_RIGHT_DIR }    /* 右轮：TIM8 CH1/CH2 -> PC6/PC7 */
};

static uint16_t       s_update_last[2];   /* 测速任务上次的计数器值 */
static uint16_t       s_read_last[2];     /* Encoder_ReadDelta 的独立基准 */
static int32_t        s_total[2];         /* 累计计数（带方向） */
static Encoder_Data_t s_data[2];          /* 速度数据 */
static uint32_t       s_last_tick;        /* 上次采样时刻 */
static uint8_t        s_first_sample[2];  /* 首次采样标志（用于滤波初值） */
static uint8_t        s_inited;

/* 测速毛刺改善算法配置与内部状态（支持串口在线无扰切换） */
static volatile Encoder_SpeedMode_t s_speed_mode = ENCODER_SPEED_RAW;
static volatile float               s_lpf_alpha  = ENCODER_SPEED_FILTER_ALPHA;
static volatile uint8_t             s_win_size   = ENCODER_WIN_SIZE_DEFAULT;
static float    s_lpf_rpm[2];
static int16_t  s_win_delta[2][ENCODER_WIN_SIZE_MAX];
static uint16_t s_win_dt_ms[2][ENCODER_WIN_SIZE_MAX];
static uint8_t  s_win_head[2];
static uint8_t  s_win_count[2];

/* 读取一次计数器：计算相对 last 的增量并把 last 更新为当前值 */
static int16_t encoder_delta(Encoder_Id id, uint16_t *last)
{
  uint16_t now;
  int16_t  delta;

  now   = (uint16_t)__HAL_TIM_GET_COUNTER(s_hw[id].htim);
  delta = (int16_t)(now - *last);   /* 16 位计数器自动回绕 */
  *last = now;

  return (int16_t)(delta * s_hw[id].dir);
}

/* ============================ 接口实现 ============================ */
void Encoder_Init(void)
{
  taskENTER_CRITICAL();

  /* 启动编码器接口（CH1、CH2 都使能） */
  (void)HAL_TIM_Encoder_Start(s_hw[ENCODER_LEFT].htim,  TIM_CHANNEL_1);
  (void)HAL_TIM_Encoder_Start(s_hw[ENCODER_LEFT].htim,  TIM_CHANNEL_2);
  (void)HAL_TIM_Encoder_Start(s_hw[ENCODER_RIGHT].htim, TIM_CHANNEL_1);
  (void)HAL_TIM_Encoder_Start(s_hw[ENCODER_RIGHT].htim, TIM_CHANNEL_2);

  __HAL_TIM_SET_COUNTER(s_hw[ENCODER_LEFT].htim,  0);
  __HAL_TIM_SET_COUNTER(s_hw[ENCODER_RIGHT].htim, 0);

  s_update_last[ENCODER_LEFT]  = 0;
  s_update_last[ENCODER_RIGHT] = 0;
  s_read_last[ENCODER_LEFT]    = 0;
  s_read_last[ENCODER_RIGHT]   = 0;
  s_total[ENCODER_LEFT]        = 0;
  s_total[ENCODER_RIGHT]       = 0;
  s_first_sample[ENCODER_LEFT]  = 1;
  s_first_sample[ENCODER_RIGHT] = 1;
  s_speed_mode                  = ENCODER_SPEED_RAW;
  s_lpf_alpha                   = ENCODER_SPEED_FILTER_ALPHA;
  s_win_size                    = ENCODER_WIN_SIZE_DEFAULT;
  memset(s_lpf_rpm, 0, sizeof(s_lpf_rpm));
  memset(s_win_delta, 0, sizeof(s_win_delta));
  memset(s_win_dt_ms, 0, sizeof(s_win_dt_ms));
  memset(s_win_head, 0, sizeof(s_win_head));
  memset(s_win_count, 0, sizeof(s_win_count));
  memset(s_data, 0, sizeof(s_data));

  s_last_tick = HAL_GetTick();
  s_inited    = 1;

  taskEXIT_CRITICAL();
}

int16_t Encoder_ReadDelta(Encoder_Id id)
{
  int16_t delta;

  if ((id != ENCODER_LEFT) && (id != ENCODER_RIGHT))
  {
    return 0;
  }

  taskENTER_CRITICAL();
  delta = encoder_delta(id, &s_read_last[id]);
  taskEXIT_CRITICAL();

  return delta;
}

int32_t Encoder_GetTotalCounts(Encoder_Id id)
{
  int32_t total;

  if ((id != ENCODER_LEFT) && (id != ENCODER_RIGHT))
  {
    return 0;
  }

  taskENTER_CRITICAL();
  total = s_total[id];
  taskEXIT_CRITICAL();

  return total;
}

void Encoder_Reset(Encoder_Id id)
{
  if ((id != ENCODER_LEFT) && (id != ENCODER_RIGHT))
  {
    return;
  }

  taskENTER_CRITICAL();
  s_total[id] = 0;
  s_data[id].total_counts = 0;
  s_data[id].delta_counts = 0;
  taskEXIT_CRITICAL();
}

void Encoder_UpdateSpeed(void)
{
  uint32_t now;
  uint32_t dt_ms;
  float    dt_s;
  int16_t  delta[2];
  int32_t  total[2];
  uint8_t  i;

  if (!s_inited)
  {
    return;
  }

  now   = HAL_GetTick();
  dt_ms = now - s_last_tick;
  if (dt_ms == 0u)
  {
    return;   /* 同一毫秒内重复调用，保持上次结果 */
  }
  s_last_tick = now;

  taskENTER_CRITICAL();
  delta[ENCODER_LEFT]   = encoder_delta(ENCODER_LEFT,  &s_update_last[ENCODER_LEFT]);
  delta[ENCODER_RIGHT]  = encoder_delta(ENCODER_RIGHT, &s_update_last[ENCODER_RIGHT]);
  s_total[ENCODER_LEFT]  += delta[ENCODER_LEFT];
  s_total[ENCODER_RIGHT] += delta[ENCODER_RIGHT];
  total[ENCODER_LEFT]   = s_total[ENCODER_LEFT];
  total[ENCODER_RIGHT]  = s_total[ENCODER_RIGHT];
  taskEXIT_CRITICAL();

  dt_s = (float)dt_ms / 1000.0f;

  {
    Encoder_SpeedMode_t mode = s_speed_mode;
    float alpha = s_lpf_alpha;
    uint8_t win_n = s_win_size;
    if (win_n < ENCODER_WIN_SIZE_MIN) { win_n = ENCODER_WIN_SIZE_MIN; }
    if (win_n > ENCODER_WIN_SIZE_MAX) { win_n = ENCODER_WIN_SIZE_MAX; }

    for (i = 0u; i < 2u; i++)
    {
      float rev;
      float raw_mps;
      float raw_rpm;
      float lpf_rpm;
      float win_rpm;
      float active_rpm;
      float active_mps;
      int32_t sum_delta = 0;
      uint32_t sum_dt_ms = 0u;
      uint8_t n_used;
      uint8_t k;
      uint8_t pos;

      /* 0) 原始 5ms M法测速（改进前基线） */
      rev     = (float)delta[i] / ENCODER_COUNTS_PER_REV;
      raw_mps = rev * ENCODER_WHEEL_PERIMETER_M / dt_s;
      raw_rpm = (rev / dt_s) * 60.0f;

      /* 1) 方法一：一阶低通滤波 (IIR LPF) */
      if (s_first_sample[i] != 0u)
      {
        lpf_rpm = raw_rpm;
        s_first_sample[i] = 0u;
      }
      else
      {
        lpf_rpm = alpha * raw_rpm + (1.0f - alpha) * s_lpf_rpm[i];
      }
      s_lpf_rpm[i] = lpf_rpm;

      /* 2) 方法二：多周期滑动窗口计数测速 (Sliding-Window M-Method) */
      pos = s_win_head[i];
      s_win_delta[i][pos] = delta[i];
      s_win_dt_ms[i][pos] = (dt_ms > 65535u) ? 65535u : (uint16_t)dt_ms;
      s_win_head[i] = (uint8_t)((pos + 1u) % ENCODER_WIN_SIZE_MAX);
      if (s_win_count[i] < ENCODER_WIN_SIZE_MAX)
      {
        s_win_count[i]++;
      }

      n_used = (s_win_count[i] < win_n) ? s_win_count[i] : win_n;
      for (k = 0u; k < n_used; k++)
      {
        uint8_t idx = (uint8_t)((pos + ENCODER_WIN_SIZE_MAX - k) % ENCODER_WIN_SIZE_MAX);
        sum_delta += (int32_t)s_win_delta[i][idx];
        sum_dt_ms += (uint32_t)s_win_dt_ms[i][idx];
      }
      if (sum_dt_ms > 0u)
      {
        win_rpm = ((float)sum_delta / ENCODER_COUNTS_PER_REV)
                  / ((float)sum_dt_ms / 1000.0f) * 60.0f;
      }
      else
      {
        win_rpm = raw_rpm;
      }

      /* 按当前模式选择送入 PID 的生效转速 */
      if (mode == ENCODER_SPEED_LPF)
      {
        active_rpm = lpf_rpm;
      }
      else if (mode == ENCODER_SPEED_WINDOW)
      {
        active_rpm = win_rpm;
      }
      else
      {
        active_rpm = raw_rpm;
      }
      active_mps = active_rpm * ENCODER_WHEEL_PERIMETER_M / 60.0f;

      taskENTER_CRITICAL();
      s_data[i].delta_counts  = delta[i];
      s_data[i].total_counts  = total[i];
      s_data[i].speed_raw_mps = raw_mps;
      s_data[i].speed_mps     = active_mps;
      s_data[i].speed_mmps    = active_mps * 1000.0f;
      s_data[i].rpm_raw       = raw_rpm;
      s_data[i].rpm_lpf       = lpf_rpm;
      s_data[i].rpm_win       = win_rpm;
      s_data[i].rpm           = active_rpm;
      taskEXIT_CRITICAL();
    }
  }
}

float Encoder_GetSpeedMps(Encoder_Id id)
{
  float value = 0.0f;

  if ((id == ENCODER_LEFT) || (id == ENCODER_RIGHT))
  {
    taskENTER_CRITICAL();
    value = s_data[id].speed_mps;
    taskEXIT_CRITICAL();
  }
  return value;
}

float Encoder_GetSpeedMmps(Encoder_Id id)
{
  float value = 0.0f;

  if ((id == ENCODER_LEFT) || (id == ENCODER_RIGHT))
  {
    taskENTER_CRITICAL();
    value = s_data[id].speed_mmps;
    taskEXIT_CRITICAL();
  }
  return value;
}

float Encoder_GetSpeedRawMps(Encoder_Id id)
{
  float value = 0.0f;

  if ((id == ENCODER_LEFT) || (id == ENCODER_RIGHT))
  {
    taskENTER_CRITICAL();
    value = s_data[id].speed_raw_mps;
    taskEXIT_CRITICAL();
  }
  return value;
}

float Encoder_GetRpm(Encoder_Id id)
{
  float value = 0.0f;

  if ((id == ENCODER_LEFT) || (id == ENCODER_RIGHT))
  {
    taskENTER_CRITICAL();
    value = s_data[id].rpm;
    taskEXIT_CRITICAL();
  }
  return value;
}

float Encoder_GetRpmRaw(Encoder_Id id)
{
  float value = 0.0f;

  if ((id == ENCODER_LEFT) || (id == ENCODER_RIGHT))
  {
    taskENTER_CRITICAL();
    value = s_data[id].rpm_raw;
    taskEXIT_CRITICAL();
  }
  return value;
}

void Encoder_SetSpeedMode(Encoder_SpeedMode_t mode)
{
  if ((mode != ENCODER_SPEED_RAW) && (mode != ENCODER_SPEED_LPF) && (mode != ENCODER_SPEED_WINDOW))
  {
    mode = ENCODER_SPEED_RAW;
  }
  taskENTER_CRITICAL();
  s_speed_mode = mode;
  taskEXIT_CRITICAL();
}

Encoder_SpeedMode_t Encoder_GetSpeedMode(void)
{
  return s_speed_mode;
}

void Encoder_SetLpfAlpha(float alpha)
{
  if (alpha < ENCODER_LPF_ALPHA_MIN)
  {
    alpha = ENCODER_LPF_ALPHA_MIN;
  }
  else if (alpha > ENCODER_LPF_ALPHA_MAX)
  {
    alpha = ENCODER_LPF_ALPHA_MAX;
  }
  taskENTER_CRITICAL();
  s_lpf_alpha = alpha;
  taskEXIT_CRITICAL();
}

float Encoder_GetLpfAlpha(void)
{
  return s_lpf_alpha;
}

void Encoder_SetWindowSize(uint8_t win_size)
{
  if (win_size < ENCODER_WIN_SIZE_MIN)
  {
    win_size = ENCODER_WIN_SIZE_MIN;
  }
  else if (win_size > ENCODER_WIN_SIZE_MAX)
  {
    win_size = ENCODER_WIN_SIZE_MAX;
  }
  taskENTER_CRITICAL();
  s_win_size = win_size;
  taskEXIT_CRITICAL();
}

uint8_t Encoder_GetWindowSize(void)
{
  return s_win_size;
}

int16_t Encoder_GetDeltaCounts(Encoder_Id id)
{
  int16_t value = 0;

  if ((id == ENCODER_LEFT) || (id == ENCODER_RIGHT))
  {
    taskENTER_CRITICAL();
    value = s_data[id].delta_counts;
    taskEXIT_CRITICAL();
  }
  return value;
}

void Encoder_GetSnapshot(Encoder_Id id, Encoder_Data_t *out)
{
  if ((out == NULL) || ((id != ENCODER_LEFT) && (id != ENCODER_RIGHT)))
  {
    return;
  }

  taskENTER_CRITICAL();
  *out = s_data[id];
  taskEXIT_CRITICAL();
}
