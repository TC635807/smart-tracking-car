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

  for (i = 0u; i < 2u; i++)
  {
    float rev;
    float raw_mps;
    float filtered;

    rev     = (float)delta[i] / ENCODER_COUNTS_PER_REV;   /* 本周期轮子转过的圈数 */
    raw_mps = rev * ENCODER_WHEEL_PERIMETER_M / dt_s;     /* m/s */

    if (s_first_sample[i] != 0u)
    {
      filtered = raw_mps;                                 /* 首帧直接用原始值 */
      s_first_sample[i] = 0u;
    }
    else
    {
      filtered = ENCODER_SPEED_FILTER_ALPHA * raw_mps
               + (1.0f - ENCODER_SPEED_FILTER_ALPHA) * s_data[i].speed_mps;
    }

    taskENTER_CRITICAL();
    s_data[i].delta_counts  = delta[i];
    s_data[i].total_counts  = total[i];
    s_data[i].speed_raw_mps = raw_mps;
    s_data[i].speed_mps     = filtered;
    s_data[i].speed_mmps    = filtered * 1000.0f;
    s_data[i].rpm           = (rev / dt_s) * 60.0f;
    taskEXIT_CRITICAL();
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
