/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    bsp_encoder.h
  * @brief   编码器读取与轮速换算（TIM4 左轮 / TIM8 右轮，编码器模式）
  ******************************************************************************
  * 硬件说明（WHEELTEC R1 AKM / STM32F103RCT6）：
  *   左轮编码器 A/B 相 -> PB6 / PB7 -> TIM4_CH1 / TIM4_CH2
  *   右轮编码器 A/B 相 -> PC6 / PC7 -> TIM8_CH1 / TIM8_CH2
  *   13 线霍尔编码器，电机减速比 30，四倍频计数：
  *     每圈计数 = 13 * 2（两相）* 2（上下沿）* 30 = 1560
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef __BSP_ENCODER_H
#define __BSP_ENCODER_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "tim.h"

/* ======================= 可修改的机械参数 ======================= */
/* 编码器每转（轮子转一圈）的计数值：13线 * 2相 * 4倍频 * 30减速比 */
#define ENCODER_COUNTS_PER_REV      1560.0f
/* 轮子直径，单位 m（R1 AKM 为 0.048 m，车轮更换后按实际修改） */
#define ENCODER_WHEEL_DIAMETER_M    0.0480f
/* 轮子周长，单位 m */
#define ENCODER_WHEEL_PERIMETER_M   (3.14159265f * ENCODER_WHEEL_DIAMETER_M)

/* 速度采样周期（ms），与 FreeRTOS 测速任务周期保持一致 */
#define ENCODER_SAMPLE_PERIOD_MS    5u

/* 速度一阶低通滤波系数：0~1，越小越平滑但响应越慢；设为 1.0f 关闭滤波 */
#define ENCODER_SPEED_FILTER_ALPHA  0.35f

/* 编码器方向：若实测前进时速度为负，把对应值改成 -1 即可 */
#define ENCODER_LEFT_DIR            (+1)
#define ENCODER_RIGHT_DIR           (-1)

/* ============================ 类型定义 ============================ */
typedef enum
{
  ENCODER_LEFT = 0,   /* TIM4 */
  ENCODER_RIGHT       /* TIM8 */
} Encoder_Id;

typedef struct
{
  float   speed_mps;       /* 滤波后轮速，单位 m/s，前进为正 */
  float   speed_raw_mps;   /* 未滤波轮速，单位 m/s */
  float   speed_mmps;      /* 滤波后轮速，单位 mm/s */
  float   rpm;             /* 轮子转速，单位 r/min */
  int16_t delta_counts;    /* 本次采样周期内的计数增量（带方向） */
  int32_t total_counts;    /* 累计计数（带方向） */
} Encoder_Data_t;

/* ============================ 函数接口 ============================ */
/**
  * @brief  启动 TIM4/TIM8 编码器接口并把计数器清零
  * @note   需在调度器启动前或任意任务中调用一次
  */
void Encoder_Init(void);

/**
  * @brief  读取编码器自上次读取以来的计数增量（带方向）
  * @note   内部使用独立的差分基准，不会清零计数器，也不会影响
  *         Encoder_UpdateSpeed() 的测速结果，可与测速任务同时使用
  */
int16_t Encoder_ReadDelta(Encoder_Id id);

/**
  * @brief  读取累计计数（带方向）
  * @note   累计值由 Encoder_UpdateSpeed() 更新，即需要测速任务在运行
  */
int32_t Encoder_GetTotalCounts(Encoder_Id id);

/**
  * @brief  清零累计计数（不改变当前速度值）
  */
void Encoder_Reset(Encoder_Id id);

/**
  * @brief  采样一次编码器并换算成轮速，需按 ENCODER_SAMPLE_PERIOD_MS 周期调用
  * @note   推荐放在 FreeRTOS 任务中每 5ms 调用一次（见 freertos.c 的 MotorSampleTask）
  */
void Encoder_UpdateSpeed(void);

float Encoder_GetSpeedMps(Encoder_Id id);      /* 滤波后 m/s */
float Encoder_GetSpeedMmps(Encoder_Id id);     /* 滤波后 mm/s */
float Encoder_GetSpeedRawMps(Encoder_Id id);   /* 原始 m/s */
float Encoder_GetRpm(Encoder_Id id);           /* r/min */
int16_t Encoder_GetDeltaCounts(Encoder_Id id); /* 最近一次采样的计数增量 */

/**
  * @brief  一次性获取全部数据（结构体拷贝，避免读取过程中数据被任务更新）
  */
void Encoder_GetSnapshot(Encoder_Id id, Encoder_Data_t *out);

#ifdef __cplusplus
}
#endif

#endif /* __BSP_ENCODER_H */
