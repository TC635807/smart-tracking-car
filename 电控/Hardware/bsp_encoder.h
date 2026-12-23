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
/* 轮子直径，单位 m（实测 8.35 cm） */
#define ENCODER_WHEEL_DIAMETER_M    0.0835f
/* 轮子周长，单位 m */
#define ENCODER_WHEEL_PERIMETER_M   (3.14159265f * ENCODER_WHEEL_DIAMETER_M)

/* 速度采样周期（ms），与 FreeRTOS 测速任务周期保持一致 */
#define ENCODER_SAMPLE_PERIOD_MS    5u

/* 速度一阶低通滤波系数：0~1，越小越平滑但响应越慢；设为 1.0f 关闭滤波 */
#define ENCODER_SPEED_FILTER_ALPHA  0.25f
#define ENCODER_LPF_ALPHA_MIN       0.02f
#define ENCODER_LPF_ALPHA_MAX       1.00f

/* 滑动窗口多周期计数测速参数：窗口长度 W（单位：5ms 采样周期数） */
#define ENCODER_WIN_SIZE_DEFAULT    4u     /* 默认 4 * 5ms = 20ms 滑动窗口 */
#define ENCODER_WIN_SIZE_MIN        1u
#define ENCODER_WIN_SIZE_MAX        20u

/* 编码器方向：若实测前进时速度为负，把对应值改成 -1 即可 */
#define ENCODER_LEFT_DIR            (+1)
#define ENCODER_RIGHT_DIR           (-1)

/* ============================ 类型定义 ============================ */
typedef enum
{
  ENCODER_LEFT = 0,   /* TIM4 */
  ENCODER_RIGHT       /* TIM8 */
} Encoder_Id;

typedef enum
{
  ENCODER_SPEED_RAW = 0,     /* 0: 原始 5ms M法测速（改进前基线，与任务二原工程一致） */
  ENCODER_SPEED_LPF = 1,     /* 1: 方法一 - 一阶低通滤波 (IIR LPF) */
  ENCODER_SPEED_WINDOW = 2   /* 2: 方法二 - 多周期滑动窗口计数测速 (Sliding-Window M-Method) */
} Encoder_SpeedMode_t;

typedef struct
{
  float   speed_mps;       /* 当前生效轮速，单位 m/s，前进为正 */
  float   speed_raw_mps;   /* 原始 5ms M法未滤波轮速，单位 m/s */
  float   speed_mmps;      /* 当前生效轮速，单位 mm/s */
  float   rpm;             /* 当前生效轮子转速，单位 r/min（送入 PID 闭环） */
  float   rpm_raw;         /* 原始 5ms M法转速，单位 r/min */
  float   rpm_lpf;         /* 方法一：一阶低通滤波转速，单位 r/min */
  float   rpm_win;         /* 方法二：滑动窗口计数测速转速，单位 r/min */
  int16_t delta_counts;    /* 本次 5ms 采样周期内的计数增量（带方向） */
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

float Encoder_GetSpeedMps(Encoder_Id id);      /* 当前生效 m/s */
float Encoder_GetSpeedMmps(Encoder_Id id);     /* 当前生效 mm/s */
float Encoder_GetSpeedRawMps(Encoder_Id id);   /* 原始 5ms m/s */
float Encoder_GetRpm(Encoder_Id id);           /* 当前生效 r/min（送入 PID） */
float Encoder_GetRpmRaw(Encoder_Id id);        /* 原始 5ms r/min */
int16_t Encoder_GetDeltaCounts(Encoder_Id id); /* 最近一次 5ms 采样的计数增量 */

/* 测速改善方法在线切换（RAM 生效，支持串口 F / FA / FW 指令） */
void Encoder_SetSpeedMode(Encoder_SpeedMode_t mode);
Encoder_SpeedMode_t Encoder_GetSpeedMode(void);
void Encoder_SetLpfAlpha(float alpha);
float Encoder_GetLpfAlpha(void);
void Encoder_SetWindowSize(uint8_t win_size);
uint8_t Encoder_GetWindowSize(void);

/**
  * @brief  一次性获取全部数据（结构体拷贝，避免读取过程中数据被任务更新）
  */
void Encoder_GetSnapshot(Encoder_Id id, Encoder_Data_t *out);

#ifdef __cplusplus
}
#endif

#endif /* __BSP_ENCODER_H */
