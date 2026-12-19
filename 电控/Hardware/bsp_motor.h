/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    bsp_motor.h
  * @brief   电机 PWM 驱动 + 舵机 PWM 控制
  ******************************************************************************
  * 硬件说明（WHEELTEC R1 AKM / STM32F103RCT6）：
  *   电机驱动 AT8236，每个电机两路逻辑输入：
  *     左电机 IN1=PA6(TIM3_CH1)  IN2=PA7(TIM3_CH2)
  *     右电机 IN3=PB0(TIM3_CH3)  IN4=PB1(TIM3_CH4)
  *   电机 PWM：72MHz / 7200 = 10kHz，ARR = 7199，CCR 0~7200 对应 0~100%
  *   舵机 PWM：PA8(TIM1_CH1)，默认 100Hz（1 个计数 = 1us），脉宽 800~2200us
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef __BSP_MOTOR_H
#define __BSP_MOTOR_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "tim.h"

/* ======================= 电机 PWM 参数 ======================= */
#define MOTOR_PWM_PERIOD        7200    /* ARR + 1，10kHz */
#define MOTOR_PWM_MAX           MOTOR_PWM_PERIOD
#define MOTOR_DUTY_FULL         1000    /* Motor_SetDuty 的满占空比 */
#define MOTOR_OUTPUT_PERIOD_MS  10u     /* 电机/舵机输出任务周期 ms */

/* ======================= 舵机 PWM 默认参数 ======================= */
#define SERVO_DEFAULT_MIN_US       800u    /* 最小脉宽 us */
#define SERVO_DEFAULT_MAX_US       2200u   /* 最大脉宽 us */
#define SERVO_DEFAULT_CENTER_US    1500u   /* 中位脉宽 us */
#define SERVO_DEFAULT_ANGLE_DEG    65.0f   /* 单边最大转角（度） */
#define SERVO_DEFAULT_FREQ_HZ      100u    /* 舵机 PWM 频率 Hz */

/* 舵机安装方向：本车上脉宽 > 1500us 实际向右打，和"正角度 = 左转"的约定相反，
 * 所以角度下发前乘 -1。串口 A、逆解、蓝牙遥控三处方向因此保持一致。
 * 换车或舵机装反方向再改一次时，把这里改成 +1.0f 即可。 */
#define SERVO_DIR_SIGN             (-1.0f)

/* 舵机频率允许范围（1 个计数 = 1us，ARR 必须 <= 65535） */
#define SERVO_MIN_FREQ_HZ          16u
#define SERVO_MAX_FREQ_HZ          1000u

/* ============================ 类型定义 ============================ */
typedef enum
{
  MOTOR_LEFT = 0,
  MOTOR_RIGHT
} Motor_Id;

typedef struct
{
  uint16_t min_us;        /* 最小脉宽，us */
  uint16_t max_us;        /* 最大脉宽，us */
  uint16_t center_us;     /* 中位脉宽，us */
  float    max_angle_deg; /* 单边最大转角，度 */
  uint32_t freq_hz;       /* PWM 频率，Hz */
} Servo_Params_t;

/* ============================ 电机接口 ============================ */
/**
  * @brief  启动 TIM3 四路 PWM 输出，并把电机置为滑行状态
  */
void Motor_Init(void);

/**
  * @brief  设置电机占空比（带方向）
  * @param  id   MOTOR_LEFT / MOTOR_RIGHT
  * @param  duty -1000 ~ +1000，正转为正；1000 表示 100% 占空比
  */
void Motor_SetDuty(Motor_Id id, int16_t duty);

/**
  * @brief  以百分比设置电机占空比
  * @param  percent -100.0 ~ +100.0
  */
void Motor_SetDutyPercent(Motor_Id id, float percent);

/**
  * @brief  直接设置 PWM 比较值（带方向）
  * @param  pwm -7200 ~ +7200，对应 CCR
  */
void Motor_SetPwm(Motor_Id id, int16_t pwm);

/**
  * @brief  读取当前 PWM 比较值（带方向）
  */
int16_t Motor_GetPwm(Motor_Id id);

/**
  * @brief  把左右电机当前目标 PWM 重新写入 TIM3
  * @note   由 FreeRTOS 电机输出任务周期调用，保证 PWM 持续输出
  */
void Motor_OutputUpdate(void);

/**
  * @brief  刹车：两路输入同时拉高（电机短接制动）
  */
void Motor_Brake(Motor_Id id);

/**
  * @brief  滑行：两路输入同时拉低（自由停车）
  */
void Motor_Coast(Motor_Id id);

/**
  * @brief  左右电机同时滑行停车
  */
void Motor_StopAll(void);

/* ============================ 舵机接口 ============================ */
/**
  * @brief  启动 TIM1_CH1 舵机 PWM，并输出中位脉宽
  */
void Servo_Init(void);

/**
  * @brief  直接设置舵机脉宽
  * @param  pulse_us 脉宽，自动限制在 [min_us, max_us]
  */
void Servo_SetPulseUs(uint16_t pulse_us);

/**
  * @brief  按角度设置舵机（线性映射到配置的脉宽范围）
  * @param  angle_deg 角度，正值/负值分别向两侧，范围 ±max_angle_deg
  */
void Servo_SetAngleDeg(float angle_deg);

/**
  * @brief  修改舵机 PWM 参数（脉宽范围、中位、角度范围、频率）
  * @note   会立即重新配置定时器并保持当前脉宽不越界
  */
void Servo_SetParams(const Servo_Params_t *params);

/**
  * @brief  读取当前舵机参数
  */
void Servo_GetParams(Servo_Params_t *params);

/**
  * @brief  单独修改舵机 PWM 频率（保持 1us 分辨率）
  * @param  freq_hz 16 ~ 1000 Hz，常用 50Hz / 100Hz / 300Hz
  */
void Servo_SetFrequencyHz(uint32_t freq_hz);

/**
  * @brief  读取当前舵机脉宽，us
  */
uint16_t Servo_GetPulseUs(void);

/**
  * @brief  把舵机当前目标脉宽重新写入 TIM1_CH1
  * @note   由 FreeRTOS 电机输出任务周期调用，保证舵机信号持续输出
  */
void Servo_OutputUpdate(void);

#ifdef __cplusplus
}
#endif

#endif /* __BSP_MOTOR_H */
