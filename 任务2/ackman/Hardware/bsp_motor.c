/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    bsp_motor.c
  * @brief   电机 PWM 驱动 + 舵机 PWM 控制
  ******************************************************************************
  */
/* USER CODE END Header */

#include "bsp_motor.h"

/* 电机安装方向：实测某个轮子前进方向相反时，把对应符号取反即可 */
#define MOTOR_LEFT_SIGN     (-1)
#define MOTOR_RIGHT_SIGN    (+1)

#define SERVO_TIM           (&htim1)
#define SERVO_TIM_CHANNEL   TIM_CHANNEL_1
#define SERVO_TIM_CLK_HZ    72000000u

static int16_t s_last_pwm[2];                    /* 用户视角的最近一次 PWM 指令 */
static uint8_t s_brake[2];                       /* 1 = 当前处于刹车状态 */
static uint8_t s_coast[2];                       /* 1 = 当前处于滑行状态 */
static Servo_Params_t s_servo_params =
{
  SERVO_DEFAULT_MIN_US,
  SERVO_DEFAULT_MAX_US,
  SERVO_DEFAULT_CENTER_US,
  SERVO_DEFAULT_ANGLE_DEG,
  SERVO_DEFAULT_FREQ_HZ
};
static uint16_t s_servo_pulse_us = SERVO_DEFAULT_CENTER_US;
static uint8_t  s_servo_ready;

/* ============================ 内部函数 ============================ */
/* 把带方向的 PWM 值写到 AT8236 的两路输入 */
static void motor_write(Motor_Id id, int32_t pwm)
{
  uint32_t in1;
  uint32_t in2;

  if (pwm > MOTOR_PWM_MAX)
  {
    pwm = MOTOR_PWM_MAX;
  }
  else if (pwm < -MOTOR_PWM_MAX)
  {
    pwm = -MOTOR_PWM_MAX;
  }

  /* 与例程 Set_Pwm() 完全一致：
   *   pwm > 0：IN1 = 7200 - pwm，IN2 = 7200（IN2 恒高，IN1 PWM，慢衰减）
   *   pwm < 0：IN1 = 7200，IN2 = 7200 + pwm
   *   pwm = 0：IN1 = IN2 = 7200（刹车，与例程一致）
   */
  if (pwm >= 0)
  {
    in1 = (uint32_t)(MOTOR_PWM_PERIOD - pwm);
    in2 = (uint32_t)MOTOR_PWM_PERIOD;
  }
  else
  {
    in1 = (uint32_t)MOTOR_PWM_PERIOD;
    in2 = (uint32_t)(MOTOR_PWM_PERIOD + pwm);
  }

  if (id == MOTOR_LEFT)
  {
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, in1);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, in2);
  }
  else
  {
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, in1);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, in2);
  }
}

/* 重新配置舵机定时器频率，保持 1 个计数 = 1us */
static void servo_apply_frequency(uint32_t freq_hz)
{
  uint32_t period;
  uint32_t max_freq;

  if (freq_hz < SERVO_MIN_FREQ_HZ)
  {
    freq_hz = SERVO_MIN_FREQ_HZ;
  }
  if (freq_hz > SERVO_MAX_FREQ_HZ)
  {
    freq_hz = SERVO_MAX_FREQ_HZ;
  }

  /* 周期必须大于最大脉宽，否则脉宽会超过 100% */
  if (s_servo_params.max_us > 0u)
  {
    max_freq = 1000000u / (s_servo_params.max_us + 1u);
    if (max_freq < SERVO_MIN_FREQ_HZ)
    {
      max_freq = SERVO_MIN_FREQ_HZ;
    }
    if (freq_hz > max_freq)
    {
      freq_hz = max_freq;
    }
  }

  period = 1000000u / freq_hz;          /* 1us 分辨率下的周期计数 */
  if (period < 2u)
  {
    period = 2u;
  }
  if (period > 65536u)
  {
    period = 65536u;
  }

  /* PSC = 71 -> 72MHz / 72 = 1MHz，1 计数 = 1us */
  htim1.Init.Prescaler = (SERVO_TIM_CLK_HZ / 1000000u) - 1u;
  htim1.Init.Period    = period - 1u;

  __HAL_TIM_SET_PRESCALER(SERVO_TIM, htim1.Init.Prescaler);
  __HAL_TIM_SET_AUTORELOAD(SERVO_TIM, htim1.Init.Period);
  SERVO_TIM->Instance->EGR = TIM_EGR_UG;   /* 立即装载 PSC/ARR */

  s_servo_params.freq_hz = freq_hz;
}

/* ============================ 电机接口 ============================ */
void Motor_Init(void)
{
  (void)HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
  (void)HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
  (void)HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);
  (void)HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);

  Motor_StopAll();
}

void Motor_SetPwm(Motor_Id id, int16_t pwm)
{
  int16_t  command = pwm;
  int32_t  output;

  if (id == MOTOR_LEFT)
  {
    if (command > MOTOR_PWM_MAX)  command = MOTOR_PWM_MAX;
    if (command < -MOTOR_PWM_MAX) command = -MOTOR_PWM_MAX;
    output = (int32_t)command * MOTOR_LEFT_SIGN;
  }
  else if (id == MOTOR_RIGHT)
  {
    if (command > MOTOR_PWM_MAX)  command = MOTOR_PWM_MAX;
    if (command < -MOTOR_PWM_MAX) command = -MOTOR_PWM_MAX;
    output = (int32_t)command * MOTOR_RIGHT_SIGN;
  }
  else
  {
    return;
  }

  s_last_pwm[id] = command;
  s_brake[id] = 0u;
  s_coast[id] = 0u;
  motor_write(id, output);
}

void Motor_SetDuty(Motor_Id id, int16_t duty)
{
  int32_t pwm;

  if (duty > MOTOR_DUTY_FULL)
  {
    duty = MOTOR_DUTY_FULL;
  }
  else if (duty < -MOTOR_DUTY_FULL)
  {
    duty = -MOTOR_DUTY_FULL;
  }

  pwm = ((int32_t)duty * MOTOR_PWM_PERIOD) / MOTOR_DUTY_FULL;
  Motor_SetPwm(id, (int16_t)pwm);
}

void Motor_SetDutyPercent(Motor_Id id, float percent)
{
  float duty;

  /* Keep the driver limit independent of student PID helpers.
   * Stop on NaN before converting the percentage to an integer. */
  if (percent != percent)
  {
    percent = 0.0f;
  }
  else if (percent > 100.0f)
  {
    percent = 100.0f;
  }
  else if (percent < -100.0f)
  {
    percent = -100.0f;
  }

  duty = percent * ((float)MOTOR_DUTY_FULL / 100.0f);
  Motor_SetDuty(id, (int16_t)duty);
}

int16_t Motor_GetPwm(Motor_Id id)
{
  if ((id == MOTOR_LEFT) || (id == MOTOR_RIGHT))
  {
    return s_last_pwm[id];
  }
  return 0;
}

void Motor_OutputUpdate(void)
{
  /* 刹车 / 滑行状态需要保持，否则 10ms 后会被默认输出覆盖 */
  if (s_brake[MOTOR_LEFT])
  {
    Motor_Brake(MOTOR_LEFT);
  }
  else if (s_coast[MOTOR_LEFT])
  {
    Motor_Coast(MOTOR_LEFT);
  }
  else
  {
    Motor_SetPwm(MOTOR_LEFT, s_last_pwm[MOTOR_LEFT]);
  }

  if (s_brake[MOTOR_RIGHT])
  {
    Motor_Brake(MOTOR_RIGHT);
  }
  else if (s_coast[MOTOR_RIGHT])
  {
    Motor_Coast(MOTOR_RIGHT);
  }
  else
  {
    Motor_SetPwm(MOTOR_RIGHT, s_last_pwm[MOTOR_RIGHT]);
  }
}

void Motor_Brake(Motor_Id id)
{
  if (id == MOTOR_LEFT)
  {
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, MOTOR_PWM_PERIOD);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, MOTOR_PWM_PERIOD);
  }
  else if (id == MOTOR_RIGHT)
  {
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, MOTOR_PWM_PERIOD);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, MOTOR_PWM_PERIOD);
  }
  else
  {
    return;
  }
  s_last_pwm[id] = 0;
  s_brake[id] = 1u;
  s_coast[id] = 0u;
}

void Motor_Coast(Motor_Id id)
{
  if (id == MOTOR_LEFT)
  {
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0u);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, 0u);
  }
  else if (id == MOTOR_RIGHT)
  {
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, 0u);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, 0u);
  }
  else
  {
    return;
  }
  s_last_pwm[id] = 0;
  s_brake[id] = 0u;
  s_coast[id] = 1u;
}

void Motor_StopAll(void)
{
  Motor_Coast(MOTOR_LEFT);
  Motor_Coast(MOTOR_RIGHT);
}

/* ============================ 舵机接口 ============================ */
void Servo_Init(void)
{
  (void)HAL_TIM_PWM_Start(SERVO_TIM, SERVO_TIM_CHANNEL);

  s_servo_params.min_us       = SERVO_DEFAULT_MIN_US;
  s_servo_params.max_us       = SERVO_DEFAULT_MAX_US;
  s_servo_params.center_us    = SERVO_DEFAULT_CENTER_US;
  s_servo_params.max_angle_deg = SERVO_DEFAULT_ANGLE_DEG;
  s_servo_params.freq_hz      = SERVO_DEFAULT_FREQ_HZ;

  servo_apply_frequency(s_servo_params.freq_hz);

  s_servo_pulse_us = s_servo_params.center_us;
  __HAL_TIM_SET_COMPARE(SERVO_TIM, SERVO_TIM_CHANNEL, s_servo_pulse_us);
  s_servo_ready = 1u;
}

void Servo_SetPulseUs(uint16_t pulse_us)
{
  if (!s_servo_ready)
  {
    return;
  }

  if (pulse_us < s_servo_params.min_us)
  {
    pulse_us = s_servo_params.min_us;
  }
  else if (pulse_us > s_servo_params.max_us)
  {
    pulse_us = s_servo_params.max_us;
  }

  s_servo_pulse_us = pulse_us;
  __HAL_TIM_SET_COMPARE(SERVO_TIM, SERVO_TIM_CHANNEL, pulse_us);
}

void Servo_SetAngleDeg(float angle_deg)
{
  float pulse;

  if (!s_servo_ready)
  {
    return;
  }

  /* 机械方向修正：本车正脉宽向右打，取反后正角度才是左转（见 bsp_motor.h） */
  angle_deg *= SERVO_DIR_SIGN;

  if (angle_deg > s_servo_params.max_angle_deg)
  {
    angle_deg = s_servo_params.max_angle_deg;
  }
  else if (angle_deg < -s_servo_params.max_angle_deg)
  {
    angle_deg = -s_servo_params.max_angle_deg;
  }

  if (s_servo_params.max_angle_deg <= 0.0f)
  {
    return;
  }

  if (angle_deg >= 0.0f)
  {
    pulse = (float)s_servo_params.center_us
          + (angle_deg / s_servo_params.max_angle_deg)
          * ((float)s_servo_params.max_us - (float)s_servo_params.center_us);
  }
  else
  {
    pulse = (float)s_servo_params.center_us
          + (angle_deg / s_servo_params.max_angle_deg)
          * ((float)s_servo_params.center_us - (float)s_servo_params.min_us);
  }

  Servo_SetPulseUs((uint16_t)(pulse + 0.5f));
}

void Servo_SetParams(const Servo_Params_t *params)
{
  Servo_Params_t temp;

  if (params == NULL)
  {
    return;
  }

  temp = *params;

  /* 参数合法性检查 */
  if (temp.min_us < 100u)   temp.min_us = 100u;
  if (temp.max_us > 10000u) temp.max_us = 10000u;
  if (temp.min_us >= temp.max_us)
  {
    temp.max_us = temp.min_us + 1u;
  }
  if (temp.center_us < temp.min_us) temp.center_us = temp.min_us;
  if (temp.center_us > temp.max_us) temp.center_us = temp.max_us;
  if (temp.max_angle_deg <= 0.0f) temp.max_angle_deg = SERVO_DEFAULT_ANGLE_DEG;

  s_servo_params = temp;
  s_servo_ready  = 1u;

  servo_apply_frequency(temp.freq_hz);

  if (s_servo_pulse_us < s_servo_params.min_us)
  {
    s_servo_pulse_us = s_servo_params.min_us;
  }
  else if (s_servo_pulse_us > s_servo_params.max_us)
  {
    s_servo_pulse_us = s_servo_params.max_us;
  }
  __HAL_TIM_SET_COMPARE(SERVO_TIM, SERVO_TIM_CHANNEL, s_servo_pulse_us);
}

void Servo_GetParams(Servo_Params_t *params)
{
  if (params != NULL)
  {
    *params = s_servo_params;
  }
}

void Servo_SetFrequencyHz(uint32_t freq_hz)
{
  servo_apply_frequency(freq_hz);
  __HAL_TIM_SET_COMPARE(SERVO_TIM, SERVO_TIM_CHANNEL, s_servo_pulse_us);
}

uint16_t Servo_GetPulseUs(void)
{
  return s_servo_pulse_us;
}

void Servo_OutputUpdate(void)
{
  if (s_servo_ready)
  {
    __HAL_TIM_SET_COMPARE(SERVO_TIM, SERVO_TIM_CHANNEL, s_servo_pulse_us);
  }
}
