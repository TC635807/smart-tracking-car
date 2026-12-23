/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "headfile.h"
#include "cmd.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* 蓝牙任务轮询周期（ms） */
#define BLUETOOTH_TASK_PERIOD_MS    10u
/* 循迹任务占位周期（ms） */
#define LINE_FOLLOW_TASK_PERIOD_MS  10u

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
/* 编码器周期采样任务：每 5ms 读取一次左右轮编码器并换算轮速 */
osThreadId_t motorSampleTaskHandle;
const osThreadAttr_t motorSampleTask_attributes = {
  .name = "motorSample",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};

/* 串口任务：命令解析 + 编码器/轮速上报 */
osThreadId_t encoderReportTaskHandle;
const osThreadAttr_t encoderReportTask_attributes = {
  .name = "encReport",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityLow,
};

/* 电机 / 舵机输出任务：周期把目标 PWM 写给硬件 */
osThreadId_t motorOutputTaskHandle;
const osThreadAttr_t motorOutputTask_attributes = {
  .name = "motorOutput",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};

/* 蓝牙任务：遥控字节 + '!' 命令解析 + PID 遥测帧 */
osThreadId_t bluetoothTaskHandle;
const osThreadAttr_t bluetoothTask_attributes = {
  .name = "bluetooth",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

/* 循迹任务：预留，暂为空任务 */
osThreadId_t lineFollowTaskHandle;
const osThreadAttr_t lineFollowTask_attributes = {
  .name = "lineFollow",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "oled",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
void StartMotorSampleTask(void *argument);
void StartEncoderReportTask(void *argument);
void StartMotorOutputTask(void *argument);
void StartBluetoothTask(void *argument);
void StartLineFollowTask(void *argument);
/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* 创建编码器采样任务 */
  motorSampleTaskHandle = osThreadNew(StartMotorSampleTask, NULL, &motorSampleTask_attributes);
  /* 创建串口上报任务与电机输出任务 */
  encoderReportTaskHandle = osThreadNew(StartEncoderReportTask, NULL, &encoderReportTask_attributes);
  motorOutputTaskHandle = osThreadNew(StartMotorOutputTask, NULL, &motorOutputTask_attributes);
  /* 蓝牙指令任务与循迹任务（循迹逻辑暂未实现） */
  bluetoothTaskHandle = osThreadNew(StartBluetoothTask, NULL, &bluetoothTask_attributes);
  lineFollowTaskHandle = osThreadNew(StartLineFollowTask, NULL, &lineFollowTask_attributes);
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN StartDefaultTask */
  Display_Init();
  for(;;)
  {
    Display_Process();
    osDelay(1);
  }
  /* USER CODE END StartDefaultTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
/**
  * @brief  编码器周期采样任务
  * @note   每 5ms 调用一次 Encoder_UpdateSpeed()，轮速结果通过
  *         Encoder_GetSpeedMps() / Encoder_GetSpeedMmps() 读取。
  */
void StartMotorSampleTask(void *argument)
{
  TickType_t last_wake;
  (void)argument;

  last_wake = xTaskGetTickCount();
  for (;;)
  {
    Encoder_UpdateSpeed();
	CAR_MOTOR[0].REAL_RPM = Encoder_GetRpm(ENCODER_LEFT);
	CAR_MOTOR[1].REAL_RPM = Encoder_GetRpm(ENCODER_RIGHT);
	Chassis_ForwardKinematics();   /* 正解：实测轮速 -> 直接更新 chassis */
	
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(ENCODER_SAMPLE_PERIOD_MS));
  }
}

/**
  * @brief  串口任务：命令解析 + 编码器/轮速上报
  * @note   每 10ms 解析一次 USART1 收到的命令（H/P/U/A/V/W/C/S/Q/R），
  *         每 100ms 上报编码器计数、轮速和底盘状态（可用 R 0 关掉）。
  */
void StartEncoderReportTask(void *argument)
{
  TickType_t last_wake;
  uint32_t report_div = 0u;
  (void)argument;

  last_wake = xTaskGetTickCount();
  for (;;)
  {
    /* 1. 解析串口命令（H/P/U/A/V/W/C/S/Q/R） */
    Debug_Uart_Process();

    /* 2. 周期上报：模式 3（SPD 100Hz）每 10ms 上报一次；模式 1/2 每 50ms 上报一次 */
    if (Cmd_ReportEnabled() == 3u)
    {
      report_div = 0u;
      Debug_Uart_ReportPeriodic();
    }
    else
    {
      report_div++;
      if (report_div >= (UART_ENCODER_REPORT_PERIOD_MS / UART_CMD_SCAN_PERIOD_MS))
      {
        report_div = 0u;
        Debug_Uart_ReportPeriodic();
      }
    }

    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(UART_CMD_SCAN_PERIOD_MS));
  }
}


/**
  * @brief  电机 / 舵机输出任务
  * @note   每 10ms 把当前目标值重新写入 TIM3（左右电机 PWM）和 TIM1_CH1（舵机 PWM），
  *         保证两路 PWM 持续输出。以后加闭环控制时，控制律直接写在这个循环里：
  *             Motor_SetDutyPercent(MOTOR_LEFT, pid_out);
  *             Servo_SetAngleDeg(steer_angle);
  */
void StartMotorOutputTask(void *argument)
{
  TickType_t last_wake;
  (void)argument;

  last_wake = xTaskGetTickCount();
  for (;;)
  {
	//测试电机pwm
//	CAR_MOTOR[0].TARGET_RPM = 100.0;
//	CAR_MOTOR[1].TARGET_RPM = 0.0;
	  
//    Motor_SetDuty(MOTOR_LEFT, 300);             // 千分比：-1000 ~ +1000
//    Motor_SetPwm(MOTOR_LEFT, 2160);             // 直接写 CCR：-7200 ~ +7200
	  
	//测试舵机pwm
//    Servo_SetAngleDeg(0.0);   					// 最直观：-60.0 ~ +60.0 (°)
//	Servo_SetPulseUs(1500); 					// 直接写 CCR：800 ~ +2200
	  
	Chassis_InverseKinematics();
	Motor_Control();
    Motor_OutputUpdate();   /* 左右电机 PWM -> TIM3 */
    Servo_OutputUpdate();   /* 舵机脉宽 -> TIM1_CH1 */
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(MOTOR_OUTPUT_PERIOD_MS));
  }
}

/**
  * @brief  蓝牙任务
  * @note   每 10ms 处理一次 USART3：
  *           - 单字节遥控 0x41~0x48 / 0x5A
  *           - "!P 30" / "!U 1500" / "!V 0.3" / "!Q" / "!D" / "!T 1" 等 ASCII 命令
  *           - !T 1 打开后每 100ms 发送一帧 PID 遥测（AA 55 开头）
  */
void StartBluetoothTask(void *argument)
{
  TickType_t last_wake;
  (void)argument;

  last_wake = xTaskGetTickCount();
  for (;;)
  {
    /* 遥控字节 + '!' 命令解析 */
    Bluetooth_Process();
    /* PID 遥测帧（!T 1 打开后每 100ms 一帧） */
    Bluetooth_TelemetryTick();

    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(BLUETOOTH_TASK_PERIOD_MS));
  }
}

/**
  * @brief  循迹任务（占位，逻辑暂不实现）
  * @note   以后在这里读循迹传感器并修正 chassis.target_speed / target_angular_speed。
  */
void StartLineFollowTask(void *argument)
{
  TickType_t last_wake;
  (void)argument;

  last_wake = xTaskGetTickCount();
  for (;;)
  {

    /* TODO: 巡线逻辑，暂不实现 */

    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(LINE_FOLLOW_TASK_PERIOD_MS));
  }
}
/* USER CODE END Application */

