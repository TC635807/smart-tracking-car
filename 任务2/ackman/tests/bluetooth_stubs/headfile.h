#ifndef BT_TEST_HEAD
#define BT_TEST_HEAD
#include <stdint.h>
#include <stddef.h>
typedef struct { void *Instance; struct {uint32_t BaudRate;} Init; } UART_HandleTypeDef;
#define USART3 ((void *)3)
extern UART_HandleTypeDef huart3;
#define SPEED_CONTROL_MODE 2
#define PWM_MODE 1
typedef struct { float TARGET_RPM, REAL_RPM, RPM; int Motor_Mode; } TestMotor;
typedef struct { float pout,iout,dout,output,last_output; uint8_t first_flag; } TestPid;
typedef struct { float target_speed,target_angular_speed; uint8_t manual_motor,manual_servo; } TestChassis;
extern TestMotor CAR_MOTOR[2];
extern TestPid MOTOR_PID_RPM[2];
extern TestChassis chassis;
uint32_t HAL_GetTick(void);
uint32_t osKernelGetTickCount(void);
void osDelay(uint32_t ms);
int HAL_UART_Receive_IT(UART_HandleTypeDef *u,uint8_t *p,uint16_t n);
int HAL_UART_Transmit(UART_HandleTypeDef *u,uint8_t *p,uint16_t n,uint32_t timeout);
#define __HAL_UART_CLEAR_OREFLAG(u) ((void)(u))
void Debug_Printf(const char *fmt,...);
#define CMD_SRC_BT 1
void Cmd_ExecLine(int src,char *line);
int Cmd_TelemetryEnabled(void);
#endif
