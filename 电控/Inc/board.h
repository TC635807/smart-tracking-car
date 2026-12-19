#ifndef BOARD_H
#define BOARD_H
#include "stm32f1xx_hal.h"
#include <stdint.h>
typedef struct { int16_t left_ticks, right_ticks; float left_mps, right_mps; uint16_t left_raw, right_raw; } Feedback;
void Board_Init(void);
void Board_Output(int left, int right, int servo_us);
void Board_ReadFeedback(Feedback *f, float dt, float diameter, float ticks_per_rev);
int Board_StopRequested(void);
float Board_BatteryVoltage(void);
void Board_Send(const char *text);
void Board_UserInit(void);
void Board_UserPoll(void);
void App_Step(float dt);
void App_Telemetry(void);
extern UART_HandleTypeDef huart1;
void Error_Handler(void);
#endif
