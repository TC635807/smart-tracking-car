#ifndef STUDENT_WORK_H
#define STUDENT_WORK_H
#include "board.h"
#include "car_config.h"
#include "car_runtime.h"
#include "car_internal.h"
void Bluetooth_Init(void);
int Bluetooth_Direction(void);
int Car_ServoPulse(float degrees);
int Car_Running(void);
void Car_KeySample(int pressed,uint32_t now);
const char *Bluetooth_Name(void);
void Car_OutputState(int left,int right,int servo);
float Car_PulseAngle(int pulse);
void OLED_Init(void);
void OLED_Poll(void);
void OLED_Update(float left_rpm,float right_rpm,int left_pwm,int right_pwm,int servo,float angle,int running);
const char *Car_ModeText(void);
int Bluetooth_Connected(void);
void Bluetooth_ProcessByte(uint8_t byte);
void Bluetooth_RemoteEnable(int enabled);
#endif
