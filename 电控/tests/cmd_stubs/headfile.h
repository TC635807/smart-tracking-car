#ifndef CMD_TEST_HEAD
#define CMD_TEST_HEAD
#include <stdint.h>
#include "pid.h"
#include "task2.h"
#define SPEED_CONTROL_MODE 2
#define PWM_MODE 1
typedef struct {float TARGET_RPM,REAL_RPM,RPM;int Motor_Mode;} TestMotor;
typedef struct {float speed,angular_speed,target_speed,target_angular_speed;uint8_t manual_motor,manual_servo;} TestChassis;
typedef struct {uint16_t min_us,max_us;float max_angle_deg;} Servo_Params_t;
extern TestMotor CAR_MOTOR[2];extern PID_T MOTOR_PID_RPM[2];extern TestChassis chassis;
void Bluetooth_Send(const uint8_t *p,uint16_t n);
void Debug_SendString(const char *p);
uint16_t Servo_GetPulseUs(void);void Servo_GetParams(Servo_Params_t *p);
void Servo_SetPulseUs(uint16_t p);void Servo_SetAngleDeg(float d);
uint8_t Bluetooth_AtSetName(const char *n,char *r,uint16_t len);void Bluetooth_Reset(void);
typedef enum {ENCODER_LEFT=0,ENCODER_RIGHT=1} Encoder_Id;
typedef enum {ENCODER_SPEED_RAW=0,ENCODER_SPEED_LPF=1,ENCODER_SPEED_WINDOW=2} Encoder_SpeedMode_t;
#define ENCODER_SAMPLE_PERIOD_MS 5u
void Encoder_Reset(Encoder_Id id);
void Encoder_SetSpeedMode(Encoder_SpeedMode_t mode);
Encoder_SpeedMode_t Encoder_GetSpeedMode(void);
void Encoder_SetLpfAlpha(float alpha);
float Encoder_GetLpfAlpha(void);
void Encoder_SetWindowSize(uint8_t win_size);
uint8_t Encoder_GetWindowSize(void);
#endif
