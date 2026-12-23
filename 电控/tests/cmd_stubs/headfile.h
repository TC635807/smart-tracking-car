#ifndef CMD_TEST_HEAD
#define CMD_TEST_HEAD
#include <stdint.h>
#include "pid.h"
#include "task2.h"
#define SPEED_CONTROL_MODE 2
#define PWM_MODE 1
#define CHASSIS_CTRL_YAW_RATE 0
typedef struct {float TARGET_RPM,REAL_RPM,RPM;int Motor_Mode;} TestMotor;
typedef struct {float speed,angular_speed,target_speed,target_angular_speed;uint8_t manual_motor,manual_servo,ctrl_mode;} TestChassis;
typedef struct {uint16_t min_us,max_us;float max_angle_deg;} Servo_Params_t;
typedef struct {
  uint8_t enabled, active, emergency;
  int mode;
  float vx_mps, vz_rad;
  uint32_t rx_bytes, rx_frames, rx_errors, bad_frames, last_frame_ms;
} Camera_Status_t;
extern TestMotor CAR_MOTOR[2];extern PID_T MOTOR_PID_RPM[2];extern TestChassis chassis;
void Bluetooth_Send(const uint8_t *p,uint16_t n);
void Debug_SendString(const char *p);
uint16_t Servo_GetPulseUs(void);void Servo_GetParams(Servo_Params_t *p);
void Servo_SetPulseUs(uint16_t p);void Servo_SetAngleDeg(float d);
uint8_t Bluetooth_AtSetName(const char *n,char *r,uint16_t len);void Bluetooth_Reset(void);
void Camera_ReleaseControl(void);void Camera_SetEnabled(uint8_t enable);
void Camera_GetStatus(Camera_Status_t *out);const char *Camera_LinkText(void);
#endif
