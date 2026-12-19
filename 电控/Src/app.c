#include "student_work.h"
#include <stdio.h>
static Feedback feedback;
static int actual_left,actual_right,actual_servo=SERVO_CENTER_US;
void Car_OutputState(int l,int r,int s) {actual_left=l;actual_right=r;actual_servo=s;}
static int running,key_raw,key_stable;
static uint32_t key_changed;
int Car_Running(void) {return running;}
const char *Car_ModeText(void) {return running?"PWM":"Bluetooth";}
void Car_KeySample(int pressed,uint32_t now) {
 if(pressed!=key_raw) {key_raw=pressed;key_changed=now;}
 if(key_stable!=key_raw&&(uint32_t)(now-key_changed)>=KEY_DEBOUNCE_MS) {
  key_stable=key_raw;
  if(key_stable) {running=!running;Bluetooth_RemoteEnable(!running);Board_Output(0,0,car_params.servo_center);}
 }
}
void Board_UserInit(void) {OLED_Init();Bluetooth_Init();}
void Board_UserPoll(void) {Car_KeySample(HAL_GPIO_ReadPin(GPIOA,GPIO_PIN_0)==GPIO_PIN_SET,HAL_GetTick());OLED_Poll();}
void App_Step(float dt) {
 int l=car_params.left_pwm,r=car_params.right_pwm,s;
 s=car_params.servo_pulse;
 Board_ReadFeedback(&feedback,dt,WHEEL_DIAMETER_M,ENCODER_TICKS_PER_REV);
 if(Board_StopRequested()) {running=0;Bluetooth_RemoteEnable(1);Board_Output(0,0,car_params.servo_center);return;}
 if(!running) {
  int d=Bluetooth_Direction();l=r=0;s=car_params.servo_center;
  if(d==1||d==2||d==8) l=r=REMOTE_MAX_PWM;
  if(d==4||d==5||d==6) l=r=-REMOTE_MAX_PWM;
  if(d==2||d==3||d==4) s=Car_ServoPulse(-REMOTE_STEER_DEG);
  if(d==6||d==7||d==8) s=Car_ServoPulse(REMOTE_STEER_DEG);
 }
 Board_Output(l,r,s);
}
void App_Telemetry(void) {
 char text[320];
 snprintf(text,sizeof(text),"Time_ms:%lu,Enc_Left:%u,Enc_Right:%u,V_Left:%.4fm/s,V_Right:%.4fm/s\r\n",(unsigned long)HAL_GetTick(),(unsigned)feedback.left_raw,(unsigned)feedback.right_raw,feedback.left_mps,feedback.right_mps,running);
 Board_Send(text);
 OLED_Update(feedback.left_mps,feedback.right_mps,
             actual_left,actual_right,actual_servo,Car_PulseAngle(actual_servo),running);
}
