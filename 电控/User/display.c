#include "headfile.h"
#include "bsp_oled.h"
#include "FreeRTOS.h"
#include "task.h"

/* 舵机没有角度反馈：按当前配置将实际下发脉宽反算成指令角度，正值为左转。 */
static float display_servo_angle(uint16_t pulse, const Servo_Params_t *p)
{
 float delta=(float)pulse-(float)p->center_us;
 float span=(delta>=0.0f)?(float)p->max_us-p->center_us:(float)p->center_us-p->min_us;
 if(span<=0.0f) return 0.0f;
 return delta*p->max_angle_deg/span*SERVO_DIR_SIGN;
}

void Display_Init(void)
{
 /* 必须在调度器启动后调用：OLED复位需要HAL_Delay，避免调度前临界区屏蔽时基。 */
 OLED_Init();
}

void Display_Process(void)
{
 static uint32_t last_refresh;
 static uint8_t first=1u;
 OLED_Status status;
 Servo_Params_t servo;
 Camera_Status_t cam;
 uint32_t now=HAL_GetTick();
 unsigned i;
 if(first || (uint32_t)(now-last_refresh)>=100u) {
  first=0u;last_refresh=now;
  memset(&status,0,sizeof(status));
  Camera_GetStatus(&cam);
  /* 原子采集快照后再做格式化与传输，不在临界区刷新屏幕。 */
  taskENTER_CRITICAL();
  strncpy(status.bluetooth_name,Bluetooth_Name(),sizeof(status.bluetooth_name)-1u);
  status.connected=Bluetooth_Connected();
  status.cam_active=cam.active;
  status.cam_emergency=cam.emergency;
  status.cam_mode=(uint8_t)cam.mode;
  status.cam_rx_bytes=cam.rx_bytes;
  status.cam_rx_frames=cam.rx_frames;
  status.cmd_vx=chassis.target_speed;
  status.cmd_vz=(chassis.ctrl_mode==(uint8_t)CHASSIS_CTRL_CAMERA)
               ?chassis.camera_steer_rad:chassis.target_steer_rad;
  status.incremental=(MOTOR_PID_RPM[0].mode==PID_Incremental);
  for(i=0;i<2u;i++) {
   status.duty[i]=(float)Motor_GetPwm((Motor_Id)i)*100.0f/MOTOR_PWM_PERIOD;
   status.speed[i]=Encoder_GetSpeedMps((Encoder_Id)i);
   status.gains[i][0]=MOTOR_PID_RPM[i].kp;
   status.gains[i][1]=MOTOR_PID_RPM[i].ki;
   status.gains[i][2]=MOTOR_PID_RPM[i].kd;
  }
  status.servo_us=Servo_GetPulseUs();Servo_GetParams(&servo);
  taskEXIT_CRITICAL();
  status.servo_deg=display_servo_angle(status.servo_us,&servo);
  OLED_Update(&status);
 }
 /* 每次只发16字节，约64次调用完成一帧，避免整屏阻塞控制。 */
 OLED_Poll();
}
