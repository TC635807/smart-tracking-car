from pathlib import Path
import subprocess,tempfile
r=Path(__file__).resolve().parent
stub='#include <stdint.h>\ntypedef struct {int x;} UART_HandleTypeDef;\n'
test=r'''
#include "student_work.h"
#include <assert.h>
#include <string.h>
#include <stdio.h>
static char response[512];
void Board_Send(const char *s){strcpy(response,s);}
static int command(const char *s){char b[384];strcpy(b,s);return Config_Command(b);}
int main(void){
 CarParams old;
 assert(command("SET LEFT_MOTOR_PWM=1234")==1&&car_params.left_pwm==1234);
 assert(command("SET RIGHT_MOTOR_PWM=-1000,SERVO_PULSE_US=1650")==1);
 assert(car_params.right_pwm==-1000&&car_params.servo_pulse==1650);
 old=car_params;
 assert(command("SET LEFT_MOTOR_PWM=5,SERVO_ANGLE_DEG=31")==-1);
 assert(!memcmp(&old,&car_params,sizeof(old)));
 assert(command("SET LEFT_MOTOR_PWM=5,BAD=2")==-1);
 assert(!memcmp(&old,&car_params,sizeof(old)));
 assert(command("SET LEFT_MOTOR_PWM=1,LEFT_MOTOR_PWM=2")==-1);
 assert(command("SET SERVO_ANGLE_DEG=nan")==-1);
 assert(command("SET SERVO_CENTER_US=1500.5")==-1);
 assert(command("SET LEFT_MOTOR_PWM=9999999999999999999999999999")==-1);
 assert(command("SET LEFT_MOTOR_PWM=0,")==-1);
 assert(command("SET REMOTE_MAX_PWM=2000")==-1);
 assert(command("SET BLUETOOTH_DEVICE_NAME=bad name")==-1);
 assert(command("SET BLUETOOTH_DEVICE_NAME=1234567890123456789")==-1);
 old=car_params;
 assert(command("SET BLUETOOTH_DEVICE_NAME=NewCar")==-1);
 assert(strstr(response,"UNKNOWN_PARAM"));
 assert(!memcmp(&old,&car_params,sizeof(old)));
 assert(command("SET LEFT_MOTOR_PWM=500,BLUETOOTH_DEVICE_NAME=NewCar")==-1);
 assert(!memcmp(&old,&car_params,sizeof(old)));
 assert(command("SET LEFT_MOTOR_PWM=500,RIGHT_MOTOR_PWM=600,SERVO_CENTER_US=1490,SERVO_PULSE_US=1600")==1);
 assert(car_params.left_pwm==500&&car_params.servo_center==1490&&car_params.servo_pulse==1600);
 assert(command("GET")==0&&strstr(response,BLUETOOTH_DEVICE_NAME));
 assert(strstr(response,"SERVO_PULSE_US:1600"));
 assert(!strstr(response,"SERVO_ANGLE_DEG")&&!strstr(response,"SERVO_USE_PULSE"));
 assert(command("SET SERVO_USE_PULSE=1")==-1);
 assert(command("SET SERVO_PULSE_US=2201")==-1);
 puts("PASS single/batch/all parameters, atomic rejection, ranges, names, GET");return 0;
}
'''
with tempfile.TemporaryDirectory() as d:
 d=Path(d);(d/'stm32f1xx_hal.h').write_text(stub);(d/'test.c').write_text(test)
 exe=d/'test.exe'
 subprocess.run(['gcc','-pipe','-std=c99','-Wall','-Wextra','-Werror','-Wno-misleading-indentation',
  '-I'+str(d),'-I'+str(r/'Inc'),str(r/'Src/serial_config.c'),str(d/'test.c'),'-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
