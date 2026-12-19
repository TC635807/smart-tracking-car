"""Host test of the actual state machine and Bluetooth byte parser."""
from pathlib import Path
import tempfile,subprocess
r=Path(__file__).resolve().parent
stub='''#include <stdint.h>
typedef struct {int x;} UART_HandleTypeDef;
#define GPIOA 0
#define GPIO_PIN_0 0
#define GPIO_PIN_SET 1
int HAL_GPIO_ReadPin(int,int);
uint32_t HAL_GetTick(void);
'''
test=r'''
#include "student_work.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
static int l,r,s,stop;
static uint32_t now;
UART_HandleTypeDef huart1;
uint32_t HAL_GetTick(void){return now;}
int HAL_GPIO_ReadPin(int a,int b){(void)a;(void)b;return 0;}
void Board_Output(int a,int b,int c){l=a;r=b;s=c;Car_OutputState(a,b,c);}
int Board_StopRequested(void){return stop;}
void Board_ReadFeedback(Feedback*f,float a,float b,float c){(void)a;(void)b;(void)c;*f=(Feedback){0};}
void Board_Send(const char*s){(void)s;}
void Bluetooth_Init(void){Bluetooth_RemoteEnable(1);}
void OLED_Init(void){}
void OLED_Poll(void){}
void OLED_Update(float a,float b,int c,int d,int e,float f,int g){
 (void)a;(void)b;(void)c;(void)d;(void)e;(void)f;(void)g;
}
static void bytes(const char*s){while(*s) Bluetooth_ProcessByte((uint8_t)*s++);}
int main(void){
 Board_UserInit();App_Step(.005f);
 assert(!Car_Running()&&l==0&&r==0&&s==SERVO_CENTER_US);
 assert(!strcmp(Car_ModeText(),"Bluetooth"));
 bytes("AAAA");assert(!Bluetooth_Connected());
 bytes("A");assert(Bluetooth_Connected()&&Bluetooth_Direction()==0);
 assert(!strcmp(Car_ModeText(),"Bluetooth"));
 bytes("A");App_Step(.005f);assert(l==REMOTE_MAX_PWM&&r==REMOTE_MAX_PWM);
 bytes("Z");App_Step(.005f);assert(l==0&&r==0&&s==SERVO_CENTER_US);
 bytes("A");now=REMOTE_TIMEOUT_MS+1;App_Step(.005f);assert(l==0&&r==0);
 assert(!strcmp(Car_ModeText(),"Bluetooth"));
 bytes("+DISCONNECTED\r\n");assert(!Bluetooth_Connected()&&Bluetooth_Direction()==0);
 assert(!strcmp(Car_ModeText(),"Bluetooth"));
 bytes("+CONNECTED>>0x1234\r\n");assert(Bluetooth_Connected()&&Bluetooth_Direction()==0);
 assert(!strcmp(Car_ModeText(),"Bluetooth"));
 bytes("B");App_Step(.005f);assert(l==REMOTE_MAX_PWM&&s!=SERVO_CENTER_US);
 Car_KeySample(1,2000);Car_KeySample(0,2010);Car_KeySample(1,2020);
 assert(!Car_Running());Car_KeySample(1,2050);
 assert(Car_Running()&&!strcmp(Car_ModeText(),"PWM"));
 App_Step(.005f);assert(l==LEFT_MOTOR_PWM&&r==RIGHT_MOTOR_PWM&&s==SERVO_PULSE_US);
 bytes("AAAAAA");assert(!Bluetooth_Connected());
 Car_KeySample(1,2200);assert(Car_Running());
 Car_KeySample(0,2210);Car_KeySample(0,2240);Car_KeySample(1,2250);Car_KeySample(1,2280);
 assert(!Car_Running()&&l==0&&r==0&&s==SERVO_CENTER_US);
 assert(!strcmp(Car_ModeText(),"Bluetooth")&&Bluetooth_Direction()==0);
 App_Step(.005f);assert(l==0&&r==0);
 bytes("AAAAAA");App_Step(.005f);assert(l==REMOTE_MAX_PWM);
 stop=1;App_Step(.005f);assert(l==0&&r==0&&s==SERVO_CENTER_US);
 puts("PASS default Bluetooth, handshake/logs, directions, timeout, key modes, stale command clearing, stop");
 return 0;
}
'''
with tempfile.TemporaryDirectory() as d:
 d=Path(d);(d/'stm32f1xx_hal.h').write_text(stub);(d/'test.c').write_text(test)
 exe=d/'test.exe'
 subprocess.run(['gcc','-pipe','-std=c99','-Wall','-Wextra','-Werror','-Wno-misleading-indentation',
  '-I'+str(d),'-I'+str(r/'Inc'),str(r/'Src/app.c'),str(r/'Src/car_settings.c'),str(r/'Src/remote.c'),str(r/'Src/serial_config.c'),str(d/'test.c'),'-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
