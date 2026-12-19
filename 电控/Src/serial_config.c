#include "student_work.h"
#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <errno.h>
CarParams car_params={BLUETOOTH_DEVICE_NAME,LEFT_MOTOR_PWM,RIGHT_MOTOR_PWM,
 SERVO_CENTER_US,SERVO_PULSE_US};
static char *trim(char *s) {
 char *end;while(*s==' '||*s=='\t') ++s;
 end=s+strlen(s);while(end>s&&(end[-1]==' '||end[-1]=='\t')) *--end=0;
 return s;
}
static void report(void) {
 char text[384];
 snprintf(text,sizeof(text),"CFG BLUETOOTH_DEVICE_NAME:%s,LEFT_MOTOR_PWM:%d,RIGHT_MOTOR_PWM:%d,SERVO_CENTER_US:%d,SERVO_PULSE_US:%d\r\n",
 car_params.name,car_params.left_pwm,car_params.right_pwm,car_params.servo_center,
 car_params.servo_pulse);
 Board_Send(text);
}
/* Parse into a private copy. Never partially apply an invalid command. */
int Config_Command(char *line) {
 static const char *keys[]={"LEFT_MOTOR_PWM","RIGHT_MOTOR_PWM",
  "SERVO_CENTER_US","SERVO_PULSE_US"};
 CarParams next=car_params;unsigned seen=0,i;char *p=trim(line),*comma,*eq,*key,*value,*end;
 if(!strcmp(p,"GET")) {report();return 0;}
 if(strncmp(p,"SET ",4)) {Board_Send("ERR FORMAT: use SET key=value[,key=value] or GET\r\n");return -1;}
 p+=4;
 for(;;) {
  comma=strchr(p,',');if(comma) *comma=0;
  key=trim(p);eq=strchr(key,'=');
  if(!eq) goto format_error;
  *eq=0;key=trim(key);value=trim(eq+1);if(!*value) goto format_error;
  for(i=0;i<4;++i) if(!strcmp(key,keys[i])) break;
  if(i==4) {Board_Send("ERR UNKNOWN_PARAM\r\n");return -1;}
  if(seen&(1u<<i)) {Board_Send("ERR DUPLICATE_PARAM\r\n");return -1;}
  seen|=1u<<i;
  {
   long v,lo,hi;errno=0;v=strtol(value,&end,10);
   if(errno||end==value||*end) goto value_error;
   lo=(i==0||i==1)?-6900:800;hi=(i==0||i==1)?6900:2200;
   if(v<lo||v>hi) goto value_error;
   if(i==0) next.left_pwm=(int)v;else if(i==1) next.right_pwm=(int)v;
   else if(i==2) next.servo_center=(int)v;
   else next.servo_pulse=(int)v;
  }
  if(!comma) break;p=comma+1;
 }
 car_params=next;
 Board_Send("OK SET\r\n");
 return 1;
format_error:Board_Send("ERR FORMAT\r\n");return -1;
value_error:Board_Send("ERR VALUE_OR_RANGE\r\n");return -1;
}
