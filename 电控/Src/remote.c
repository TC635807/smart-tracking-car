#include "student_work.h"
#include <string.h>
static volatile int enabled=1,connected,direction;
static volatile uint32_t last_command;
static unsigned forward_count,log_used;
static int in_log,log_overflow;
static char log_line[80];
void Bluetooth_RemoteEnable(int on) {
 enabled=0;connected=direction=0;forward_count=0;
 log_used=0;in_log=log_overflow=0;last_command=0;
 enabled=on;
}
int Bluetooth_Connected(void) {return connected;}
int Bluetooth_Direction(void) {
 return !enabled||!connected||(uint32_t)(HAL_GetTick()-last_command)>REMOTE_TIMEOUT_MS?0:direction;
}
void Bluetooth_ProcessByte(uint8_t ch) {
 if(!enabled) return;
 /* 状态日志不能当作APP方向字节，例如CONNECTED中的D/E。 */
 if(ch=='+') {in_log=1;log_used=0;log_overflow=0;forward_count=0;}
 if(in_log) {
  if(ch=='\r'||ch=='\n') {
   log_line[log_used]=0;
   if(!log_overflow) {
    if(strstr(log_line,"DISCONNECT")) {connected=direction=0;forward_count=0;}
    else if(strstr(log_line,"CONNECTED")) {connected=1;direction=0;}
   }
   in_log=0;log_used=0;
  } else if(log_used<sizeof(log_line)-1) log_line[log_used++]=(char)ch;
  else log_overflow=1;
  return;
 }
 if(!connected) {
  /* 与原工程相同：连续五个A接管；第五个本身不驱动车轮。 */
  if(ch=='A') {if(++forward_count==5) {connected=1;forward_count=0;direction=0;}}
  else forward_count=0;
  return;
 }
 if(ch>='A'&&ch<='H') {direction=ch-'A'+1;last_command=HAL_GetTick();}
 else if(ch=='Z'||ch==0) {direction=0;last_command=HAL_GetTick();}
}
