#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "main.h"
#include "../Hardware/bsp_oled.c"
GPIO_TypeDef test_b,test_c;
void HAL_GPIO_Init(GPIO_TypeDef *p,GPIO_InitTypeDef *g){(void)p;(void)g;}
void HAL_Delay(uint32_t ms){(void)ms;}
uint32_t HAL_GetTick(void){return 0;}
int main(int argc,char **argv){
 OLED_Status s={0};char line[96];
 strcpy(s.bluetooth_name,"ClassCar");
 OLED_FormatLine(&s,0,0,line,sizeof(line));assert(strcmp(line,"CAM:LINKING...")==0);assert(strlen(line)<=21);
 s.cam_rx_bytes=22;
 OLED_FormatLine(&s,0,0,line,sizeof(line));assert(strcmp(line,"CAM:BYTES  B:22")==0);assert(strlen(line)<=21);
 s.cam_active=1;s.cam_emergency=1;s.cam_mode=0;s.cam_rx_frames=7;
 OLED_FormatLine(&s,0,0,line,sizeof(line));assert(strcmp(line,"CAM:STOP N F:7")==0);assert(strlen(line)<=21);
 s.cam_emergency=0;s.cam_mode=2;s.cam_rx_frames=128;
 OLED_FormatLine(&s,0,0,line,sizeof(line));assert(strcmp(line,"CAM:RUN  L F:128")==0);assert(strlen(line)<=21);
 s.cmd_vx=0.15f;s.cmd_vz=-0.35f;
 OLED_FormatLine(&s,1,0,line,sizeof(line));assert(strcmp(line,"V:+0.15m/s Z:-0.35rad")==0);assert(strlen(line)<=21);
 s.duty[0]=30;s.speed[0]=0.25f;OLED_FormatLine(&s,2,0,line,sizeof(line));assert(strstr(line,"L:")&&strstr(line,"+30.0%")&&strstr(line,"+0.25m/s"));assert(strlen(line)<=21);
 s.duty[1]=-50;s.speed[1]=-0.2f;OLED_FormatLine(&s,3,0,line,sizeof(line));assert(strstr(line,"R:")&&strstr(line,"-50.0%")&&strstr(line,"-0.20m/s"));assert(strlen(line)<=21);
 s.servo_us=1500;s.servo_deg=0;OLED_FormatLine(&s,4,0,line,sizeof(line));assert(strstr(line,"1500us")&&strstr(line,"+0.0deg"));assert(strlen(line)<=21);
 s.gains[0][0]=0.45f;s.gains[0][1]=0.06f;s.gains[0][2]=0.03f;
 OLED_FormatLine(&s,5,0,line,sizeof(line));assert(strstr(line,"position")&&strstr(line,"BT:WAIT"));assert(strlen(line)<=21);
 s.connected=1;s.incremental=1;s.gains[1][0]=2;
 OLED_FormatLine(&s,5,1,line,sizeof(line));assert(strstr(line,"incremental")&&strstr(line,"BT:CONN"));assert(strlen(line)<=21);
 OLED_FormatLine(&s,6,0,line,sizeof(line));assert(strcmp(line,"L Kp:0.45 Ki:0.06 Kd:0.03")==0);
 OLED_FormatLine(&s,6,1,line,sizeof(line));assert(strcmp(line,"R Kp:2 Ki:0 Kd:0")==0);
 assert(OLED_ROW_COUNT==7 && OLED_ROW_COUNT*OLED_LINE_HEIGHT<=64);
 OLED_Init();OLED_Update(&s);
 {unsigned x,y,count=0;for(y=54;y<63;y++)for(x=0;x<128;x++)if(gram[x][7-y/8]&(1u<<(7-y%8)))count++;assert(count>0);}
 if(argc>1){
  FILE *f=fopen(argv[1],"wb");unsigned x,y;assert(f);fprintf(f,"P5\n128 64\n255\n");
  for(y=0;y<64;y++)for(x=0;x<128;x++)fputc((gram[x][7-y/8]&(1u<<(7-y%8)))?255:0,f);
  fclose(f);
 }
 puts("PASS: Task 3 OLED seven lines (camera link/mode/frames, cmd vx/vz, L/R duty/speed, servo, PID+BT, gains)");return 0;
}
