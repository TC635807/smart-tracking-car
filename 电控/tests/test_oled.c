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
 OLED_FormatLine(&s,0,0,line,sizeof(line));assert(strcmp(line,"ClassCar")==0);
 OLED_FormatLine(&s,1,0,line,sizeof(line));assert(strcmp(line,"Linking....")==0);
 s.connected=1;OLED_FormatLine(&s,1,0,line,sizeof(line));assert(strcmp(line,"Connected")==0);
 s.duty[0]=30;s.speed[0]=0.25f;OLED_FormatLine(&s,2,0,line,sizeof(line));assert(strstr(line,"L:")&&strstr(line,"+30.0%")&&strstr(line,"+0.25m/s"));assert(strlen(line)<=21);
 s.duty[1]=-50;s.speed[1]=-0.2f;OLED_FormatLine(&s,3,0,line,sizeof(line));assert(strstr(line,"R:")&&strstr(line,"-50.0%")&&strstr(line,"-0.20m/s"));
 s.servo_us=1500;s.servo_deg=0;OLED_FormatLine(&s,4,0,line,sizeof(line));assert(strstr(line,"1500us")&&strstr(line,"+0.0deg"));
 s.gains[0][0]=1.2f;s.gains[0][1]=0.01f;s.gains[0][2]=0;OLED_FormatLine(&s,5,0,line,sizeof(line));assert(strcmp(line,"position")==0);
 OLED_FormatLine(&s,6,0,line,sizeof(line));assert(strcmp(line,"L Kp:1.2 Ki:0.01 Kd:0")==0);
 s.incremental=1;s.gains[1][0]=2;OLED_FormatLine(&s,5,1,line,sizeof(line));assert(strcmp(line,"incremental")==0);
 OLED_FormatLine(&s,5,0,line,sizeof(line));assert(strcmp(line,"incremental")==0);
 OLED_FormatLine(&s,6,1,line,sizeof(line));assert(strcmp(line,"R Kp:2 Ki:0 Kd:0")==0);
 assert(OLED_ROW_COUNT==7 && OLED_ROW_COUNT*OLED_LINE_HEIGHT<=64);
 s.gains[0][0]=1;s.gains[0][1]=0;s.gains[0][2]=0;
 OLED_Init();OLED_Update(&s);
 {unsigned x,y,count=0;for(y=54;y<63;y++)for(x=0;x<128;x++)if(gram[x][7-y/8]&(1u<<(7-y%8)))count++;assert(count>0);}
 if(argc>1){
  FILE *f=fopen(argv[1],"wb");unsigned x,y;assert(f);fprintf(f,"P5\n128 64\n255\n");
  for(y=0;y<64;y++)for(x=0;x<128;x++)fputc((gram[x][7-y/8]&(1u<<(7-y%8)))?255:0,f);
  fclose(f);
 }
 puts("PASS: OLED seven lines, exact link text, signed duty/mps, servo pulse/angle and per-wheel PID mode/gains");return 0;
}
