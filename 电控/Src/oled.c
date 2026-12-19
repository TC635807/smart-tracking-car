/* 原车OLED引脚和屏幕方向；仅保留6x12字体及必要功能。 */
#include "student_work.h"
#include "oled_font.h"
#include <stdio.h>
#include <string.h>
static uint8_t gram[128][8];
static unsigned page,column;
static int busy;
static void wr(uint8_t value,int data) {
 unsigned i;
 GPIOB->BSRR=data?GPIO_PIN_3:((uint32_t)GPIO_PIN_3<<16);
 for(i=0;i<8;++i) {
  GPIOC->BRR=GPIO_PIN_14;
  GPIOB->BSRR=(value&128)?GPIO_PIN_5:((uint32_t)GPIO_PIN_5<<16);
  GPIOC->BSRR=GPIO_PIN_14;value<<=1;
 }
 GPIOB->BSRR=GPIO_PIN_3;
}
static void point(unsigned x,unsigned y) {
 if(x<128&&y<64) gram[x][7-y/8]|=(uint8_t)(1u<<(7-y%8));
}
static void line(unsigned y,const char *s) {
 unsigned x=0,t,b,dy;uint8_t v,ch;
 while(*s&&x+6<=128) {
  ch=(uint8_t)*s++;if(ch<32||ch>126) ch='?';dy=0;
  /* 使用原字库的逐列位序，与原OLED_ShowChar一致。 */
  for(t=0;t<12;++t) {
   v=oled_asc2_1206[ch-32][t];
   for(b=0;b<8;++b) {
    if(v&128) point(x,y+dy*10/12);
    v<<=1;++dy;
    if(dy==12) {dy=0;++x;break;}
   }
  }
 }
}
void OLED_Init(void) {
 GPIO_InitTypeDef g={0};unsigned i;
 static const uint8_t init[]={0xae,0xd5,80,0xa8,0x3f,0xd3,0,0x40,0x8d,0x14,
  0x20,2,0xa1,0xc0,0xda,0x12,0x81,0xef,0xd9,0xf1,0xdb,0x30,0xa4,0xa6,0xaf};
 g.Pin=GPIO_PIN_3|GPIO_PIN_4|GPIO_PIN_5;g.Mode=GPIO_MODE_OUTPUT_PP;g.Speed=GPIO_SPEED_FREQ_HIGH;
 HAL_GPIO_Init(GPIOB,&g);g.Pin=GPIO_PIN_14;g.Speed=GPIO_SPEED_FREQ_LOW;HAL_GPIO_Init(GPIOC,&g);
 GPIOB->BRR=GPIO_PIN_4;HAL_Delay(100);GPIOB->BSRR=GPIO_PIN_4;
 for(i=0;i<sizeof(init);++i) wr(init[i],0);
 memset(gram,0,sizeof(gram));busy=1;page=column=0;
 while(busy) OLED_Poll();
}
/* 分片刷屏，避免整屏传输长时间阻塞按键和控制。 */
void OLED_Poll(void) {
 unsigned n;
 if(!busy) return;
 if(column==0) {wr((uint8_t)(0xb0+page),0);wr(0,0);wr(0x10,0);}
 for(n=0;n<16;++n) wr(gram[column++][page],1);
 if(column==128) {column=0;if(++page==8) busy=0;}
}
void OLED_Update(float lr,float rr,int lp,int rp,int servo,float angle,int run) {
 char s[64],name[7];const char *full=Bluetooth_Name();
 unsigned n=(unsigned)strlen(full),i,start;
 (void)run;
 if(busy) return;
 memset(gram,0,sizeof(gram));
 snprintf(s,sizeof(s),"Mode:%s",Car_ModeText());line(0,s);
 /* 每行21字符：名称占6字符，连接状态完整显示；长名称滚动。 */
 if(n<=6) {memcpy(name,full,n);name[n]=0;}
 else {
  start=(HAL_GetTick()/500u)%(n+3u);
  for(i=0;i<6;++i) {unsigned at=(start+i)%(n+3u);name[i]=at<n?full[at]:' ';}
  name[6]=0;
 }
 snprintf(s,sizeof(s),"BT:%s %s",name,Bluetooth_Connected()?"Connected":"Linking....");line(10,s);
 snprintf(s,sizeof(s),"L P:%+5d V:%+.2f",lp,lr);line(20,s);
 snprintf(s,sizeof(s),"R P:%+5d V:%+.2f",rp,rr);line(30,s);
 snprintf(s,sizeof(s),"S:%4dus A:%+.1f",servo,angle);line(40,s);
 snprintf(s,sizeof(s),"BAT:%.2fV",Board_BatteryVoltage());line(50,s);
 busy=1;page=column=0;
}
