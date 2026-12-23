/* 原车OLED引脚和屏幕方向；仅保留6x12字体及必要功能。 */
#include "main.h"
#include "bsp_oled.h"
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
    if(v&128) point(x,y+dy*OLED_LINE_HEIGHT/12);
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
/* 七行内容单独格式化（任务三视觉联调布局）：
 *   0: K210 串口连接状态 + 模式(N/R/L) + 有效帧数/字节数
 *   1: 目标线速度 V(m/s) 与前轮目标转角 Z(rad)
 *   2: 左轮实际 PWM 占空比与实测轮速
 *   3: 右轮实际 PWM 占空比与实测轮速
 *   4: 舵机当前脉宽与指令角度
 *   5: 双轮统一 PID 模式 + 蓝牙连接状态
 *   6: 左右轮实时 PID 增益（自动轮换/滚动）
 */
void OLED_FormatLine(const OLED_Status *s, unsigned row, unsigned wheel,
                     char *text, size_t size)
{
 char mode_ch;
 if(wheel>1u) wheel=0u;
 switch(row) {
 case 0:
  if(s->cam_active) {
   mode_ch=(s->cam_mode==1u)?'R':((s->cam_mode==2u)?'L':'N');
   snprintf(text,size,"CAM:%s %c F:%lu",
            s->cam_emergency?"STOP":"RUN ",mode_ch,
            (unsigned long)(s->cam_rx_frames%100000UL));
  } else if(s->cam_rx_bytes>0u && s->cam_rx_frames==0u) {
   snprintf(text,size,"CAM:BYTES  B:%lu",
            (unsigned long)(s->cam_rx_bytes%1000000UL));
  } else if(s->cam_rx_frames>0u) {
   snprintf(text,size,"CAM:HOLD   F:%lu",
            (unsigned long)(s->cam_rx_frames%100000UL));
  } else {
   snprintf(text,size,"CAM:LINKING...");
  }
  break;
 case 1:
  snprintf(text,size,"V:%+.2fm/s Z:%+.2frad",(double)s->cmd_vx,(double)s->cmd_vz);
  break;
 case 2: case 3:
  snprintf(text,size,"%c:%+5.1f%% V:%+.2fm/s",row==2?'L':'R',
           (double)s->duty[row-2],(double)s->speed[row-2]);break;
 case 4:
  snprintf(text,size,"S:%4uus A:%+.1fdeg",(unsigned)s->servo_us,(double)s->servo_deg);break;
 case 5:
  snprintf(text,size,"%-11s BT:%s",s->incremental?"incremental":"position",
           s->connected?"CONN":"WAIT");break;
 case 6:
  snprintf(text,size,"%c Kp:%.3g Ki:%.3g Kd:%.3g",wheel?'R':'L',
           (double)s->gains[wheel][0],(double)s->gains[wheel][1],(double)s->gains[wheel][2]);break;
 default: if(size) text[0]='\0';break;
 }
}

/* 第六行显示统一模式，第七行轮换左右轮增益；增益过长时完整滚动后再换轮。 */
void OLED_Update(const OLED_Status *status)
{
 static unsigned wheel;
 static uint32_t phase_start;
 char text[96],visible[22];
 unsigned row,n,i,start;
 uint32_t elapsed,duration,now=HAL_GetTick();
 if(busy) return;
 OLED_FormatLine(status,6,wheel,text,sizeof(text));
 n=(unsigned)strlen(text);
 duration=(n>21u)?(n+3u)*350u:3000u;
 elapsed=now-phase_start;
 if(elapsed>=duration) {wheel^=1u;phase_start=now;elapsed=0u;}
 memset(gram,0,sizeof(gram));
 for(row=0;row<OLED_ROW_COUNT;row++) {
  OLED_FormatLine(status,row,wheel,text,sizeof(text));
  n=(unsigned)strlen(text);
  if(n>21u) {
   start=(elapsed/350u)%(n+3u);
   for(i=0;i<21u;i++) {unsigned at=(start+i)%(n+3u);visible[i]=(at<n)?text[at]:' ';}
   visible[21]='\0';line(row*OLED_LINE_HEIGHT,visible);
  } else line(row*OLED_LINE_HEIGHT,text);
 }
 busy=1;page=column=0;
}
