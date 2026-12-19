from pathlib import Path
import tempfile,subprocess,sys
r=Path(sys.argv[1]).resolve() if len(sys.argv)>1 else Path(__file__).resolve().parent
source=(r/'Src/board.c').read_text(encoding='utf-8');a=source.index('void Board_ReadFeedback(');b=source.index('\nint Board_ReadCommand',a)
body=source[a:b]
stub='''#include <stdint.h>
typedef struct {int x;} UART_HandleTypeDef;
'''
prefix=r'''
#include "board.h"
#include <assert.h>
#include <stdio.h>
#include <math.h>
typedef struct { uint32_t CNT; } FakeTIM;
static FakeTIM fake_left,fake_right;
#define TIM4 (&fake_left)
#define TIM8 (&fake_right)
'''
main=r'''
int main(void){
 Feedback f;
 fake_left.CNT=10;fake_right.CNT=65526;
 Board_ReadFeedback(&f,.005f,.048f,1040);
 assert(fake_left.CNT==10&&fake_right.CNT==65526);
 assert(f.left_raw==10&&f.right_raw==65526);
 assert(f.left_ticks==10&&f.right_ticks==10);
 Board_ReadFeedback(&f,.005f,.048f,1040);
 assert(f.left_ticks==0&&f.right_ticks==0&&f.left_mps==0);
 fake_left.CNT=65530;fake_right.CNT=5;
 Board_ReadFeedback(&f,.005f,.048f,1040);
 assert(f.left_ticks==-16&&f.right_ticks==-15);
 fake_left.CNT=3;fake_right.CNT=65530;
 Board_ReadFeedback(&f,.005f,.048f,1040);
 assert(f.left_ticks==9&&f.right_ticks==11);
 assert(fake_left.CNT==3&&fake_right.CNT==65530&&f.left_raw==3&&f.right_raw==65530);
 assert(fabsf(f.left_mps-9*3.14159265f*.048f/(1040*.005f))<.0001f);
 fake_left.CNT=65535;fake_right.CNT=0;
 Board_ReadFeedback(&f,.005f,.048f,1040);
 assert(f.left_ticks==-4&&f.right_ticks==-6);
 puts("PASS raw CNT unchanged, consecutive difference, forward/reverse wrap, speed polarity");return 0;
}
'''
with tempfile.TemporaryDirectory() as d:
 d=Path(d);(d/'stm32f1xx_hal.h').write_text(stub);(d/'test.c').write_text(prefix+body+main);exe=d/'test.exe'
 subprocess.run(['gcc','-pipe','-std=c99','-Wall','-Wextra','-Werror','-I'+str(d),'-I'+str(r/'Inc'),str(d/'test.c'),'-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
