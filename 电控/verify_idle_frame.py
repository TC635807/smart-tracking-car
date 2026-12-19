"""Verify actual Board_ReadCommand() with no end character."""
from pathlib import Path
import subprocess,tempfile,sys
r=Path(sys.argv[1]).resolve() if len(sys.argv)>1 else Path(__file__).resolve().parent
s=(r/'Src/board.c').read_text(encoding='utf-8')
body=s[s.index('int Board_ReadCommand('):s.index('/* 显示电池电压')]
test=r'''
#include <assert.h>
#include <stdint.h>
#include <string.h>
#include <stdio.h>
#define SERIAL_IDLE_MS 30u
static unsigned rx_head,rx_tail;
static int rx_fault;
static char rx[512];
static uint32_t rx_last_byte,now;
uint32_t HAL_GetTick(void){return now;}
'''
main=r'''
static void feed(const char*s){while(*s){rx[rx_head]=*s++;rx_head=(rx_head+1)%sizeof(rx);}rx_last_byte=now;}
int main(void){
 char line[384],large[401];
 feed("SET LEFT_MOTOR_PWM=12");assert(Board_ReadCommand(line,sizeof(line))==0);
 now=29;assert(Board_ReadCommand(line,sizeof(line))==0);
 now=30;assert(Board_ReadCommand(line,sizeof(line))==1&&!strcmp(line,"SET LEFT_MOTOR_PWM=12"));
 now=50;feed("SET LEFT_MOTOR_PWM=1");assert(Board_ReadCommand(line,sizeof(line))==0);
 now=70;feed("500,RIGHT_MOTOR_PWM=2");assert(Board_ReadCommand(line,sizeof(line))==0);
 now=99;assert(Board_ReadCommand(line,sizeof(line))==0);
 now=100;assert(Board_ReadCommand(line,sizeof(line))==1&&!strcmp(line,"SET LEFT_MOTOR_PWM=1500,RIGHT_MOTOR_PWM=2"));
 feed("GET\r\n");assert(Board_ReadCommand(line,sizeof(line))==1&&!strcmp(line,"GET"));
 memset(large,'X',400);large[400]=0;feed(large);assert(Board_ReadCommand(line,sizeof(line))==0);
 now+=30;assert(Board_ReadCommand(line,sizeof(line))==-1);
 feed("GET");now+=30;assert(Board_ReadCommand(line,sizeof(line))==1&&!strcmp(line,"GET"));
 feed("BAD");rx_fault=1;assert(Board_ReadCommand(line,sizeof(line))==0);now+=30;
 assert(Board_ReadCommand(line,sizeof(line))==-1);
 now=0xfffffff0u;feed("GET");assert(Board_ReadCommand(line,sizeof(line))==0);
 now+=30;assert(Board_ReadCommand(line,sizeof(line))==1);
 puts("PASS no newline, fragmented batch, CRLF compatibility, overflow/error recovery, clock wrap");
 return 0;
}
'''
with tempfile.TemporaryDirectory() as d:
 d=Path(d);(d/'test.c').write_text(test+body+main);exe=d/'test.exe'
 subprocess.run(['gcc','-pipe','-std=c99','-Wall','-Wextra','-Werror',str(d/'test.c'),'-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
