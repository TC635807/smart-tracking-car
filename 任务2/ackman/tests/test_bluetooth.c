#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "headfile.h"
#include "../Hardware/bsp_bluetooth.c"
UART_HandleTypeDef huart3={.Instance=USART3,.Init={.BaudRate=9600}};
TestMotor CAR_MOTOR[2]; TestPid MOTOR_PID_RPM[2]; TestChassis chassis;
static uint32_t ticks; static int commands; static int name_queries,name_writes; static uint32_t last_tx_timeout;
uint32_t HAL_GetTick(void){return ticks;}
uint32_t osKernelGetTickCount(void){return ticks;}
void osDelay(uint32_t ms){ticks+=ms;}
int HAL_UART_Receive_IT(UART_HandleTypeDef *u,uint8_t *p,uint16_t n){(void)u;(void)p;(void)n;return 0;}
int HAL_UART_Transmit(UART_HandleTypeDef *u,uint8_t *p,uint16_t n,uint32_t t){(void)u;(void)n;last_tx_timeout=t;if(strncmp((char *)p,"AT+NAME",7)==0){if(p[7]=='\r')name_queries++;else name_writes++;}return 0;}
void Debug_Printf(const char *fmt,...){(void)fmt;}
void Cmd_ExecLine(int src,char *line){(void)src;assert(strcmp(line,"Q")==0);commands++;}
int Cmd_TelemetryEnabled(void){return 0;}
static void reset(void){memset(&chassis,0,sizeof(chassis));memset(CAR_MOTOR,0,sizeof(CAR_MOTOR));Bluetooth_Init();}
static void byte(unsigned char c){s_rx_byte=c;Bluetooth_RxCallback(&huart3);Bluetooth_Process();}
static void wait_gap(void){ticks+=35;Bluetooth_Process();}
static void status(const char *text){
    while(*text){byte((unsigned char)*text++);ticks++;assert(chassis.target_speed==0.0f);}
    wait_gap(); assert(chassis.target_speed==0.0f);
}
int main(void){
    const char *messages[]={"DISCONNECTED\r\n","+DISCONNECTED\r\n","CONNECTED\r\n","+CONNECTING<<ABCDEF\r\n","DISCONNECT","+DISC:0","+LOST\r\n"};
    unsigned n;
    for(n=0;n<sizeof(messages)/sizeof(messages[0]);n++){
        reset();s_remote_armed=1;status(messages[n]);
    }
    reset();s_remote_armed=1;chassis.target_speed=0.3f;
    {const char *s="DISCONNECTED\r\n";while(*s){byte((unsigned char)*s++);ticks++;}wait_gap();}
    assert(chassis.target_speed==0.0f);assert(s_remote_armed==0);
    byte('A');wait_gap();assert(chassis.target_speed==0.0f);
    reset();
    for(n=0;n<5;n++){byte('A');wait_gap();ticks+=5;}
    assert(s_remote_armed==1);assert(chassis.target_speed==0.0f);
    byte('A');wait_gap();assert(chassis.target_speed==BT_REMOTE_SPEED_MPS);
    byte('Z');wait_gap();assert(chassis.target_speed==0.0f);
    reset();assert(!Bluetooth_Connected());
    status("CONNECTED\r\n");assert(Bluetooth_Connected());
    status("DISCONNECTED\r\n");assert(!Bluetooth_Connected());
    reset();byte('!');byte('Q');byte('\r');byte('\n');assert(commands==1);assert(Bluetooth_Connected());
    bt_store_name_reply("+NAME=ClassCar\r\n");assert(strcmp(Bluetooth_Name(),"ClassCar")==0);
    bt_store_name_reply("+OK\r\n");assert(strcmp(Bluetooth_Name(),"ClassCar")==0);
    reset();s_remote_armed=1;
    {const char *s="DISCONNECTED\r\nAAAAAA";while(*s){s_rx_byte=(uint8_t)*s++;Bluetooth_RxCallback(&huart3);}Bluetooth_Process();wait_gap();}
    assert(chassis.target_speed==0.0f);
    reset();ticks+=800;Bluetooth_Process();ticks+=100;Bluetooth_Process();assert(name_queries>0);assert(name_writes==0);
    reset();ticks+=800;{uint32_t before=ticks;Bluetooth_Process();assert(ticks==before);}

    {int before=name_queries;status("CONNECTED\r\n");ticks+=100;Bluetooth_Process();assert(name_queries==before);assert(Bluetooth_Connected());}
    reset();ticks+=800;Bluetooth_Process();ticks+=100;Bluetooth_Process();
    status("+NAME=ScreenCar\r\n");assert(strcmp(Bluetooth_Name(),"ScreenCar")==0);
    byte('!');byte('Q');byte('\r');byte('\n');assert(commands==2);assert(Bluetooth_Connected());
    {uint8_t long_reply[192]={0};Bluetooth_Send(long_reply,sizeof(long_reply));assert(last_tx_timeout>=200u);}
    puts("PASS: real Bluetooth parser rejects status text, stops/relocks on disconnect, preserves remote and ASCII commands");
    return 0;
}
