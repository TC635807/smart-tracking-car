#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "headfile.h"
#include "cmd.h"
TestMotor CAR_MOTOR[2];PID_T MOTOR_PID_RPM[2];TestChassis chassis;
static char reply[4096];
void Bluetooth_Send(const uint8_t *p,uint16_t n){assert(strlen(reply)+n<sizeof(reply));strncat(reply,(const char *)p,n);}
void Debug_SendString(const char *p){Bluetooth_Send((const uint8_t *)p,(uint16_t)strlen(p));}
uint16_t Servo_GetPulseUs(void){return 1500;}
void Servo_GetParams(Servo_Params_t *p){p->min_us=800;p->max_us=2200;p->max_angle_deg=65;}
void Servo_SetPulseUs(uint16_t p){(void)p;}void Servo_SetAngleDeg(float d){(void)d;}
uint8_t Bluetooth_AtSetName(const char *n,char *r,uint16_t len){(void)n;(void)r;(void)len;return 0;}
void Bluetooth_Reset(void){}
static Encoder_SpeedMode_t test_fmode=ENCODER_SPEED_RAW;
static float test_alpha=0.20f;
static uint8_t test_win=6u;
void Encoder_Reset(Encoder_Id id){(void)id;}
void Encoder_SetSpeedMode(Encoder_SpeedMode_t mode){test_fmode=mode;}
Encoder_SpeedMode_t Encoder_GetSpeedMode(void){return test_fmode;}
void Encoder_SetLpfAlpha(float alpha){test_alpha=alpha;}
float Encoder_GetLpfAlpha(void){return test_alpha;}
void Encoder_SetWindowSize(uint8_t win_size){test_win=win_size;}
uint8_t Encoder_GetWindowSize(void){return test_win;}
static void command(const char *s){char line[120];strcpy(line,s);reply[0]=0;Cmd_ExecLine(CMD_SRC_BT,line);}
#define NEAR(a,b) assert(fabsf((a)-(b))<0.00001f)
int main(void){
    const char *bad[]={"K L nan 0 0","K B inf 0 0","K L -1 0 0","K L 1x 0 0","K L 1 0","K L 1 0 0 extra","K X 1 0 0","K L 1001 0 0"};
    unsigned n;pid_init();MOTOR_PID_RPM[0].iout=12;MOTOR_PID_RPM[0].last_output=20;
    command("K L 2 0.1 0.02");NEAR(MOTOR_PID_RPM[0].kp,2);NEAR(MOTOR_PID_RPM[0].ki,0.1f);NEAR(MOTOR_PID_RPM[0].kd,0.02f);
    NEAR(MOTOR_PID_RPM[1].kp,TASK2_RIGHT_KP);NEAR(MOTOR_PID_RPM[0].iout,0);NEAR(MOTOR_PID_RPM[0].last_output,0);
    assert(MOTOR_PID_RPM[0].first_flag==1);NEAR(MOTOR_PID_RPM[0].MaxOutput,TASK2_OUTPUT_LIMIT);NEAR(MOTOR_PID_RPM[0].IntegralLimit,TASK2_INTEGRAL_LIMIT);
    assert(strstr(reply,"[PIDCFG L]")!=NULL);assert(strstr(reply,"[PIDCFG R]")==NULL);assert(strstr(reply,"[PIDMODE")==NULL);
    command("k b 1.5 0.05 0.01");NEAR(MOTOR_PID_RPM[0].kp,1.5f);NEAR(MOTOR_PID_RPM[1].ki,0.05f);
    command("K");assert(strstr(reply,"[PIDCFG L]")!=NULL);assert(strstr(reply,"[PIDCFG R]")!=NULL);
    for(n=0;n<sizeof(bad)/sizeof(bad[0]);n++){command(bad[n]);assert(strstr(reply,"[ERR]")!=NULL);NEAR(MOTOR_PID_RPM[0].kp,1.5f);NEAR(MOTOR_PID_RPM[1].ki,0.05f);}
    assert(MOTOR_PID_RPM[0].mode==MOTOR_PID_RPM[1].mode);
    MOTOR_PID_RPM[0].iout=8;MOTOR_PID_RPM[1].iout=9;MOTOR_PID_RPM[0].last_output=20;
    command("M incremental");assert(MOTOR_PID_RPM[0].mode==PID_Incremental);assert(MOTOR_PID_RPM[1].mode==PID_Incremental);
    NEAR(MOTOR_PID_RPM[0].kp,1.5f);NEAR(MOTOR_PID_RPM[0].iout,0);NEAR(MOTOR_PID_RPM[1].iout,0);NEAR(MOTOR_PID_RPM[0].last_output,0);
    NEAR(MOTOR_PID_RPM[0].MaxOutput,TASK2_OUTPUT_LIMIT);assert(MOTOR_PID_RPM[0].first_flag==1);
    assert(strstr(reply,"[PIDMODE] incremental")!=NULL);assert(strstr(reply,"[PIDCFG")==NULL);
    MOTOR_PID_RPM[0].iout=3;MOTOR_PID_RPM[1].iout=4;command("m INCREMENTAL");NEAR(MOTOR_PID_RPM[0].iout,3);NEAR(MOTOR_PID_RPM[1].iout,4);
    command("M position");assert(MOTOR_PID_RPM[0].mode==PID_Position);assert(MOTOR_PID_RPM[1].mode==PID_Position);
    command("M L incremental");assert(strstr(reply,"[ERR]")!=NULL);assert(MOTOR_PID_RPM[0].mode==PID_Position);assert(MOTOR_PID_RPM[1].mode==PID_Position);
    command("M R incremental");assert(strstr(reply,"[ERR]")!=NULL);assert(MOTOR_PID_RPM[1].mode==PID_Position);
    command("M invalid");assert(strstr(reply,"[ERR]")!=NULL);assert(MOTOR_PID_RPM[0].mode==PID_Position);
    command("M incremental extra");assert(strstr(reply,"[ERR]")!=NULL);assert(MOTOR_PID_RPM[0].mode==PID_Position);
    command("K");assert(strstr(reply,"[PIDMODE] position"));assert(strstr(reply,"[PIDMODE L]")==NULL);assert(strstr(reply,"[PIDMODE R]")==NULL);
    {
      PID_T pid={0};
      pid_param_init(&pid,PID_Incremental,80,30,0,0,0,1,0,0);
      NEAR(pid_calc(&pid,100,80),20); /* Initial positive error needs positive P output. */
      NEAR(pid_calc(&pid,100,90),10); /* Smaller positive error must not become reverse drive. */
      pid_param_init(&pid,PID_Incremental,80,30,0,0,0,1,0,0);
      NEAR(pid_calc(&pid,100,0),80);
      NEAR(pid_calc(&pid,90,0),80);
      NEAR(pid_calc(&pid,10,0),10); /* Saturation must not leave a permanent output bias. */
      NEAR(pid_calc(&pid,-10,0),-10);
    }
    {
      PID_T position={0},incremental={0};
      const float targets[]={100,90,10,-10,-100,-90,-10,0};
      const float measured[]={80,85,5,0,-20,-40,-5,0};
      unsigned k;
      pid_param_init(&position,PID_Position,80,30,0,0,0,1,0.5f,0.25f);
      pid_param_init(&incremental,PID_Incremental,80,30,0,0,0,1,0.5f,0.25f);
      for(k=0;k<sizeof(targets)/sizeof(targets[0]);k++)
        NEAR(pid_calc(&position,targets[k],measured[k]),pid_calc(&incremental,targets[k],measured[k]));
    }
    command("M incremental");(void)pid_calc(&MOTOR_PID_RPM[0],100,0);
    command("S");assert(MOTOR_PID_RPM[0].first_flag==1);NEAR(MOTOR_PID_RPM[0].last_output,0);
    command("V 0.3");assert(MOTOR_PID_RPM[0].mode==PID_Incremental);
    command("Q");assert(strstr(reply,"CHS "));assert(strlen(reply)>48);assert(reply[strlen(reply)-1]=='\n');
    command("D");assert(strstr(reply,"[PID0]")&&strstr(reply,"[PID1]"));assert(strstr(reply,"out="));assert(reply[strlen(reply)-1]=='\n');
    command("J 0.3 0.5");NEAR(chassis.target_speed,0.3f);NEAR(chassis.target_angular_speed,0.5f);assert(chassis.manual_motor==0);
    command("F 1");assert(test_fmode==ENCODER_SPEED_LPF);assert(strstr(reply,"[OK] FILT mode=1(lpf)")!=NULL);
    command("F win");assert(test_fmode==ENCODER_SPEED_WINDOW);assert(strstr(reply,"[OK] FILT mode=2(win)")!=NULL);
    command("FA 0.25");NEAR(test_alpha,0.25f);
    command("FW 8");assert(test_win==8u);
    command("R 3");assert(Cmd_ReportEnabled()==3u);
    command("Z");assert(strstr(reply,"[OK] ENC ZEROED")!=NULL);
    puts("PASS: actual command parser + PID: live gains, readback, validation, state reset, limits preserved, J control");return 0;
}
