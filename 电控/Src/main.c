#include "student_work.h"
int main(void) {
    uint32_t control_at,report_at,now;char command[384];int received;
    Board_Init(); Board_Output(0,0,car_params.servo_center); Board_UserInit();
    control_at=report_at=HAL_GetTick();
    for(;;) {
        Board_UserPoll();
        received=Board_ReadCommand(command,sizeof(command));
        if(received<0) Board_Send("ERR RX_OVERFLOW\r\n");
        else if(received>0) (void)Config_Command(command);
        now=HAL_GetTick();
        if((uint32_t)(now-control_at)>=CONTROL_PERIOD_MS) {
            float dt=(now-control_at)*0.001f;
            control_at=now; App_Step(dt);
        }
        if((uint32_t)(now-report_at)>=REPORT_PERIOD_MS) { report_at=now; App_Telemetry(); }
    }
}
