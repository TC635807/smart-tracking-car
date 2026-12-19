#ifndef CAR_RUNTIME_H
#define CAR_RUNTIME_H
typedef struct {
 char name[19];
 int left_pwm,right_pwm,servo_center,servo_pulse;
} CarParams;
extern CarParams car_params;
int Config_Command(char *line);
int Board_ReadCommand(char *line,unsigned capacity);
#endif
