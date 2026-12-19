#ifndef CAR_CONFIG_H
#define CAR_CONFIG_H
/* 实验调参集中在本页；底层固定参数不在此页；修改后重新编译、烧录。文件编码 UTF-8。 */
#define BLUETOOTH_DEVICE_NAME "YuanShenLover" /* 蓝牙名称：SPP/BLE 共用，1～18字节，建议英文数字下划线 */
#define LEFT_MOTOR_PWM 1500          /* 左后轮PWM：-6900～6900，正向前进，负向后退，0停止；不是m/s */
#define RIGHT_MOTOR_PWM 1000         /* 右后轮PWM：含义与左轮相同；有效占空比约为绝对值/7200 */
#define SERVO_CENTER_US 1500         /* 舵机中位脉宽，单位微秒；停止时回到此值，需按实车标定 */
#define SERVO_PULSE_US 1500          /* 直接指定的舵机脉宽，单位微秒；限幅800～2200，PWM模式生效 */
#endif
