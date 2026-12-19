#ifndef CAR_INTERNAL_H
#define CAR_INTERNAL_H
/* 内部配置，不属于学生config调参页面。 */
#define REMOTE_MAX_PWM 1800          /* 蓝牙前进/后退的后轮PWM强度，建议0～6900，仅遥控模式生效 */
#define REMOTE_STEER_DEG 15.0f       /* 蓝牙转向时的指令角度幅值，单位度，建议0～30 */
#define REMOTE_TIMEOUT_MS 1000u      /* 蓝牙方向指令超时毫秒数；超过后电机停止、舵机回中 */
#define WHEEL_DIAMETER_M 0.048f      /* 实际车轮直径，单位米；用于线速度换算 */
#define ENCODER_TICKS_PER_REV 1560.0f /* 车轮转一整圈的编码器计数，包含减速比和倍频；用于速度/转速换算 */
#define KEY_DEBOUNCE_MS 30u          /* KEY1按键消抖时长，单位毫秒；长按仅触发一次 */
#define CONTROL_PERIOD_MS 5u        /* 控制/编码器采样的目标间隔，单位毫秒，必须大于0；速度使用实际dt */
#define REPORT_PERIOD_MS 100u       /* PC串口报告和OLED画面更新间隔，单位毫秒，必须大于0 */
#define SERIAL_IDLE_MS 30u /* 串口1连续空闲30毫秒则结束本条命令，无需发送换行 */
#endif
