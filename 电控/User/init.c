#include "headfile.h"

void init(void)
{
	/* 电机 / 舵机 / 编码器初始化（必须在调度器启动前完成） */
	Motor_Init();      /* TIM3 四路电机 PWM，默认滑行 */
	Servo_Init();      /* TIM1_CH1 舵机 PWM，默认输出中位 1500us */
	Encoder_Init();    /* TIM4 / TIM8 编码器接口，计数器清零 */
	Debug_Uart_Init(); /* USART1 调试串口发送互斥量 */
	Bluetooth_Init();  /* USART3 蓝牙接收中断，协议解析在任务里做 */
	Camera_Init();     /* UART4(PC11) 任务三 K210 视觉通信接收中断 */
	/* Keep the saved Bluetooth name at boot; use N <name> to rename manually. */

	/* 绑定电机编号：0=左轮(TIM3_CH1/CH2)，1=右轮(TIM3_CH3/CH4)
	 * 不赋值时两者都是 0(未定义)，Motor_Control() 会对同一路电机重复写，另一路永远不动 */
	CAR_MOTOR[0].Motor_ID = MOTOR_LEFT;
	CAR_MOTOR[1].Motor_ID = MOTOR_RIGHT;
	CAR_MOTOR[0].Motor_Mode = SPEED_CONTROL_MODE;
	CAR_MOTOR[1].Motor_Mode = SPEED_CONTROL_MODE;
	
	pid_init();
	
	Debug_Printf("\r\n[ackman] init ready, 115200-8-N-1\r\n");
	
}
