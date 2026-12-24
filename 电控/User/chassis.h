#ifndef __CHASSIS_H
#define __CHASSIS_H

#include "headfile.h"
#include "bsp_motor.h"   /* Motor_Id */

//电机工作模式
typedef enum
{
	MOTO_OFF,
	PWM_MODE,
    SPEED_CONTROL_MODE
} Motor_Mode_e;

//电机信息设置
typedef struct _MOTOR_REAL_INFO
{
    Motor_Id Motor_ID;		//电机ID
	Motor_Mode_e Motor_Mode; 	//电机模式
	
    float  RPM;					//输入占空比 -100.0 ~ +100.0
	float  REAL_RPM;			//实际转速				
	float  REAL_POS;         	//真实位置  
    float  TARGET_RPM;       	//目标转速
    float  TARGET_POS;       	//目标位置

} MOTOR_REAL_INFO;

extern MOTOR_REAL_INFO CAR_MOTOR[2];
extern PID_T MOTOR_PID_RPM[2];

void Motor_Control(void);

/* ======================= 阿克曼底盘运动学 ======================= */
/* 车体几何参数（WHEELTEC R1 AKM），换车或改机械结构时只改这里 */
#define CHASSIS_PI                 3.14159265f
#define CHASSIS_WHEELBASE_M        0.144f    /* 轴距 L：前轴中心到后轴中心，单位 m */
#define CHASSIS_TRACK_M            0.124f    /* 轮距 B：左右后轮中心距，单位 m */
#define CHASSIS_MAX_STEER_DEG      34.0f     /* 舵机/前轮单边最大转角（度），兼顾大弯半径与轮胎不蹭车体 */
#define CHASSIS_MAX_STEER_RAD      (CHASSIS_MAX_STEER_DEG * CHASSIS_PI / 180.0f)
#define CHASSIS_MIN_TURN_RADIUS_M  0.35f     /* 最小转弯半径，防止差速比过大导致打滑 */
#define CHASSIS_EPS                1.0e-4f   /* 零速 / 零转角判断阈值 */
#define CHASSIS_STEER_TO_SERVO     1.0f      /* 前轮转角 -> 舵机角度的比例（1:1，确保 ≤ ±34°） */
#define CHASSIS_SERVO_SLEW_DEG_S   180.0f    /* 舵机最大角速度（°/s），兼顾大弯响应与防打齿 */

typedef enum
{
	CHASSIS_CTRL_YAW_RATE = 0,  /* 传统 (v, w) 逆解：串口 V/W/J 与蓝牙遥控 */
	CHASSIS_CTRL_CAMERA         /* 任务三 K210 直接 (vx, steer_rad, mode) + 急转差速 */
} Chassis_CtrlMode_e;

/* ======================= 底盘数据 ======================= */
/* 控制、调试、串口上报统一从这一个结构体取数据
 * 符号约定：前进为正速度，左转为正转角 / 正角速度 */
typedef struct
{
	float speed;                  /* 当前线速度，m/s（正解，编码器实测） */
	float angular_speed;          /* 当前角速度，rad/s（正解） */
	float steer_rad;              /* 当前等效前轮转角，rad（正解） */
	float radius;                 /* 当前转弯半径，m，0 表示直行 */

	float target_speed;           /* 目标线速度，m/s */
	float target_angular_speed;   /* 目标角速度，rad/s */
	float target_steer_rad;       /* 目标前轮转角，rad */

	float left_wheel_speed;       /* 左轮当前速度，m/s（逆解下发值） */
	float right_wheel_speed;      /* 右轮当前速度，m/s（逆解下发值） */
	float left_wheel_real_speed;  /* 左轮实测速度，m/s（编码器） */
	float right_wheel_real_speed; /* 右轮实测速度，m/s（编码器） */
	uint8_t manual_motor;         /* 1 = 电机不受逆解控制（串口开环占空比） */
	uint8_t manual_servo;         /* 1 = 舵机不受逆解控制（串口直接给脉宽/角度） */
	uint8_t ctrl_mode;            /* 0=CHASSIS_CTRL_YAW_RATE, 1=CHASSIS_CTRL_CAMERA */
	uint8_t camera_mode;          /* 0=正常巡线, 1=右急转差速, 2=左急转差速 */
	float   camera_steer_rad;     /* K210 下发的前轮目标转角，rad（+左 -右） */
} Chassis_Data_t;

extern Chassis_Data_t chassis;

/**
  * @brief  正解：读左右轮编码器实测速度，结果直接写进 chassis
  * @note   每 5ms 在测速任务里调用一次
  */
void Chassis_ForwardKinematics(void);

/**
  * @brief  逆解：直接读 chassis 里的目标速度 / 目标角速度，算完直接下发电机与舵机
  * @note   调用前先给结构体赋目标值：
  *           chassis.target_speed         = 0.3f;   // m/s，前进为正
  *           chassis.target_angular_speed = 0.5f;   // rad/s，左转为正
  *         计算结果写入 chassis.target_steer_rad / left_wheel_speed / right_wheel_speed，
  *         同时写 CAR_MOTOR[0/1].TARGET_RPM 和舵机
  */
void Chassis_InverseKinematics(void);

/* 轮速换算：m/s <-> 轮子转速 r/min */
float Chassis_MpsToWheelRpm(float v_mps);
float Chassis_WheelRpmToMps(float rpm);

#endif
