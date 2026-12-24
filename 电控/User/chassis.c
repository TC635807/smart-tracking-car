#include "headfile.h"

MOTOR_REAL_INFO CAR_MOTOR[2]={0};	//电机信息
PID_T MOTOR_PID_RPM[2] = {0}; 		//速度pid信息
Chassis_Data_t chassis = {0};    	//底盘实时数据
/* Instructor ceiling for speed-loop experiments, in duty percent. */
#define SPEED_TEST_DUTY_CEILING 80.0f

static float s_ramp_output[2];
static float s_duty_history[2][TASK2_FILTER_SIZE];
static float s_servo_angle_deg;

/* 平滑限幅下发舵机角度：严格限制在 ±CHASSIS_MAX_STEER_DEG (34°) 内并限制角速度防打齿 */
static void chassis_apply_servo_smooth(float steer_rad)
{
	float target_deg = steer_rad * (180.0f / CHASSIS_PI) * CHASSIS_STEER_TO_SERVO;
	if (target_deg > CHASSIS_MAX_STEER_DEG)
	{
		target_deg = CHASSIS_MAX_STEER_DEG;
	}
	else if (target_deg < -CHASSIS_MAX_STEER_DEG)
	{
		target_deg = -CHASSIS_MAX_STEER_DEG;
	}
	s_servo_angle_deg = rampFilter(target_deg, s_servo_angle_deg,
	                               CHASSIS_SERVO_SLEW_DEG_S, TASK2_CONTROL_DT);
	Servo_SetAngleDeg(s_servo_angle_deg);
}

void Motor_Control(void)
{
    int i;
    float filtered_duty;

    for (i = 0; i < 2; i++)
    {
        s_ramp_output[i] = rampFilter(CAR_MOTOR[i].TARGET_RPM, s_ramp_output[i],
                                      TASK2_RAMP_RATE, TASK2_CONTROL_DT);
        switch (CAR_MOTOR[i].Motor_Mode)
        {
            case MOTO_OFF:
                s_ramp_output[i] = 0.0f;
                CAR_MOTOR[i].RPM = 0.0f;
                break;
            case PWM_MODE:
                CAR_MOTOR[i].RPM = CAR_MOTOR[i].TARGET_RPM;
                break;
            case SPEED_CONTROL_MODE:
                CAR_MOTOR[i].RPM = pid_calc(&MOTOR_PID_RPM[i], s_ramp_output[i],
                                            CAR_MOTOR[i].REAL_RPM);
                break;
        }
        filtered_duty = averageFilter(CAR_MOTOR[i].RPM, s_duty_history[i],
                                       TASK2_FILTER_SIZE);
        if (CAR_MOTOR[i].Motor_Mode == SPEED_CONTROL_MODE)
        {
            /* Clamp the final command even while student limits are bypassed. */
            if (filtered_duty != filtered_duty)
                filtered_duty = 0.0f;
            else if (filtered_duty > SPEED_TEST_DUTY_CEILING)
                filtered_duty = SPEED_TEST_DUTY_CEILING;
            else if (filtered_duty < -SPEED_TEST_DUTY_CEILING)
                filtered_duty = -SPEED_TEST_DUTY_CEILING;
        }
        Motor_SetDutyPercent(CAR_MOTOR[i].Motor_ID, filtered_duty);
    }
}

/* Chassis kinematics: wheel speed conversion. */
float Chassis_MpsToWheelRpm(float v_mps)
{
	return v_mps * 60.0f / ENCODER_WHEEL_PERIMETER_M;
}

/* 轮子转速 r/min -> 轮速 m/s */
float Chassis_WheelRpmToMps(float rpm)
{
	return rpm * ENCODER_WHEEL_PERIMETER_M / 60.0f;
}

/*
 * 正解：左右轮实测速度 -> 车体速度 / 角速度 / 转角 / 半径，结果直接存进 chassis
 *   v     = (vL + vR) / 2
 *   w     = (vR - vL) / B
 *   steer = atan(L * w / v)
 *   R     = v / w
 */
void Chassis_ForwardKinematics(void)
{
	float v_sum;
	float v_diff;

	/* 1. 读编码器实测轮速 */
	chassis.left_wheel_real_speed  = Encoder_GetSpeedMps(ENCODER_LEFT);
	chassis.right_wheel_real_speed = Encoder_GetSpeedMps(ENCODER_RIGHT);

	/* 2. 正解 */
	v_sum  = chassis.left_wheel_real_speed + chassis.right_wheel_real_speed;
	v_diff = chassis.right_wheel_real_speed - chassis.left_wheel_real_speed;

	chassis.speed         = 0.5f * v_sum;
	chassis.angular_speed = v_diff / CHASSIS_TRACK_M;

	if (fabsf(chassis.speed) < CHASSIS_EPS)
	{
		/* 车没动时无法反推转角 */
		chassis.steer_rad = 0.0f;
		chassis.radius    = 0.0f;
	}
	else
	{
		chassis.steer_rad = atanf(CHASSIS_WHEELBASE_M * chassis.angular_speed / chassis.speed);
		chassis.radius    = (fabsf(chassis.angular_speed) < CHASSIS_EPS)
		                  ? 0.0f : (chassis.speed / chassis.angular_speed);
	}
}

/*
 * 逆解：从 chassis 读取目标速度 / 目标角速度，算出前轮转角和左右轮目标速度，直接下发
 *   steer = atan(L * w / v)              （v 为 0 时按直行处理）
 *   R     = L / tan(steer)
 *   vL    = v * (R - B/2) / R
 *   vR    = v * (R + B/2) / R
 */
void Chassis_InverseKinematics(void)
{
	float v_mps      = chassis.target_speed;
	float w_rad_s    = chassis.target_angular_speed;
	float steer_rad;
	float radius;
	float v_left;
	float v_right;

	/* ======================= 任务三：K210 直接前轮转角 + 急转差速模式 ======================= */
	if (chassis.ctrl_mode == (uint8_t)CHASSIS_CTRL_CAMERA)
	{
		steer_rad = chassis.camera_steer_rad;
		if (steer_rad > CHASSIS_MAX_STEER_RAD)
		{
			steer_rad = CHASSIS_MAX_STEER_RAD;
		}
		else if (steer_rad < -CHASSIS_MAX_STEER_RAD)
		{
			steer_rad = -CHASSIS_MAX_STEER_RAD;
		}

		if (fabsf(v_mps) <= CHASSIS_EPS)
		{
			/* 停车帧（vx==0）：电机归零；保留 camera_steer_rad 供 K210 换向预打舵，纯停车帧 vz=0 自动回中 */
			v_left  = 0.0f;
			v_right = 0.0f;
		}
		else if (chassis.camera_mode == (uint8_t)CAMERA_MODE_RIGHT)
		{
			/* 右急转：前轮右转限幅在 -34° 内，左后轮 +|vx|、右后轮 -|vx| */
			float v_abs = fabsf(v_mps);
			steer_rad = -CHASSIS_MAX_STEER_RAD;
			v_left    =  v_abs;
			v_right   = -v_abs;
		}
		else if (chassis.camera_mode == (uint8_t)CAMERA_MODE_LEFT)
		{
			/* 左急转：前轮左转限幅在 +34° 内，左后轮 -|vx|、右后轮 +|vx| */
			float v_abs = fabsf(v_mps);
			steer_rad = +CHASSIS_MAX_STEER_RAD;
			v_left    = -v_abs;
			v_right   =  v_abs;
		}
		else if (fabsf(steer_rad) < CHASSIS_EPS)
		{
			v_left  = v_mps;
			v_right = v_mps;
		}
		else
		{
			radius  = CHASSIS_WHEELBASE_M / tanf(steer_rad);
			v_left  = v_mps * (radius - 0.5f * CHASSIS_TRACK_M) / radius;
			v_right = v_mps * (radius + 0.5f * CHASSIS_TRACK_M) / radius;
		}

		chassis.target_steer_rad  = steer_rad;
		chassis.left_wheel_speed  = v_left;
		chassis.right_wheel_speed = v_right;

		if (!chassis.manual_motor)
		{
			CAR_MOTOR[0].TARGET_RPM = Chassis_MpsToWheelRpm(v_left);
			CAR_MOTOR[1].TARGET_RPM = Chassis_MpsToWheelRpm(v_right);
		}
		if (!chassis.manual_servo)
		{
			chassis_apply_servo_smooth(steer_rad);
		}
		return;
	}

	/* 1. 目标角速度 -> 前轮转角（阿克曼车不能原地转向，v=0 时转角无意义） */
	if (fabsf(v_mps) < CHASSIS_EPS)
	{
		steer_rad = 0.0f;
	}
	else
	{
		steer_rad = atanf(CHASSIS_WHEELBASE_M * w_rad_s / v_mps);
	}

	/* 2. 转角限幅（机械限位） */
	if (steer_rad > CHASSIS_MAX_STEER_RAD)
	{
		steer_rad = CHASSIS_MAX_STEER_RAD;
	}
	else if (steer_rad < -CHASSIS_MAX_STEER_RAD)
	{
		steer_rad = -CHASSIS_MAX_STEER_RAD;
	}

	/* 3. 逆解左右轮速度 */
	if (fabsf(steer_rad) < CHASSIS_EPS)
	{
		/* 直行：左右轮同速 */
		v_left  = v_mps;
		v_right = v_mps;
	}
	else
	{
		radius = CHASSIS_WHEELBASE_M / tanf(steer_rad);

		/* 最小转弯半径限制：半径太小时内外轮速度差过大，轮子会打滑 */
		if (fabsf(radius) < CHASSIS_MIN_TURN_RADIUS_M)
		{
			radius = (radius >= 0.0f) ? CHASSIS_MIN_TURN_RADIUS_M : -CHASSIS_MIN_TURN_RADIUS_M;
		}

		v_left  = v_mps * (radius - 0.5f * CHASSIS_TRACK_M) / radius;
		v_right = v_mps * (radius + 0.5f * CHASSIS_TRACK_M) / radius;
	}

	/* 4. 结果写回结构体 */
	chassis.target_steer_rad  = steer_rad;
	chassis.left_wheel_speed  = v_left;
	chassis.right_wheel_speed = v_right;

	/* 5. 直接下发：轮速 -> 电机目标，转角 -> 舵机（0=左轮，1=右轮） */
	if (!chassis.manual_motor)
	{
		CAR_MOTOR[0].TARGET_RPM = Chassis_MpsToWheelRpm(v_left);
		CAR_MOTOR[1].TARGET_RPM = Chassis_MpsToWheelRpm(v_right);
	}

	if (!chassis.manual_servo)
	{
		chassis_apply_servo_smooth(steer_rad);
	}
}
