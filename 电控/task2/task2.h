#ifndef TASK2_H
#define TASK2_H

/* 调参区：增益为 10 ms 控制周期下的离散系数，Ki、Kd 已包含周期影响。 */
#define TASK2_LEFT_KP              0.45f
#define TASK2_LEFT_KI              0.06f
#define TASK2_LEFT_KD              0.03f
#define TASK2_RIGHT_KP             0.45f
#define TASK2_RIGHT_KI             0.06f
#define TASK2_RIGHT_KD             0.03f
/* 0 = 位置式，1 = 增量式；修改后重新编译下载。 */
#define TASK2_PID_INCREMENTAL      0   /* 双轮统一模式：0=position，1=incremental。 */













#define TASK2_OUTPUT_LIMIT         80.0f  /* 总输出为带方向占空比百分数；不是 RPM。 */
#define TASK2_INTEGRAL_LIMIT       30.0f   /* 累计 I 项限于 ±30 个占空比百分点，实验初值，需实车整定。 */




#define TASK2_RAMP_RATE            600.0f  /* 目标转速变化率，RPM/s，非负。 */
#define TASK2_CONTROL_DT           0.010f  /* 与电机控制任务周期一致，单位 s。 */
#define TASK2_FILTER_SIZE          5       /* PWM 均值滤波窗口，必须 >= 1。 */

/* 各参数完整说明见 task2.c 中相应函数注释。
 * error = 目标 RPM - 实测 RPM；last_error/prev_error 由框架保存。
 * p_out/d_out 返回本次分量，i_out 指向外部保存的累计积分（初值为 0）。
 * 返回带方向的 PWM 占空比百分数。传入的状态指针必须有效。
 */
float position_pid(float error, float last_error,
                   float kp, float ki, float kd,
                   float i_limit, float out_limit,
                   float *p_out, float *i_out, float *d_out);
float incremental_pid(float error, float last_error, float prev_error,
                      float *output_state, float kp, float ki, float kd,
                      float i_limit, float out_limit,
                      float *p_out, float *i_out, float *d_out);

/* 增量式output_state保存未限幅的累计控制量；返回值才是限幅后要下发的占空比。 */

/* 两种限幅均为对称限幅，limit >= 0；0 表示该项被限制为 0。 */
float integral_limit(float integral, float limit);
float output_limit(float output, float limit);

/* 返回本次斜坡输出；last_output 由框架保存，rate >= 0、dt >= 0。 */
float rampFilter(float target, float last_output, float rate, float dt);

/* history 是外部保存的零初始化数组，至少有 size 个元素，size >= 1。
 * 启动时零值参与平均，保持原工程行为。 */
float averageFilter(float input, float history[], int size);

#endif
