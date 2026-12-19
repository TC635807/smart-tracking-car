#include "headfile.h"

/**
 * @brief 输入的数据保证在正确的范围内
 * @param input 输入值
 * @param max 限定值
 */
void LimitMax(float *input, float max)
{
    if (*input > max)
        *input = max;
    if (*input < -max)
        *input = -max;
}

void LimitMax_int16(int16_t *input, int16_t max)
{
    if (*input > max)
        *input = max;
    if (*input < -max)
        *input = -max;
}

/**
 * @brief PID参数初始化
 * @param pid
 * @param mode
 * @param maxOutput
 * @param integralLimit
 * @param IntegralSeparate
 * @param deadband
 * @param max_err
 * @param kp
 * @param ki
 * @param kd
 */
void pid_param_init(
    PID_T *pid,
    pidSt mode,
    float maxOutput,
    float integralLimit,
    float IntegralSeparate,
    float deadband,
    float max_err,
    float kp,
    float ki,
    float kd)
{
    pid->mode = mode;
    pid->MaxOutput = maxOutput;
    pid->IntegralLimit = integralLimit;
    pid->IntegralSeparate = IntegralSeparate;
    pid->DeadBand = deadband;
    pid->Max_Err = max_err;
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;

    pid->pout = 0;
    pid->iout = 0;
    pid->dout = 0;
    pid->last_output = 0;
    pid->output = 0;
    pid->first_flag = 1;
}

void pid_fast_init(PID_T *pid, float maxOutput, float kp, float ki, float kd)
{
    pid_param_init(pid, PID_Position, maxOutput, maxOutput / 8, 0, 0, 0, kp, ki, kd);
}

/**
 * @brief 中途修改pid参数
 * @param pid PID结构体
 * @param kp 参数p
 * @param ki 参数i
 * @param kd 参数d
 */
void pid_reset(PID_T *pid, float kp, float ki, float kd)
{
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->first_flag = 1;
}

/**
 * @brief PID计算
 * @param pid PID结构体
 * @param measure 当前值
 * @param target 目标值
 * @return
 */
float pid_calc(PID_T *pid, float target, float measure)
{
    pid->measure[NOW] = measure; // 更新本次最新测量值
    pid->target[NOW] = target;
    pid->err[NOW] = pid->target[NOW] - pid->measure[NOW]; // 更新误差值

    if (pid->first_flag == 1)
    {
        pid->err[LAST] = pid->err[NOW]; // 第一次运行，上次误差等于本次误差
        pid->err[PREV] = pid->err[NOW]; // 第一次运行，上上次误差等于本次误差
        /* Equal error history suppresses derivative kick; seed P separately. */
        if (pid->mode == PID_Incremental)
        {
            pid->last_output = pid->kp * pid->err[NOW];
        }
        pid->first_flag = 0;
    }

    if (pid->Max_Err != 0 && ABS(pid->err[NOW]) > pid->Max_Err) // 误差超过限制跳出
    {
        pid->output = 0;
        return 0;
    }

    if (pid->DeadBand != 0 && ABS(pid->err[NOW]) < pid->DeadBand) // 误差小于死区跳出
    {
        pid->output = 0;
        return 0;
    }

    if (pid->mode == PID_Position)
    {
        pid->output = position_pid(pid->err[NOW], pid->err[LAST],
                                   pid->kp, pid->ki, pid->kd,
                                   pid->IntegralLimit, pid->MaxOutput,
                                   &pid->pout, &pid->iout, &pid->dout);
        pid->last_output = pid->output;
    }
    else if (pid->mode == PID_Incremental)
    {
       pid->output = incremental_pid(pid->err[NOW], pid->err[LAST], pid->err[PREV],
                                      &pid->last_output, pid->kp, pid->ki, pid->kd,
                                      pid->IntegralLimit, pid->MaxOutput,
                                      &pid->pout, &pid->iout, &pid->dout);
       /* incremental_pid updates the unclipped accumulator through its pointer. */
    }

    //  数据更新
    pid->err[PREV] = pid->err[LAST];
    pid->err[LAST] = pid->err[NOW];
    pid->measure[PREV] = pid->measure[LAST];
    pid->measure[LAST] = pid->measure[NOW];
    pid->target[PREV] = pid->target[LAST];
    pid->target[LAST] = pid->target[NOW];

    return pid->output;
}

/* Teaching parameters live in task2.h; framework initialization stays here. */
void pid_init(void)
{
    pid_param_init(&MOTOR_PID_RPM[0],
                   TASK2_PID_INCREMENTAL ? PID_Incremental : PID_Position,
                   TASK2_OUTPUT_LIMIT, TASK2_INTEGRAL_LIMIT, 0, 0, 0,
                   TASK2_LEFT_KP, TASK2_LEFT_KI, TASK2_LEFT_KD);
    pid_param_init(&MOTOR_PID_RPM[1],
                   TASK2_PID_INCREMENTAL ? PID_Incremental : PID_Position,
                   TASK2_OUTPUT_LIMIT, TASK2_INTEGRAL_LIMIT, 0, 0, 0,
                   TASK2_RIGHT_KP, TASK2_RIGHT_KI, TASK2_RIGHT_KD);
}
