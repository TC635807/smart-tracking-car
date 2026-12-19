#include "task2.h" /* 引入任务二的参数定义和函数声明。 */

/**
 * @brief 位置式速度 PID：根据速度误差计算本周期电机占空比。
 * @param[in] error      本次误差 = 目标转速 - 实测转速，单位 RPM。
 * @param[in] last_error 上次速度误差，单位 RPM，由框架保存。
 * @param[in] kp         比例系数，将当前误差转换为占空比分量。
 * @param[in] ki         离散积分系数，将当前误差转换为每周期积分增量，已包含采样周期。
 * @param[in] kd         离散微分系数，将误差变化转换为占空比分量，已包含采样周期。
 * @param[in] i_limit    累计积分项绝对值上限，单位为占空比百分点，非负，默认 30。
 * @param[in] out_limit  总输出绝对值上限，单位为占空比百分点，范围 0~100，默认 100。
 * @param[out] p_out     写入本次比例分量，单位为占空比百分点。
 * @param[in,out] i_out  读入上次累计积分，写回本次限幅后的累计积分，单位为占空比百分点。
 * @param[out] d_out     写入本次微分分量，单位为占空比百分点。
 * @return 限幅后的带方向占空比百分数，范围 [-out_limit, +out_limit]；不是 RPM。
 * @note 三个输出指针必须有效且互不重叠；*i_out 初始为 0，跨周期保留。
 *       本工程控制周期为 10 ms；积分限幅后，总输出仍需单独限幅。
 */
float position_pid(float error, float last_error, /* 输入本次和上次速度误差。 */
                   float kp, float ki, float kd, /* 输入比例、积分和微分系数。 */
                   float i_limit, float out_limit, /* 输入积分与总输出的绝对值上限。 */
                   float *p_out, float *i_out, float *d_out) /* 传入比例、累计积分和微分的存储地址。 */
{
    float output; /* 存放本周期计算的占空比指令。 */

    /* 核心计算区 */
    *p_out = kp * error; /* 计算比例项。 */
    *i_out = *i_out + ki * error; /* 更新累计积分。 */
    *i_out = integral_limit(*i_out, i_limit); /* 调用积分限幅接口，将返回值写回累计积分。 */
    *d_out = kd * (error - last_error); /* 计算微分项。 */
    output = *p_out + *i_out + *d_out; /* 合成比例项、累计积分项和微分项。 */
    output = output_limit(output, out_limit); /* 调用输出限幅接口，得到本周期占空比指令。 */
    return output; /* 返回当前占空比指令。 */
}

/**
 * @brief 增量式速度 PID：计算输出增量，与上次输出相加后得到本周期占空比。
 * @param[in] error       本次误差 = 目标转速 - 实测转速，单位 RPM。
 * @param[in] last_error  上次速度误差，单位 RPM，由框架保存。
 * @param[in] prev_error  上上次速度误差，单位 RPM，由框架保存。
 * @param[in,out] output_state 保存未限幅的累计控制量，单位为占空比百分点，由框架初始化。
 * @param[in] kp          比例系数，作用于本次与上次误差之差。
 * @param[in] ki          离散积分系数，已包含采样周期，作用于本次误差。
 * @param[in] kd          离散微分系数，已包含采样周期，作用于误差的二阶差分。
 * @param[in] i_limit     累计积分项绝对值上限，单位为占空比百分点，非负，默认 30。
 * @param[in] out_limit   总输出绝对值上限，单位为占空比百分点，范围 0~100，默认 100。
 * @param[out] p_out      写入比例对输出增量的贡献，单位为占空比百分点。
 * @param[in,out] i_out   读入上次累计积分，写回本次限幅后的累计积分，单位为占空比百分点。
 * @param[out] d_out      写入微分对输出增量的贡献，单位为占空比百分点。
 * @return 本次限幅后的带方向占空比百分数，范围 [-out_limit, +out_limit]；不是输出增量。
 * @note 三个输出指针必须有效且互不重叠；*i_out 初始为 0，跨周期保留。
 *       delta_i 是本次累计积分减去上次累计积分，不直接使用未限幅的 ki * error。
 *       output_state必须有效且与其它状态独立；内部累计状态和最终下发占空比分开保存。
 *       负增量表示减少原输出，只有返回的总输出为负才表示反向驱动指令。
 */
float incremental_pid(float error, float last_error, float prev_error, /* 输入本次、上次和上上次速度误差。 */
                      float *output_state, float kp, float ki, float kd, /* 传入累计输出状态及三项 PID 系数。 */
                      float i_limit, float out_limit, /* 输入积分与总输出的绝对值上限。 */
                      float *p_out, float *i_out, float *d_out) /* 传入比例、累计积分和微分的存储地址。 */
{
    float last_integral = *i_out; /* 保存上周期的累计积分，供本周期计算积分增量。 */
    float delta_i; /* 存放本周期实际积分增量。 */
    float output; /* 存放本周期计算的占空比指令。 */

    /* 核心计算区 */
    *p_out = kp * (error - last_error); /* 计算比例增量。 */
    *i_out = *i_out + ki * error; /* 更新累计积分。 */
    *i_out = integral_limit(*i_out, i_limit); /* 调用积分限幅接口，将返回值写回累计积分。 */
    delta_i = *i_out - last_integral; /* 计算限幅后实际加入输出的积分增量。 */
    *d_out = kd * (error - 2.0f * last_error + prev_error); /* 计算微分增量。 */
    output = *output_state + *p_out + delta_i + *d_out; /* 将本周期三项增量加到上周期的内部输出。 */
    *output_state = output; /* 保存未限幅状态，增量式 PID 每次只加上相对于上一周期的变化量。如果把限幅后的输出当成下次计算的起点，被截掉的那部分就丢了，下一周期的增量仍会照常扣除，可能让输出过早退出饱和。 */
    output = output_limit(output, out_limit); /* 调用输出限幅接口，得到本周期占空比指令。 */
    return output; /* 返回当前占空比指令。 */
}

/**
 * @brief 积分饱和：限制累计 I 项的大小，避免积分无限累积。
 * @param[in] integral 待限幅的累计 I 项，单位为占空比百分点。
 * @param[in] limit    积分项绝对值上限，非负，默认 30，表示限制在 ±30 个占空比百分点。
 * @return 限幅后的累计 I 项，单位为占空比百分点，范围 [-limit, +limit]。
 * @note 无指针输出参数；limit 为 0 时积分项被限制为 0。
 */
float integral_limit(float integral, float limit) /* 接收累计积分及其绝对值上限。 */
{
    if (limit < 0.0f)
    {
        limit = -limit;
    }
    if (integral > limit)
    {
        return limit;
    }
    if (integral < -limit)
    {
        return -limit;
    }
    return integral;
}

/**
 * @brief 输出限幅：将电机占空比指令限制在允许范围。
 * @param[in] output 待限幅的带方向占空比百分数；不是转速，也不是定时器比较值。
 * @param[in] limit  输出绝对值上限，范围 0~100，默认 100，表示允许满占空比。
 * @return 限幅后的占空比百分数，范围 [-limit, +limit]。
 * @note 无指针输出参数；正值为正向指令，负值为反向指令，绝对值表示占空比大小。
 *       例如 +30 表示正向 30%，-30 表示反向 30%。
 */
float output_limit(float output, float limit) /* 接收带方向的占空比及其绝对值上限。 */
{
    if (limit < 0.0f)
    {
        limit = -limit;
    }
    if (output > limit)
    {
        return limit;
    }
    if (output < -limit)
    {
        return -limit;
    }
    return output;
}

/**
 * @brief 目标速度斜坡：限制每周期目标转速变化量，使加减速过程平缓。
 * @param[in] target      当前目标转速，单位 RPM。
 * @param[in] last_output 上次斜坡输出，单位 RPM，由框架保存，初始为 0。
 * @param[in] rate        最大转速变化率，单位 RPM/s，非负，默认 600。
 * @param[in] dt          调用周期，单位 s，非负，默认 0.010，即 10 ms。
 * @return 本次平滑后的目标转速，单位 RPM，每周期最多向目标变化 rate * dt。
 * @note 无指针输出参数；框架保存返回值，作为下次调用的 last_output。
 */
float rampFilter(float target, float last_output, float rate, float dt) /* 接收目标转速、上次输出、变化率及采样周期。 */
{
    float max_step = rate * dt;
    float diff = target - last_output;

    if (max_step < 0.0f)
    {
        max_step = 0.0f;
    }
    if (diff > max_step)
    {
        return last_output + max_step;
    }
    if (diff < -max_step)
    {
        return last_output - max_step;
    }
    return target;
}

/**
 * @brief PWM 滑动均值滤波：保留最近 size 次占空比指令并取平均。
 * @param[in] input       本次带方向占空比百分数，由 PID 或开环控制给出。
 * @param[in,out] history 保存历史占空比的数组；读入旧数据，移出最旧值，写入本次输入。
 * @param[in] size        滤波窗口长度，必须 >= 1，且不超过 history 容量，默认 5。
 * @return 更新历史数组后的平均占空比百分数；输入在 ±100% 内时，平均值也在此范围。
 * @note history 必须有效、初始全部为 0，且跨周期保留；左右电机各用独立数组。
 *       启动阶段仍除以完整窗口长度，未填满的零值参与平均。
 */
float averageFilter(float input, float history[], int size) /* 接收本次输入、历史数组和窗口长度。 */
{
    int i;
    float sum = 0.0f;

    if (size <= 0)
    {
        return input;
    }
    for (i = 0; i < size - 1; i++)
    {
        history[i] = history[i + 1];
    }
    history[size - 1] = input;
    for (i = 0; i < size; i++)
    {
        sum += history[i];
    }
    return sum / (float)size;
}
