#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "task2.h"

#define CHECK_NEAR(a, b) assert(fabsf((a) - (b)) < 0.001f)

static float clean_zero(float v)
{
    return (fabsf(v) < 0.00001f) ? 0.0f : v;
}

static void demo_activity1_position_pid(void)
{
    const float errs[] = {20.0f, 15.0f, 10.0f, 5.0f, -5.0f, -15.0f};
    const int n = (int)(sizeof(errs) / sizeof(errs[0]));
    const float kp = 1.0f, ki = 0.2f, kd = 0.5f;
    const float i_lim = 30.0f, out_lim = 80.0f;
    float last_err = 0.0f;
    float p = 0.0f, i = 0.0f, d = 0.0f;
    float exp_i = 0.0f;
    int k;

    printf("=== [活动1] 位置式 PID (position_pid) 未触限多周期测试（含误差变号） ===\n");
    printf("参数: Kp=%.2f, Ki=%.2f, Kd=%.2f | 限幅: 积分上限=%.1f, 输出上限=%.1f\n",
           kp, ki, kd, i_lim, out_lim);
    printf("| 周期 | 误差(RPM) | 上次误差 | 比例P  | 累计积分I | 微分D  | 预期占空比(%%) | 实际返回(%%) |\n");
    printf("|------|-----------|----------|--------|-----------|--------|---------------|-------------|\n");

    for (k = 0; k < n; k++)
    {
        float e = errs[k];
        float exp_p = kp * e;
        float exp_d = kd * (e - last_err);
        float exp_out;
        float act_out;

        exp_i += ki * e;
        exp_out = exp_p + exp_i + exp_d;

        act_out = position_pid(e, last_err, kp, ki, kd, i_lim, out_lim, &p, &i, &d);
        CHECK_NEAR(act_out, exp_out);
        CHECK_NEAR(i, exp_i);

        printf("| %4d | %9.2f | %8.2f | %6.2f | %9.2f | %6.2f | %13.2f | %11.2f |\n",
               k + 1, e, last_err, p, i, d, exp_out, clean_zero(act_out));
        last_err = e;
    }
    printf("\n");
}

static void demo_activity1_incremental_pid(void)
{
    const float errs[] = {20.0f, 15.0f, 10.0f, 5.0f, -5.0f, -20.0f};
    const int n = (int)(sizeof(errs) / sizeof(errs[0]));
    const float kp = 1.0f, ki = 0.2f, kd = 0.5f;
    const float i_lim = 30.0f, out_lim = 80.0f;
    float last_err = 0.0f, prev_err = 0.0f;
    float p = 0.0f, i = 0.0f, d = 0.0f;
    float state = 0.0f;
    float exp_i = 0.0f, exp_state = 0.0f;
    int k;

    printf("=== [活动1] 增量式 PID (incremental_pid) 未触限多周期测试（含误差变号） ===\n");
    printf("参数: Kp=%.2f, Ki=%.2f, Kd=%.2f | 限幅: 积分上限=%.1f, 输出上限=%.1f\n",
           kp, ki, kd, i_lim, out_lim);
    printf("| 周期 | 误差(RPM) | 比例增量dP | 累计积分I | 微分增量dD | 总增量du | 内部累计状态 | 预期占空比(%%) | 实际返回(%%) |\n");
    printf("|------|-----------|------------|-----------|------------|----------|--------------|---------------|-------------|\n");

    for (k = 0; k < n; k++)
    {
        float e = errs[k];
        float exp_dp = kp * (e - last_err);
        float exp_di = ki * e;
        float exp_dd = kd * (e - 2.0f * last_err + prev_err);
        float exp_du = exp_dp + exp_di + exp_dd;
        float act_out;

        exp_i += exp_di;
        exp_state += exp_du;

        act_out = incremental_pid(e, last_err, prev_err, &state, kp, ki, kd,
                                  i_lim, out_lim, &p, &i, &d);
        CHECK_NEAR(act_out, exp_state);
        CHECK_NEAR(i, exp_i);

        printf("| %4d | %9.2f | %10.2f | %9.2f | %10.2f | %8.2f | %12.2f | %13.2f | %11.2f |\n",
               k + 1, e, p, i, d, exp_du, state, exp_state, clean_zero(act_out));
        prev_err = last_err;
        last_err = e;
    }
    printf("\n");
}

static void demo_activity2_helpers(void)
{
    printf("=== [活动2] 辅助算法 1 & 2：积分限幅 (integral_limit) 与 输出限幅 (output_limit) ===\n");
    printf("| 函数名         | 测试场景 |   输入值 | 限幅值 | 预期输出 | 实际输出 |\n");
    printf("|----------------|----------|----------|--------|----------|----------|\n");
    {
        const struct { const char *name; const char *scene; float in; float lim; float exp; int is_out; } cases[] = {
            {"integral_limit", "界内    ",  15.0f, 30.0f,  15.0f, 0},
            {"integral_limit", "正越界  ",  45.0f, 30.0f,  30.0f, 0},
            {"integral_limit", "负越界  ", -45.0f, 30.0f, -30.0f, 0},
            {"integral_limit", "零限值  ",  10.0f,  0.0f,   0.0f, 0},
            {"output_limit",   "界内    ",  35.0f, 80.0f,  35.0f, 1},
            {"output_limit",   "正越界  ", 120.0f, 80.0f,  80.0f, 1},
            {"output_limit",   "负越界  ", -95.0f, 80.0f, -80.0f, 1},
            {"output_limit",   "零限值  ", -20.0f,  0.0f,   0.0f, 1}
        };
        int k;
        for (k = 0; k < (int)(sizeof(cases) / sizeof(cases[0])); k++)
        {
            float act = cases[k].is_out
                        ? output_limit(cases[k].in, cases[k].lim)
                        : integral_limit(cases[k].in, cases[k].lim);
            CHECK_NEAR(act, cases[k].exp);
            printf("| %-14s | %s | %8.2f | %6.2f | %8.2f | %8.2f |\n",
                   cases[k].name, cases[k].scene, cases[k].in, cases[k].lim,
                   cases[k].exp, clean_zero(act));
        }
    }
    printf("\n");

    printf("=== [活动2] 辅助算法 3：目标转速斜坡 (rampFilter, rate=600 RPM/s, dt=0.01s -> 单步上限 6 RPM) ===\n");
    printf("| 步骤 | 场景           | 目标转速 | 上次输出 | 预期输出 | 实际输出 |\n");
    printf("|------|----------------|----------|----------|----------|----------|\n");
    {
        const struct { const char *tag; float target; float exp; float dt; } steps[] = {
            {"升速第1步     ", 20.0f,  6.0f, 0.01f},
            {"升速第2步     ", 20.0f, 12.0f, 0.01f},
            {"升速第3步     ", 20.0f, 18.0f, 0.01f},
            {"到达目标不越界", 20.0f, 20.0f, 0.01f},
            {"降速第1步     ",  5.0f, 14.0f, 0.01f},
            {"降速第2步     ",  5.0f,  8.0f, 0.01f},
            {"到达目标不越界",  5.0f,  5.0f, 0.01f},
            {"dt=0 保持原值 ", 50.0f,  5.0f, 0.00f}
        };
        float last = 0.0f;
        int k;
        for (k = 0; k < (int)(sizeof(steps) / sizeof(steps[0])); k++)
        {
            float act = rampFilter(steps[k].target, last, 600.0f, steps[k].dt);
            CHECK_NEAR(act, steps[k].exp);
            printf("| %4d | %s | %8.2f | %8.2f | %8.2f | %8.2f |\n",
                   k + 1, steps[k].tag, steps[k].target, last, steps[k].exp, clean_zero(act));
            last = act;
        }
    }
    printf("\n");

    printf("=== [活动2] 辅助算法 4：PWM 滑动均值滤波 (averageFilter, 窗口长度=5, 零初始化) ===\n");
    printf("| 步骤 | 本次输入(%%) | 更新后窗口历史 [0..4]                  | 预期均值 | 实际均值 |\n");
    printf("|------|-------------|----------------------------------------|----------|----------|\n");
    {
        const float inputs[] = {10.0f, 20.0f, 30.0f, 40.0f, 50.0f, 60.0f};
        const float exps[]   = { 2.0f,  6.0f, 12.0f, 20.0f, 30.0f, 40.0f};
        float hist[5] = {0.0f};
        int k;
        for (k = 0; k < 6; k++)
        {
            float act = averageFilter(inputs[k], hist, 5);
            CHECK_NEAR(act, exps[k]);
            printf("| %4d | %11.2f | [%5.1f, %5.1f, %5.1f, %5.1f, %5.1f] | %8.2f | %8.2f |\n",
                   k + 1, inputs[k], hist[0], hist[1], hist[2], hist[3], hist[4], exps[k], clean_zero(act));
        }
    }
    printf("\n");
}

static void demo_activity2_pid_saturation(void)
{
    const float errs[] = {25.0f, 25.0f, 25.0f, 50.0f, -10.0f};
    const int n = (int)(sizeof(errs) / sizeof(errs[0]));
    const float kp = 1.5f, ki = 0.6f, kd = 0.0f;
    const float i_lim = 30.0f, out_lim = 80.0f;
    float p = 0.0f, i = 0.0f, d = 0.0f;
    float last_err = 0.0f, prev_err = 0.0f, state = 0.0f;
    int k;

    printf("=== [活动2] 联调触限测试：位置式 PID (积分上限=30, 输出上限=80) ===\n");
    printf("参数: Kp=%.2f, Ki=%.2f, Kd=%.2f\n", kp, ki, kd);
    printf("| 周期 | 误差(RPM) | 比例P  | 限幅后积分I | 未限幅总和 | 实际输出(%%) | 状态说明         |\n");
    printf("|------|-----------|--------|-------------|------------|-------------|------------------|\n");
    for (k = 0; k < n; k++)
    {
        float e = errs[k];
        float out = position_pid(e, last_err, kp, ki, kd, i_lim, out_lim, &p, &i, &d);
        float sum = p + i + d;
        const char *st = (fabsf(out) >= out_lim - 0.001f) ? "总输出触限(±80%)"
                       : (fabsf(i) >= i_lim - 0.001f) ? "积分触限(±30)   "
                       : (e < 0.0f) ? "反向误差迅速退饱和" : "正常未触限       ";
        printf("| %4d | %9.2f | %6.2f | %11.2f | %10.2f | %11.2f | %s |\n",
               k + 1, e, p, i, sum, clean_zero(out), st);
        last_err = e;
    }
    printf("\n");

    p = 0.0f; i = 0.0f; d = 0.0f;
    last_err = 0.0f; prev_err = 0.0f; state = 0.0f;
    printf("=== [活动2] 联调触限测试：增量式 PID (积分上限=30, 输出上限=80) ===\n");
    printf("参数: Kp=%.2f, Ki=%.2f, Kd=%.2f\n", kp, ki, kd);
    printf("| 周期 | 误差(RPM) | 比例增量dP | 限幅后积分I | 未限幅累计State | 实际输出(%%) | 状态说明         |\n");
    printf("|------|-----------|------------|-------------|-----------------|-------------|------------------|\n");
    for (k = 0; k < n; k++)
    {
        float e = errs[k];
        float out = incremental_pid(e, last_err, prev_err, &state, kp, ki, kd,
                                    i_lim, out_lim, &p, &i, &d);
        const char *st = (fabsf(out) >= out_lim - 0.001f) ? "总输出触限(±80%)"
                       : (fabsf(i) >= i_lim - 0.001f) ? "积分触限(±30)   "
                       : (e < 0.0f) ? "反向误差迅速退饱和" : "正常未触限       ";
        printf("| %4d | %9.2f | %10.2f | %11.2f | %15.2f | %11.2f | %s |\n",
               k + 1, e, p, i, state, clean_zero(out), st);
        prev_err = last_err;
        last_err = e;
    }
    printf("\n全部活动 1 与活动 2 算法断言测试均已通过（PASS）。\n");
}

int main(void)
{
    demo_activity1_position_pid();
    demo_activity1_incremental_pid();
    demo_activity2_helpers();
    demo_activity2_pid_saturation();
    return 0;
}
