/**
 * @file    test_activity1.c
 * @brief   任务二活动一（未触限工况）位置式与增量式速度 PID 逐周期测试程序
 * @note    1. 本测试仅覆盖活动一两个核心函数（position_pid / incremental_pid），
 *             不依赖活动二尚未实现的限幅/斜坡/均值滤波函数。
 *          2. 所有测试用例均为未触限工况，包含多周期连续运行、误差变号（+ -> -）、
 *             以及“负输出增量但总输出仍为正”与“总输出为负”的对比场景。
 *          3. 若电脑安装有桌面版 GCC，可直接编译运行：
 *             gcc -std=c99 -Wall -Wextra -Werror -pedantic -I task2 task2/task2.c tests/test_activity1.c -lm -o test_activity1.exe
 */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "task2.h"

#define NEAR(a, b) assert(fabsf((a) - (b)) < 0.0001f)

typedef struct {
    float err;
    float last_err;
    float prev_err;
    float exp_p;
    float exp_i;
    float exp_d;
    float exp_out;
    const char *note;
} PidTestStep;

static void run_position_suite(void)
{
    const float kp = 2.0f, ki = 0.5f, kd = 0.0f;
    const float i_limit = 100.0f, out_limit = 100.0f;
    float p = 0.0f, i = 0.0f, d = 0.0f, out;
    const PidTestStep steps[] = {
        { 10.0f,  8.0f, 0.0f,  20.0f,  5.0f, 0.0f, 25.0f, "正向加速，P/I 均为正，D=0"},
        { 10.0f, 10.0f, 0.0f,  20.0f, 10.0f, 0.0f, 30.0f, "误差保持不变，I 累加"},
        {  4.0f, 10.0f, 0.0f,   8.0f, 12.0f, 0.0f, 20.0f, "误差减小，P 回落，I 继续累加"},
        { -6.0f,  4.0f, 0.0f, -12.0f,  9.0f, 0.0f, -3.0f, "误差变号(+->-)，I 回退，总输出翻负"},
        { -6.0f, -6.0f, 0.0f, -12.0f,  6.0f, 0.0f, -6.0f, "负误差保持，I 继续减小"},
        {  0.0f, -6.0f, 0.0f,   0.0f,  6.0f, 0.0f,  6.0f, "误差归零，靠累计 I 维持稳态输出"}
    };
    const int n = (int)(sizeof(steps) / sizeof(steps[0]));

    printf("=== 活动一：位置式 PI（position_pid, Kd=0）未触限逐周期测试 ===\n");
    printf("参数: Kp=%.1f, Ki=%.1f, Kd=%.1f, i_limit=%.1f, out_limit=%.1f, 初始 I=0.0\n",
           kp, ki, kd, i_limit, out_limit);
    printf("| 周期 | e(k) | e(k-1) | P项 | 累计I项 | D项 | 预期占空比(%%) | 实际返回值(%%) | 说明 |\n");
    printf("|---:|---:|---:|---:|---:|---:|---:|---:|---|\n");

    for (int k = 0; k < n; k++) {
        out = position_pid(steps[k].err, steps[k].last_err,
                           kp, ki, kd, i_limit, out_limit,
                           &p, &i, &d);
        printf("| %d | %.1f | %.1f | %.1f | %.1f | %.1f | %.1f | %.1f | %s |\n",
               k + 1, steps[k].err, steps[k].last_err,
               p, i, d, steps[k].exp_out, out, steps[k].note);
        NEAR(p, steps[k].exp_p);
        NEAR(i, steps[k].exp_i);
        NEAR(d, steps[k].exp_d);
        NEAR(out, steps[k].exp_out);
    }
    printf("\n");
}

static void run_incremental_suite(void)
{
    const float kp = 2.0f, ki = 0.5f, kd = 0.0f;
    const float i_limit = 100.0f, out_limit = 100.0f;
    float p = 0.0f, i = 0.0f, d = 0.0f, state = 20.0f, out;
    const PidTestStep steps[] = {
        { 10.0f,  8.0f,  7.0f,   4.0f,  5.0f, 0.0f, 29.0f, "正向增量(+9)，总输出增至 +29%"},
        { 10.0f, 10.0f,  8.0f,   0.0f, 10.0f, 0.0f, 34.0f, "误差不变，ΔP=0，纯靠 ΔI=+5 增至 +34%"},
        {  4.0f, 10.0f, 10.0f, -12.0f, 12.0f, 0.0f, 24.0f, "负增量(-10)，总输出 +24% 仍正向驱动"},
        { -6.0f,  4.0f, 10.0f, -20.0f,  9.0f, 0.0f,  1.0f, "误差变号(+->-)，总输出降至 +1% 仍微正向"},
        { -6.0f, -6.0f,  4.0f,   0.0f,  6.0f, 0.0f, -2.0f, "负增量(-3)，总输出翻负 -2%（反向/制动）"},
        {  0.0f, -6.0f, -6.0f,  12.0f,  6.0f, 0.0f, 10.0f, "误差归零，Δu=+12 恢复正向维持"}
    };
    const int n = (int)(sizeof(steps) / sizeof(steps[0]));

    printf("=== 活动一：增量式 PI（incremental_pid, Kd=0）未触限逐周期测试 ===\n");
    printf("参数: Kp=%.1f, Ki=%.1f, Kd=%.1f, i_limit=%.1f, out_limit=%.1f, 初始 state=20.0, 初始 I=0.0\n",
           kp, ki, kd, i_limit, out_limit);
    printf("| 周期 | e(k) | e(k-1) | e(k-2) | ΔP项 | 累计I项 | ΔD项 | 预期占空比(%%) | 实际返回值(%%) | 说明 |\n");
    printf("|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|\n");

    for (int k = 0; k < n; k++) {
        out = incremental_pid(steps[k].err, steps[k].last_err, steps[k].prev_err,
                              &state, kp, ki, kd, i_limit, out_limit,
                              &p, &i, &d);
        printf("| %d | %.1f | %.1f | %.1f | %.1f | %.1f | %.1f | %.1f | %.1f | %s |\n",
               k + 1, steps[k].err, steps[k].last_err, steps[k].prev_err,
               p, i, d, steps[k].exp_out, out, steps[k].note);
        NEAR(p, steps[k].exp_p);
        NEAR(i, steps[k].exp_i);
        NEAR(d, steps[k].exp_d);
        NEAR(out, steps[k].exp_out);
        NEAR(state, steps[k].exp_out); /* 未触限时内部状态应等于返回总输出 */
    }
    printf("\n");
}

static void run_default_param_suite(void)
{
    float p = 0.0f, i = 0.0f, d = 0.0f, out;
    const float errs[] = { 10.0f, 20.0f, 0.0f, -15.0f };
    float last = 0.0f;

    printf("=== 活动一：task2.h 默认参数（纯 P 控制）验证 ===\n");
    printf("参数: Kp=%.1f, Ki=%.1f, Kd=%.1f, TASK2_PID_INCREMENTAL=%d\n",
           TASK2_LEFT_KP, TASK2_LEFT_KI, TASK2_LEFT_KD, TASK2_PID_INCREMENTAL);
    for (int k = 0; k < 4; k++) {
        out = position_pid(errs[k], last,
                           TASK2_LEFT_KP, TASK2_LEFT_KI, TASK2_LEFT_KD,
                           TASK2_INTEGRAL_LIMIT, TASK2_OUTPUT_LIMIT,
                           &p, &i, &d);
        NEAR(p, errs[k] * TASK2_LEFT_KP);
        NEAR(i, 0.0f);
        NEAR(d, 0.0f);
        NEAR(out, errs[k] * TASK2_LEFT_KP);
        last = errs[k];
    }
    printf("PASS: default parameter P-only response matches expected values.\n\n");
}

int main(void)
{
    run_position_suite();
    run_incremental_suite();
    run_default_param_suite();
    puts("PASS: Activity 1 position_pid & incremental_pid unclipped multi-cycle tests");
    return 0;
}
