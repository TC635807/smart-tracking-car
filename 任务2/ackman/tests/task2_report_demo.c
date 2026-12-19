#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "task2.h"

#define CHECK_NEAR(a, b) assert(fabsf((a) - (b)) < 0.001f)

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

    printf("=== [Activity 1] position_pid (Unclamped, Multi-cycle + Sign Reversal) ===\n");
    printf("Gains: Kp=%.2f, Ki=%.2f, Kd=%.2f | Limits: I_lim=%.1f, Out_lim=%.1f\n",
           kp, ki, kd, i_lim, out_lim);
    printf("| Cycle | Err(RPM) | LastErr |   P_out |   I_acc |   D_out | Exp_Out(%%) | Act_Out(%%) |\n");
    printf("|-------|----------|---------|---------|---------|---------|------------|------------|\n");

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

        printf("| %5d | %8.2f | %7.2f | %7.2f | %7.2f | %7.2f | %10.2f | %10.2f |\n",
               k + 1, e, last_err, p, i, d, exp_out, act_out);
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

    printf("=== [Activity 1] incremental_pid (Unclamped, Multi-cycle + Sign Reversal) ===\n");
    printf("Gains: Kp=%.2f, Ki=%.2f, Kd=%.2f | Limits: I_lim=%.1f, Out_lim=%.1f\n",
           kp, ki, kd, i_lim, out_lim);
    printf("| Cycle | Err(RPM) | dP_out |  I_acc | dD_out | Delta_u | State_acc | Exp_Out(%%) | Act_Out(%%) |\n");
    printf("|-------|----------|--------|--------|--------|---------|-----------|------------|------------|\n");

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

        printf("| %5d | %8.2f | %6.2f | %6.2f | %6.2f | %7.2f | %9.2f | %10.2f | %10.2f |\n",
               k + 1, e, p, i, d, exp_du, state, exp_state, act_out);
        prev_err = last_err;
        last_err = e;
    }
    printf("\n");
}

static void demo_activity2_helpers(void)
{
    printf("=== [Activity 2] Helper 1 & 2: integral_limit & output_limit ===\n");
    printf("| Function       |   Input | Limit | Expected | Actual |\n");
    printf("|----------------|---------|-------|----------|--------|\n");
    {
        const struct { const char *name; float in; float lim; float exp; int is_out; } cases[] = {
            {"integral_limit",  15.0f, 30.0f,  15.0f, 0},
            {"integral_limit",  45.0f, 30.0f,  30.0f, 0},
            {"integral_limit", -45.0f, 30.0f, -30.0f, 0},
            {"integral_limit",  10.0f,  0.0f,   0.0f, 0},
            {"output_limit",    35.0f, 80.0f,  35.0f, 1},
            {"output_limit",   120.0f, 80.0f,  80.0f, 1},
            {"output_limit",   -95.0f, 80.0f, -80.0f, 1},
            {"output_limit",   -20.0f,  0.0f,   0.0f, 1}
        };
        int k;
        for (k = 0; k < (int)(sizeof(cases) / sizeof(cases[0])); k++)
        {
            float act = cases[k].is_out
                        ? output_limit(cases[k].in, cases[k].lim)
                        : integral_limit(cases[k].in, cases[k].lim);
            CHECK_NEAR(act, cases[k].exp);
            printf("| %-14s | %7.2f | %5.2f | %8.2f | %6.2f |\n",
                   cases[k].name, cases[k].in, cases[k].lim, cases[k].exp, act);
        }
    }
    printf("\n");

    printf("=== [Activity 2] Helper 3: rampFilter (rate=600 RPM/s, dt=0.01s -> max_step=6 RPM) ===\n");
    printf("| Step | Scenario | Target | LastOut | Expected | Actual |\n");
    printf("|------|----------|--------|---------|----------|--------|\n");
    {
        const struct { const char *tag; float target; float exp; float dt; } steps[] = {
            {"Accel 1", 20.0f,  6.0f, 0.01f},
            {"Accel 2", 20.0f, 12.0f, 0.01f},
            {"Accel 3", 20.0f, 18.0f, 0.01f},
            {"Reach",   20.0f, 20.0f, 0.01f},
            {"Decel 1",  5.0f, 14.0f, 0.01f},
            {"Decel 2",  5.0f,  8.0f, 0.01f},
            {"Reach",    5.0f,  5.0f, 0.01f},
            {"Hold dt0",50.0f,  5.0f, 0.00f}
        };
        float last = 0.0f;
        int k;
        for (k = 0; k < (int)(sizeof(steps) / sizeof(steps[0])); k++)
        {
            float act = rampFilter(steps[k].target, last, 600.0f, steps[k].dt);
            CHECK_NEAR(act, steps[k].exp);
            printf("| %4d | %-8s | %6.2f | %7.2f | %8.2f | %6.2f |\n",
                   k + 1, steps[k].tag, steps[k].target, last, steps[k].exp, act);
            last = act;
        }
    }
    printf("\n");

    printf("=== [Activity 2] Helper 4: averageFilter (window=5, zero-init) ===\n");
    printf("| Step | Input(%%) | Window History [0..4]                  | Expected | Actual |\n");
    printf("|------|----------|----------------------------------------|----------|--------|\n");
    {
        const float inputs[] = {10.0f, 20.0f, 30.0f, 40.0f, 50.0f, 60.0f};
        const float exps[]   = { 2.0f,  6.0f, 12.0f, 20.0f, 30.0f, 40.0f};
        float hist[5] = {0.0f};
        int k;
        for (k = 0; k < 6; k++)
        {
            float act = averageFilter(inputs[k], hist, 5);
            CHECK_NEAR(act, exps[k]);
            printf("| %4d | %8.2f | [%5.1f, %5.1f, %5.1f, %5.1f, %5.1f] | %8.2f | %6.2f |\n",
                   k + 1, inputs[k], hist[0], hist[1], hist[2], hist[3], hist[4], exps[k], act);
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

    printf("=== [Activity 2] Coupled Saturation Test: position_pid (I_lim=30, Out_lim=80) ===\n");
    printf("Gains: Kp=%.2f, Ki=%.2f, Kd=%.2f\n", kp, ki, kd);
    printf("| Cycle | Err(RPM) |   P_out | I_acc(clamped) | UnclampedSum | Act_Out(%%) | Status |\n");
    printf("|-------|----------|---------|----------------|--------------|------------|--------|\n");
    for (k = 0; k < n; k++)
    {
        float e = errs[k];
        float out = position_pid(e, last_err, kp, ki, kd, i_lim, out_lim, &p, &i, &d);
        float sum = p + i + d;
        const char *st = (fabsf(out) >= out_lim - 0.001f) ? "OUT_SAT"
                       : (fabsf(i) >= i_lim - 0.001f) ? "I_SAT" : "NORMAL";
        printf("| %5d | %8.2f | %7.2f | %14.2f | %12.2f | %10.2f | %-6s |\n",
               k + 1, e, p, i, sum, out, st);
        last_err = e;
    }
    printf("\n");

    p = 0.0f; i = 0.0f; d = 0.0f;
    last_err = 0.0f; prev_err = 0.0f; state = 0.0f;
    printf("=== [Activity 2] Coupled Saturation Test: incremental_pid (I_lim=30, Out_lim=80) ===\n");
    printf("Gains: Kp=%.2f, Ki=%.2f, Kd=%.2f\n", kp, ki, kd);
    printf("| Cycle | Err(RPM) |  dP_out | I_acc(clamped) | State(unclip) | Act_Out(%%) | Status |\n");
    printf("|-------|----------|---------|----------------|---------------|------------|--------|\n");
    for (k = 0; k < n; k++)
    {
        float e = errs[k];
        float out = incremental_pid(e, last_err, prev_err, &state, kp, ki, kd,
                                    i_lim, out_lim, &p, &i, &d);
        const char *st = (fabsf(out) >= out_lim - 0.001f) ? "OUT_SAT"
                       : (fabsf(i) >= i_lim - 0.001f) ? "I_SAT" : "NORMAL";
        printf("| %5d | %8.2f | %7.2f | %14.2f | %13.2f | %10.2f | %-6s |\n",
               k + 1, e, p, i, state, out, st);
        prev_err = last_err;
        last_err = e;
    }
    printf("\nALL ACTIVITY 1 & 2 DEMO CHECKS PASSED.\n");
}

int main(void)
{
    demo_activity1_position_pid();
    demo_activity1_incremental_pid();
    demo_activity2_helpers();
    demo_activity2_pid_saturation();
    return 0;
}
