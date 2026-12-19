#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "task2.h"
#define NEAR(a,b) assert(fabsf((a)-(b)) < 0.0001f)
int main(void)
{
    float p=0, i=0, d=0, out, state;
    float history[5]={0};
    NEAR(integral_limit(12, 10), 10);
    NEAR(integral_limit(-12, 10), -10);
    NEAR(integral_limit(3, 10), 3);
    NEAR(integral_limit(3, 0), 0);
    NEAR(output_limit(120, 100), 100);
    NEAR(output_limit(-120, 100), -100);
    NEAR(output_limit(20, 100), 20);
    out=position_pid(10, 8, 2, 0.5f, 3, 12, 100, &p, &i, &d);
    NEAR(out,31); NEAR(p,20); NEAR(i,5); NEAR(d,6);
    out=position_pid(10, 10, 2, 0.5f, 3, 12, 100, &p, &i, &d);
    NEAR(out,30); NEAR(i,10);
    out=position_pid(10, 10, 2, 0.5f, 3, 12, 25, &p, &i, &d);
    NEAR(out,25); NEAR(i,12);
    out=position_pid(-10, 10, 2, 1, 0, 12, 100, &p, &i, &d);
    NEAR(i,2); NEAR(out,-18);
    i=0; state=20;
    out=incremental_pid(10, 8, 7, &state, 2, 0.5f, 3, 12, 100, &p, &i, &d);
    NEAR(out,32); NEAR(p,4); NEAR(i,5); NEAR(d,3);
    out=incremental_pid(10, 10, 8, &state, 2, 0.5f, 3, 12, 100, &p, &i, &d);
    NEAR(out,31); NEAR(i,10);
    i=0; out=0; state=0;
    for (int n=0; n<20; n++)
        out=incremental_pid(10,10,10,&state,0,1,0,12,100,&p,&i,&d);
    NEAR(i,12); NEAR(out,12);
    out=incremental_pid(-10,-10,-10,&state,0,1,0,12,100,&p,&i,&d);
    NEAR(i,2); NEAR(out,2);
    state=0;
    out=incremental_pid(-100,0,0,&state,5,0,0,12,100,&p,&i,&d);
    NEAR(out,-100);
    NEAR(rampFilter(100,0,600,0.01f),6);
    NEAR(rampFilter(-100,0,600,0.01f),-6);
    NEAR(rampFilter(3,0,600,0.01f),3);
    NEAR(rampFilter(100,5,600,0),5);
    NEAR(averageFilter(10,history,5),2);
    NEAR(averageFilter(20,history,5),6);
    NEAR(averageFilter(30,history,5),12);
    NEAR(averageFilter(40,history,5),20);
    NEAR(averageFilter(50,history,5),30);
    NEAR(averageFilter(60,history,5),40);
    NEAR(averageFilter(7,history,1),7);
    /* Default teaching limits must allow integral action within full duty. */
    assert(TASK2_INTEGRAL_LIMIT > 0);
    assert(TASK2_INTEGRAL_LIMIT < TASK2_OUTPUT_LIMIT);
    assert(TASK2_OUTPUT_LIMIT > 0 && TASK2_OUTPUT_LIMIT <= 100);
    NEAR(output_limit(150, TASK2_OUTPUT_LIMIT), TASK2_OUTPUT_LIMIT);
    i=0;
    for (int n=0; n<100; n++)
        out=position_pid(10,10,0,1,0,TASK2_INTEGRAL_LIMIT,
                         TASK2_OUTPUT_LIMIT,&p,&i,&d);
    NEAR(i,TASK2_INTEGRAL_LIMIT); NEAR(out,TASK2_INTEGRAL_LIMIT);
    puts("PASS: six core algorithms, PID state/saturation, ramp and moving average");
    return 0;
}
