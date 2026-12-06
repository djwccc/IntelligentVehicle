/**
 * @file    pid.c
 * @brief   增量式 PID
 *
 * 用增量式而不是位置式，原因：
 *   1. 天然不会积分饱和（输出就是增量累加，不需要额外抗饱和逻辑）
 *   2. 切换目标值时不会因为历史积分产生大跳变
 *   3. 手调时 Kp/Ki/Kd 的物理意义更接近「每次加多少」
 */
#include "pid.h"

static float clampf(float v, float lo, float hi)
{
    if (v > hi) return hi;
    if (v < lo) return lo;
    return v;
}

void pid_init(pid_t *p, float kp, float ki, float kd, float out_limit)
{
    p->kp = kp;
    p->ki = ki;
    p->kd = kd;
    p->err1 = 0.0f;
    p->err2 = 0.0f;
    p->out = 0.0f;
    p->out_limit = out_limit;
}

void pid_reset(pid_t *p, float out)
{
    p->err1 = 0.0f;
    p->err2 = 0.0f;
    p->out = out;
}

float pid_update(pid_t *p, float target, float actual)
{
    float err = target - actual;

    float du = p->kp * (err - p->err1)
             + p->ki * err
             + p->kd * (err - 2.0f * p->err1 + p->err2);

    p->out = clampf(p->out + du, -p->out_limit, p->out_limit);

    p->err2 = p->err1;
    p->err1 = err;
    return p->out;
}
