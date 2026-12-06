/**
 * @file    pid.h
 * @brief   增量式 PID（速度环）
 */
#ifndef PID_H
#define PID_H

#include <stdint.h>

typedef struct {
    float kp;
    float ki;
    float kd;
    float err1;
    float err2;
    float out;
    float out_limit;
} pid_t;

void pid_init(pid_t *p, float kp, float ki, float kd, float out_limit);
void pid_reset(pid_t *p, float out);
float pid_update(pid_t *p, float target, float actual);

#endif /* PID_H */
