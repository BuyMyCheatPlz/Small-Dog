#ifndef PID_H
#define PID_H

#include "main.h"

typedef struct
{
    float kp;
    float ki;
    float kd;
    float integral_limit;
    float integral;
    float prev_error;
} PID_t;

void PID_Init(PID_t *pid, float kp, float ki, float kd, float integral_limit);
float PID_Compute(PID_t *pid, float target, float current, float dt);

#endif
