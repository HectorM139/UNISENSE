/*
 * pid.c
 *
 *  Created on: Dec 14, 2026
 *      Author: hector
 */


#include "pid.h"
#include <stddef.h>

static float Clamp(float value, float limit)
{
    if (value > limit) {
        return limit;
    }

    if (value < -limit) {
        return -limit;
    }

    return value;
}

float PID_Update(PID *pid, float target,
                 float measured, float dt)
{
    if (pid == NULL || dt <= 0.0f) {
        return 0.0f;
    }

    float error = target - measured;

    // Proportional
    float p = pid->kp * error;

    // Integral
    pid->integral += pid->ki * error * dt;
    pid->integral = Clamp(pid->integral, pid->limit);

    // Derivative
    float d = 0.0f;

    if (pid->initialized) {
        d = pid->kd * (error - pid->previous_error) / dt;
    }

    pid->previous_error = error;
    pid->initialized = 1;

    // Combined output
    return Clamp(p + pid->integral + d, pid->limit);
}

void PID_Reset(PID *pid)
{
    if (pid == NULL) {
        return;
    }

    pid->integral = 0.0f;
    pid->previous_error = 0.0f;
    pid->initialized = 0;
}
