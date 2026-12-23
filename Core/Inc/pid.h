/*
 * pid.h
 *
 *  Created on: Dec 14, 2026
 *      Author: hector
 */

#ifndef PID_H
#define PID_H

#include <stdint.h>

typedef struct {
    float kp;
    float ki;
    float kd;

    float integral;
    float previous_error;
    float limit;

    uint8_t initialized;
} PID;

float PID_Update(PID *pid, float target,
                 float measured, float dt);

void PID_Reset(PID *pid);

#endif
