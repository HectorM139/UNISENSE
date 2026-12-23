/*
 * safety.c
 *
 *  Created on: Dec 14, 2026
 *      Author: hector
 */


#include "safety.h"
#include <stddef.h>
#include <math.h>

void Safety_Init(SafetySystem *safety)
{
    if (safety == NULL) {
        return;
    }

    *safety = (SafetySystem){0};
    safety->state = DISARMED;
}

void Safety_Update(SafetySystem *safety)
{
    if (safety == NULL) {
        return;
    }

    bool valid = safety->receiver_valid &&
                 safety->imu_valid &&
                 safety->calibration_complete &&
                 isfinite(safety->throttle) &&
                 safety->throttle >= 0.0f &&
                 safety->throttle <= 1.0f;

    switch (safety->state) {

    case DISARMED:
        if (valid &&
            safety->arm_requested &&
            safety->throttle <= 0.05f) {
            safety->state = ARMED;
        }
        break;

    case ARMED:
        if (!valid) {
            safety->state = FAILSAFE;
        } else if (!safety->arm_requested) {
            safety->state = DISARMED;
        }
        break;

    case FAILSAFE:
        if (valid && !safety->arm_requested) {
            safety->state = DISARMED;
        }
        break;

    default:
        safety->state = FAILSAFE;
        break;
    }
}

bool Safety_IsArmed(const SafetySystem *safety)
{
    return safety != NULL && safety->state == ARMED;
}
