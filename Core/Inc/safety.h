/*
 * safety.h
 *
 *  Created on: Dec 14, 2026
 *      Author: hector
 */

#ifndef SAFETY_H
#define SAFETY_H

#include <stdint.h>
#include <stdbool.h>

typedef enum {
    DISARMED,
    ARMED,
    FAILSAFE
} SafetyState;

typedef struct {
    SafetyState state;

    bool receiver_valid;
    bool imu_valid;
    bool calibration_complete;
    bool arm_requested;

    float throttle;
} SafetySystem;

void Safety_Init(SafetySystem *safety);

void Safety_Update(SafetySystem *safety);

bool Safety_IsArmed(const SafetySystem *safety);

#endif
