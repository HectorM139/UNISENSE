/*
 * mixer.c
 *
 *  Created on: Dec 14, 2026
 *      Author: hector
 */


#include "mixer.h"

static float ClampMotor(float value)
{
    if (value > 1.0f) {
        return 1.0f;
    }

    if (value < 0.0f) {
        return 0.0f;
    }

    return value;
}

MotorOutputs Mixer_Update(float throttle,
                          float roll,
                          float pitch,
                          float yaw)
{
    MotorOutputs motors;

    motors.front_left = ClampMotor(
        throttle + roll + pitch - yaw
    );

    motors.front_right = ClampMotor(
        throttle - roll + pitch + yaw
    );

    motors.rear_left = ClampMotor(
        throttle + roll - pitch + yaw
    );

    motors.rear_right = ClampMotor(
        throttle - roll - pitch - yaw
    );

    return motors;
}
