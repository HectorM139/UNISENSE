/*
 * mixer.h
 *
 *  Created on: Dec 14, 2026
 *      Author: hector
 */

#ifndef MIXER_H
#define MIXER_H

typedef struct {
    float front_left;
    float front_right;
    float rear_left;
    float rear_right;
} MotorOutputs;

MotorOutputs Mixer_Update(float throttle,
                          float roll,
                          float pitch,
                          float yaw);

#endif
