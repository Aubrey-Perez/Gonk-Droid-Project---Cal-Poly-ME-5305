#ifndef SERVO_H
#define SERVO_H

#include "main.h"

struct ServoCalibration
{
    TIM_HandleTypeDef* timer;
    uint32_t channel;

    float zeroPulse;
    float usPerRad;
    float direction;

    float minPulse;
    float maxPulse;

    float minAngle;
    float maxAngle;
};

bool Servo_IsValid(
    const ServoCalibration& servo,
    float angle
);

bool Servo_WriteAngle(
    const ServoCalibration& servo,
    float angle
);

#endif
