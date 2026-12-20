/*
 * servo.cpp
 *
 *  Created on: Dec 9, 2026
 *      Author: Amazi
 */


#include "servo.h"
#include <cmath>

bool Servo_IsValid(
    const ServoCalibration& servo,
    float angle
)
{
    if (!std::isfinite(angle) ||
        angle < servo.minAngle ||
        angle > servo.maxAngle)
    {
        return false;
    }

    float pulse = servo.zeroPulse
                + servo.direction
                * servo.usPerRad
                * angle;

    return std::isfinite(pulse)
        && pulse >= servo.minPulse
        && pulse <= servo.maxPulse;
}

bool Servo_WriteAngle(
    const ServoCalibration& servo,
    float angle
)
{
    if (!Servo_IsValid(servo, angle))
    {
        return false;
    }

    float pulse = servo.zeroPulse
                + servo.direction
                * servo.usPerRad
                * angle;

    __HAL_TIM_SET_COMPARE(
        servo.timer,
        servo.channel,
        static_cast<uint32_t>(pulse)
    );

    return true;
}
