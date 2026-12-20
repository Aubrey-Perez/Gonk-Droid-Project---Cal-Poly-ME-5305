/*
 * servo_drive.h
 *
 *  Created on: Nov 9, 2026
 *      Author: Aubrey Perez
 *
 *  Header file for the servo driver. Expected for function  None of the functions intended to block code.
 *  Expected for StopServo to execute until otherwise commanded. GetPos will be used consistently. StopServo and ChangeGains
 *  expected to be near instantaneous. GetPos expected to update at least every 87 microseconds (from calculations).
 *  Functions will include timeout errors.
 *
 */

#include <stdint.h>
#include "main.h"

#ifndef SERVO_DRIVE_H_
#define SERVO_DRIVE_H_

class Servo {       // The class - Allows the creation of a servo object
  public:             // Access specifier
	TIM_HandleTypeDef *TIM_handle;  // Which timer to use (ex htim1)
    uint32_t DRIVE_PIN;  // Driving PWM pin
    uint32_t FEED_PIN;   // Receiving feedback pin
    uint32_t DES_POS;     // Desired position of servo
    uint32_t POS;        // Positional value of servo

    // Methods
    void DriveServo(uint32_t position, uint32_t speed); // Drives the servo to a certain position at a certain speed
    void StopServo(); // Halts servo
    void GetPos(); // Gets current servo position

    void ChangeGains(uint32_t P, uint32_t I, uint32_t D); // Optional, changes current control gains for tuning

};

#endif /* SERVO_DRIVE_H_ */

