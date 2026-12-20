# Gonk-Droid-Project---Cal-Poly-ME-5305
The GitHub repository for the Gonk Droid robot built by Arjun Yang and Aubrey Perez. This project was conducted in Cal Poly's ME 5305 class in fall 2026.
The website is linked here.

The files in this repository are C and C++ programming files used in making the Gonk droid complete the intended tasks. The files are described as follows:

- Project_Layout.ioc -> File showing firmware setup for the STM32G491 MCU.
- main.cpp -> The main file that holds the primary tasks and states of programming. This file uses the other driver files and includes a UART communication protocol that allows information to be sent and received to and from the robot.
- WADC.cpp -> The driver file for the ADS1235 ADC to receive information from the force sensing resistor.
- bmi.cpp -> The driver file for the BMI270 IMU to poll for orientation and acceleration data of the robot.
- servo.cpp -> The driver file for the MG996R servo to initialize and create actuation in the servo arms.
- urm37.cpp -> (The USEN?)
- gait.cpp -> (stuff about the gait code)
- kinematics.cpp -> (stuff about the kinematics code)

- main.h -> Header file for main.cpp.
- WADC.h -> Header file for WADC.cpp.
- bmi.h -> Header file for bmi.cpp.
- servo.h -> Header file for servo.cpp.
- urm37.h -> Header file for urm37.cpp.
- gait.h -> Header file for gait.cpp.
- kinematics.h -> Header file for kinematics.cpp.
