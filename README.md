# Gonk-Droid-Project---Cal-Poly-ME-5305
The GitHub repository for the Gonk Droid robot built by Arjun Yang and Aubrey Perez. This project was conducted in Cal Poly's ME 5305 class in fall 2026.
The website is linked here.

The files in this repository are C and C++ programming files used in making the Gonk droid complete the intended tasks. The files are described as follows:

- Project_Layout.ioc -> File showing firmware setup for the STM32G491 MCU.
- main.cpp -> The main file that holds the primary tasks and states of programming. This file uses the other driver files and includes a UART communication protocol that allows information to be sent and received to and from the robot.
- WADC.cpp -> The driver file for the ADS1235 ADC to receive information from the force sensing resistor.
- servo.cpp -> The driver file for the MG996R servo to initialize and create actuation in the servo arms.
- urm37.cpp -> The driver file for the Ultrasonic Sensor
- gait.cpp -> The driver file for the gait development to calculate desired foot position
- kinematics.cpp -> The driver file for the IK to calculate joint angles for each joint

- main.h -> Header file for main.cpp.
- WADC.h -> Header file for WADC.cpp.
- servo.h -> Header file for servo.cpp.
- urm37.h -> Header file for urm37.cpp.
- gait.h -> Header file for gait.cpp.
- kinematics.h -> Header file for kinematics.cpp.

There are also a few files pulled from the BoschBMI270API which include: bmi270.h, bmi2.h, bmi2_defs.h, bmi2.c, & bmi270.c
