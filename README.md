# MPC-Flight-Controller
The name of this repo is a bit outdated, since I'm not using model predictive control anymore :)

# What is this repo for
This repo is to document the software development of an autopilot system based on a modified variant of L1 guidance and PID (sometimes no I, sometimes no D) control algorithms, with sensor data conditioning performed via EKF.

# What hardware is used
The list will change as modules are added/removed/ but for now the list is:

## Sensors
- ICM20948 - IMU with accelerometer, gyroscope and magnetometer (with a temperature sensor to boot but its gonna remain unused) - see ICM_suite.h library in src/C&C++/include
- BMP390 - Barometric pressure sensor module used for PX4 (library to be made)
- MS5611 - static pressure sensor used in airspeed measurement module via pitot tube (used commonly with px4)

## MCU
- STM32F411CEU6 "Black Pill" - 100MHz + FPU and integrated SWD debug pins

# What is used in terms of dev environment
For simplicity (and because VS Code is a very neat and customizable editor) PlatformIO is used, configured to allow for flashing via JLink debugger. Building of SW is also done within PIO for 
simplicity's sake, but should it be necessary a switch to CMAKE or something similar will be considered, its all in a TBD state for now

# What are the goals at the current moment?
The goals can be divided into a few groups I suppose

## Sensor goals
- Write small, light no bullshit library for reading ICM20948 data as fast as possible 
    - Currently, the ability to read the axes fully and display the data is implemented, however not tested because of issues with jlink and ozone sometimes displaying incorrect readings,
      I assume this is due to wire contact issues because when the wires are moved the readings return to normal
    - Magnetometer data reading must be implemented as well, need to research this in the datasheet

- Write a small, lightweight library for getting BMP data
- Write a small, lightweight library for getting airspeed sensor data
- Write a lib for a GPS sensor (to be sourced)

## External module integration goals
- Source and write driver for LoRa module (to be sourced)
- Write small driver for servos (SG90s, really simple 50Hz PWM operation with integrated closed loop control of angle)

## Internal software goals
- Implement L1 and PID control algorithms used in sims in C to get the same effect as in the existing matlab implementation
- Implement management of operating modes of autopilot (state machine)
- Create simple app to set and process waypoints before uploading waypoint data to mcu via LoRa
- Integrate real time execution via RTOS

## Milestones
- EKF formulation in MATLAB - by end of Oct 2025
- Porting EKF to STM32 - by end of Nov 2025 / mid Dec 2025
- HiL test of EKF in matlab - by end of Dec 2025, mid Jan 2026
- HiL test of control algorithm running on MCU (with EKF) - end of Feb 2026
- HiL test of control algorithm running on MCU with EKF while actuating control surfaces to confirm (qualitatively) correct actuation end of March, mid April 2026

# The general philosophy
- To prioritize lean, light and simple code for hardware. The simpler the better. Don't concern yourself with extra features, we just use RAW data (no integrated LP filtering, no LP/HP filtering in code, no filters except EKF!!!)
- Have fun :)
