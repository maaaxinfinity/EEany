# Hardware Testing and Prototyping

This directory contains standalone scripts, libraries, and examples for testing and interacting with specific hardware components outside of the main ROS 2 application.

## Contents

-   `motor_cpp/`: A self-contained C++ CMake project for the Haitai motor driver library (`libhaitai_motor`). It includes example programs to test motor functionality independently.
-   `unitreemotor/`: A self-contained C++ CMake project demonstrating how to use the official Unitree Motor SDK to control Unitree actuators.
-   `utils/`: A collection of standalone Python scripts for hardware interaction:
    -   `motor.py`: A Python implementation of the Haitai motor driver.
    -   `weite_imu.py`: A Python driver for Wit-Motion IMUs.
    -   Other scripts for various tests and utilities.

## Purpose

The code in this directory is intended for:

-   Initial hardware bring-up and testing.
-   Prototyping communication protocols.
-   Running performance tests (e.g., the motor trajectory tracking examples).
-   Reference implementations of hardware drivers.

This code is not part of the main `colcon` build and should be built and run independently according to the instructions within each subdirectory (e.g., using CMake for the C++ projects).
