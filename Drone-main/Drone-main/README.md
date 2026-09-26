# Drone Firmware

A custom flight controller for a fixed-wing drone, written in C++.

## Features

- Gyro and motor driver abstraction
- Simulation interface for testing
- Modular code for easy hardware changes

## Folder Structure

- `/src/`: Contains main flight control logic and hardware drivers
- `/include/`: Header files for shared interfaces and structs
- `/sim_interface/`: MAVLink interface for SITL (Software In The Loop) testing
- `/tools/`: Utilities for logging and SITL testing
