#include <iostream>
#include <cmath>

#include "../include/Servo.h" 


// Init method to set up the servo
void Servo::begin() {
    angle = 90.0;
    std::cout << "[Servo] Initialized with angle: " << angle << " degrees" << std::endl;
}

// Method to set the angle of the servo (in degrees)
void Servo::setAngle(float newAngle) {
    // Actuator angle at 0 degrees means servo angle of 90 degrees
    angle = newAngle+90;
    //std::cout << "Servo angle set to: " << angle << " degrees" << std::endl;
}

// Method to get the current angle of the servo
float Servo::getAngle() const {
    return angle;
}

// Method to get the position in radians for visualization
float Servo::getPosition() const {
    // Convert from degrees to radians and adjust for the 90-degree offset
    return (angle - 90.0f) * M_PI / 180.0f;
}

// Simulate the behavior of the servo over time
void Servo::update() {
    // For simulation, we can just print the current angle as an example
    //std::cout << "Updating servo, current angle: " << angle << std::endl;
}

Servo::~Servo() {
    std::cout << "[Servo] Destroyed" << std::endl;
}
