#pragma once

#include <iostream>
#include "Servo.h"
#include "ESC.h"
#include <array>


struct ControlOutput {
    float roll;     // -1.0 to 1.0 (Left/Right)
    float pitch;    // -1.0 to 1.0 (Down/Up)
    float yaw;      // -1.0 to 1.0 (Left/Right)
    float throttle; //  0.0 to 1.0 (Power)
};



class FlightController {
public:
    //FlightController();
    void begin();
    // Initialize the flight controller with PID parameters from a config file
    ControlOutput update(float currentPitch, float currentRoll, float currentYaw, float currentSpeed,
               float desiredPitch, float desiredRoll, float desiredYaw, float desiredSpeed, float dt);

    // Update function that also receives angular velocity information for better control
    void updateWithRates(float currentPitch, float currentRoll, float currentYaw, float currentSpeed,
                        float pitchRate, float rollRate, float yawRate,
                        float desiredPitch, float desiredRoll, float desiredYaw, float desiredSpeed, float dt);

    // Get the current actuator outputs
    float getPitchOutput() const;
    float getRollOutput () const;
    float getYawOutput() const;

    ~FlightController();

private:

    float pitchOutput = 0.0f;
    float rollOutput = 0.0f;
    float yawOutput = 0.0f;
    float motorSpeed = 0.0f;

    float prevPitchError = 0.0f;
    float prevRollError = 0.0f;
    float prevYawError = 0.0f;
    float prevSpeedError = 0.0f;

    float integralPitch = 0.0f;
    float integralRoll = 0.0f;
    float integralYaw = 0.0f;
    float integralSpeed = 0.0f;
    
    // Angular velocity information from gyro/simulation
    float angularVelPitch = 0.0f;
    float angularVelRoll = 0.0f;
    float angularVelYaw = 0.0f;


    // Init control gains
    void initDefaultPIDs();

    // PID variables for pitch, roll, yaw, and speed
    // PID variables for pitch
    float kp_pitch, ki_pitch, kd_pitch;

    // PID variables for roll
    float kp_roll, ki_roll, kd_roll;

    // PID variables for yaw
    float kp_yaw, ki_yaw, kd_yaw;

    // PID variables for speed control
    float kp_speed, ki_speed, kd_speed;

    // Actuator outputs - initialized to prevent garbage values
    float aileronR = 0.0f;
    float aileronL = 0.0f; 
    float vTailR = 0.0f;
    float vTailL = 0.0f;
    

};
