#pragma once

#include <iostream>
#include "Servo.h"
#include "ESC.h"


class FlightController {
public:
    //FlightController();
    void begin();
    // Initialize the flight controller with PID parameters from a config file
    void update(float currentPitch, float currentRoll, float currentYaw, float currentSpeed, 
               float desiredPitch, float desiredRoll, float desiredYaw, float desiredSpeed, float dt);

    // Update function that also receives angular velocity information for better control
    void updateWithRates(float currentPitch, float currentRoll, float currentYaw, float currentSpeed,
                        float pitchRate, float rollRate, float yawRate,
                        float desiredPitch, float desiredRoll, float desiredYaw, float desiredSpeed, float dt);

    // Get the current actuator outputs
    float getPitchOutput() const;
    float getRollOutput () const;
    float getYawOutput() const;

    
    std::array<float, 5> getActuators() const;

    // Get the current actuator outputs as a tuple
    void setActuators(Servo* left, Servo* right, Servo* v1, Servo* v2, ESC* motor);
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


    // Load PID configuration from a JSON file
    void loadPIDConfig(const std::string& filename);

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

    // Pointers to servo objects for control surfaces
    Servo* leftAileron = nullptr;
    Servo* rightAileron = nullptr;
    Servo* vTailLeft = nullptr;
    Servo* vTailRight = nullptr;
    ESC* motor = nullptr;
    

};