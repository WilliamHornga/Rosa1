#include "FlightController.h"
#include <fstream>
#include <filesystem>
#include <iostream>
#include <algorithm>


/*
 * FlightController: Manages the aircraft's control systems
 * 
 * This class implements PID controllers for:
 * - Pitch (elevator control)
 * - Roll (aileron control)  
 * - Yaw (rudder control)
 * - Speed (throttle control)
 *
 * It then mixes these control outputs to drive the actual control surfaces:
 * - Left and right ailerons for roll control
 * - V-tail surfaces for combined pitch and yaw control
 */

void FlightController::begin() {
    // Initialize all control values to zero to prevent garbage values on first update
    // This is critical to avoid actuator "jumping" at startup
    
    // PID controller outputs
    pitchOutput = 0.0f;
    rollOutput = 0.0f;
    yawOutput = 0.0f;
    motorSpeed = 0.0f;
    
    // Error tracking for PID calculations
    prevPitchError = 0.0f;
    prevRollError = 0.0f;
    prevYawError = 0.0f;
    prevSpeedError = 0.0f;
    
    // Integral terms (accumulated error)
    integralPitch = 0.0f;
    integralRoll = 0.0f;
    integralYaw = 0.0f;
    integralSpeed = 0.0f;
    
    // Actuator outputs
    aileronL = 0.0f;
    aileronR = 0.0f;
    vTailL = 0.0f;
    vTailR = 0.0f;
    
    // Load the PID configuration from JSON file
    //loadPIDConfig("src/pid_config.json");

    this->initDefaultPIDs();


    // Define all the control gains for the PID control!


}


ControlOutput FlightController::update(float currentPitch, float currentRoll, float currentYaw, float currentSpeed,
                            float desiredPitch, float desiredRoll, float desiredYaw, float desiredSpeed, float dt) {


	ControlOutput output;

	// --- Pitch PID ---
    float pitchError = desiredPitch - currentPitch;

    // Clamp the integral value for pitch to prevent windup
    const float integralPitchMin = -1.0f;
    const float integralPitchMax = 1.0f;
    
    integralPitch += pitchError * dt;
    integralPitch = std::clamp(integralPitch, integralPitchMin, integralPitchMax);

    float derivativePitch = (pitchError - prevPitchError) / dt;
    float rawPitch = kp_pitch * pitchError + ki_pitch * integralPitch + kd_pitch * derivativePitch;

    // Clamp before return
    output.pitch = std::clamp(rawPitch, -1.0f, 1.0f);
    prevPitchError = pitchError;

    // --- Roll PID ---
    float rollError = desiredRoll - currentRoll;
    const float integralRollMin = -1.0f;
    const float integralRollMax = 1.0f;
    
    integralRoll += rollError * dt;
    integralRoll = std::clamp(integralRoll, integralRollMin, integralRollMax);
    float derivativeRoll = (rollError - prevRollError) / dt;

    float rawRoll = kp_roll * rollError + ki_roll * integralRoll + kd_roll * derivativeRoll;

    output.roll = std::clamp(rawRoll, -1.0f, 1.0f);
    prevRollError = rollError;



    // --- Yaw PID ---
    float yawError = desiredYaw - currentYaw;
    if (yawError > 180.0f || yawError < -180.0f) {
        // Handle angle wrapping for circular values (e.g., yaw)
        while (yawError > 180.0f) yawError -= 360.0f;
        while (yawError < -180.0f) yawError += 360.0f;
    }

    const float integralYawMin = -1.0f;
    const float integralYawMax = 1.0f;
    
    integralYaw += yawError * dt;
    integralYaw = std::clamp(integralYaw, integralYawMin, integralYawMax);
    float derivativeYaw = (yawError - prevYawError) / dt;

    float rawYaw = kp_yaw * yawError + ki_yaw * integralYaw + kd_yaw * derivativeYaw;

    output.yaw = std::clamp(rawYaw, -1.0f, 1.0f);
    prevYawError = yawError;



    // --- Speed PID ---
    const float integralSpeedMin = -1.0f;
    const float integralSpeedMax = 1.0f;

    float speedError = desiredSpeed - currentSpeed;
    integralSpeed += speedError * dt;
    integralSpeed = std::clamp(integralSpeed, integralSpeedMin, integralSpeedMax);

    float derivativeSpeed = (speedError - prevSpeedError) / dt;
    motorSpeed = kp_speed * speedError + ki_speed * integralSpeed + kd_speed * derivativeSpeed;

    output.throttle = std::clamp(motorSpeed, -1.0f, 1.0f);
    prevSpeedError = speedError;

    return output;

}


void FlightController::initDefaultPIDs() {
    // Hardcode your tuning values here for now
    kp_pitch = 5.0f; ki_pitch = 1.0f; kd_pitch = 1.0f;
    kp_roll  = 5.0f; ki_roll  = 1.0f; kd_roll  = 1.0f;
    kp_yaw = 1.0f; ki_yaw = 0.0f; kd_yaw = 0.0f;

}


float FlightController::getPitchOutput() const {
    // Returns the current pitch control output (degrees)
    return pitchOutput;
}

float FlightController::getRollOutput() const {
    // Returns the current roll control output (degrees)
    return rollOutput;
}

float FlightController::getYawOutput() const {
    // Returns the current yaw control output (degrees)
    return yawOutput;
}


FlightController::~FlightController() {
    // Clean shutdown of the flight controller
    
}
