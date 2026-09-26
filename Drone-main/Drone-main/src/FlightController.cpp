#include "../include/FlightController.h"
#include "../external/json/single_include/nlohmann/json.hpp"
#include <fstream>
#include <filesystem>
#include <iostream>

using json = nlohmann::json;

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
    loadPIDConfig("src/pid_config.json");
    std::cout << "[FlightController] Initialized with PID configuration" << std::endl;
}


void FlightController::update(float currentPitch, float currentRoll, float currentYaw, float currentSpeed, 
                            float desiredPitch, float desiredRoll, float desiredYaw, float desiredSpeed, float dt) {
   // --- Pitch PID ---
    float pitchError = desiredPitch - currentPitch;
    // print desiredPitch, currentPitch, and pitchError for debugging
    std::cout << "Desired Pitch: " << desiredPitch << ", Current Pitch: " << currentPitch
              << ", Pitch Error: " << pitchError << std::endl;
    //pitchError = 0.0f;
    // Clamp the integral value for pitch to prevent windup
    const float integralPitchMin = -50.0f;
    const float integralPitchMax = 50.0f;
    
    integralPitch += pitchError * dt;
    integralPitch = std::clamp(integralPitch, integralPitchMin, integralPitchMax);
    float derivativePitch = (pitchError - prevPitchError) / dt;

    pitchOutput = kp_pitch * pitchError + ki_pitch * integralPitch + kd_pitch * derivativePitch;
    // print every value in pitchOutput for debugging
    std::cout << "Pitch Output: " << pitchOutput << ", Error: " << pitchError
              << ", Integral: " << integralPitch << ", Derivative: " << derivativePitch << std::endl;


    prevPitchError = pitchError;

    // --- Roll PID ---
    float rollError = desiredRoll - currentRoll;
    const float integralRollMin = -50.0f;
    const float integralRollMax = 50.0f;
    
    integralRoll += rollError * dt;
    integralRoll = std::clamp(integralRoll, integralRollMin, integralRollMax);
    float derivativeRoll = (rollError - prevRollError) / dt;

    rollOutput = kp_roll * rollError + ki_roll * integralRoll + kd_roll * derivativeRoll;

    prevRollError = rollError;

    // --- Yaw PID ---
    float yawError = desiredYaw - currentYaw;
    if (yawError > 180.0f || yawError < -180.0f) {
        // Handle angle wrapping for circular values (e.g., yaw)
        while (yawError > 180.0f) yawError -= 360.0f;
        while (yawError < -180.0f) yawError += 360.0f;
    }

    const float integralYawMin = -50.0f;
    const float integralYawMax = 50.0f;
    
    integralYaw += yawError * dt;
    integralYaw = std::clamp(integralYaw, integralYawMin, integralYawMax);
    float derivativeYaw = (yawError - prevYawError) / dt;

    yawOutput = kp_yaw * yawError + ki_yaw * integralYaw + kd_yaw * derivativeYaw;
    prevYawError = yawError;

    // --- Speed PID ---
    float speedError = desiredSpeed - currentSpeed;
    integralSpeed += speedError * dt;
    float derivativeSpeed = (speedError - prevSpeedError) / dt;
    motorSpeed = kp_speed * speedError + ki_speed * integralSpeed + kd_speed * derivativeSpeed;
    prevSpeedError = speedError;

    // Ailerons are used for roll control
    aileronL = rollOutput;
    aileronR = -rollOutput;

    // Update V-Tail rudders
    // print pitchOutput and yawOutput for debugging
    std::cout << "Pitch Output: " << pitchOutput << ", Yaw Output: " << yawOutput << std::endl;


    vTailL = pitchOutput - yawOutput;
    vTailR = -pitchOutput - yawOutput;


    // Limit the aileron and V-Tail angles to prevent excessive deflection
    if (aileronL > 30.0f) aileronL = 30.0f; // Limit to 30 degrees
    if (aileronL < -30.0f) aileronL = -30.0f; // Limit to -30 degrees
    if (aileronR > 30.0f) aileronR = 30.0f; // Limit to 30 degrees
    if (aileronR < -30.0f) aileronR = -30.0f; // Limit to -30 degrees
    if (vTailL > 30.0f) vTailL = 30.0f; // Limit to 30 degrees
    if (vTailL < -30.0f) vTailL = -30.0f; // Limit to -30 degrees
    if (vTailR > 30.0f) vTailR = 30.0f; // Limit to 30 degrees
    if (vTailR < -30.0f) vTailR = -30.0f; // Limit to -30 degrees

    // Set the angles of the servos
    leftAileron->setAngle(aileronL);
    rightAileron->setAngle(aileronR);

    // Update V-Tail rudders
    vTailLeft->setAngle(vTailL);
    vTailRight->setAngle(vTailR);

}


void FlightController::loadPIDConfig(const std::string& filename) {
  
    /*
     * Loads PID controller gains from a JSON configuration file
     * 
     * Each controller has three gains:
     * - kp: Proportional gain (immediate response to error)
     * - ki: Integral gain (eliminates steady-state error)
     * - kd: Derivative gain (provides damping to prevent overshoot)
     */
    
    // Read the JSON file
    std::ifstream file(filename);
    if (!file.is_open()) {
        std::cerr << "[FlightController] ERROR: Could not open PID config file: " << filename << std::endl;
        
        // Set default PID values in case file can't be loaded
        kp_pitch = 0.8f; ki_pitch = 0.01f; kd_pitch = 0.7f;
        kp_roll = 0.7f;  ki_roll = 0.01f;  kd_roll = 0.6f;
        kp_yaw = 0.6f;   ki_yaw = 0.01f;   kd_yaw = 0.5f;
        kp_speed = 0.5f; ki_speed = 0.1f;  kd_speed = 0.2f;
        
        std::cout << "[FlightController] Using default PID values" << std::endl;
        return;
    }

    try {
        // Parse the JSON
        json config;
        file >> config;

        // Load PID parameters for each axis
        // PITCH controller gains
        kp_pitch = config["pid"]["pitch"]["kp"];
        ki_pitch = config["pid"]["pitch"]["ki"];
        kd_pitch = config["pid"]["pitch"]["kd"];

        // ROLL controller gains
        kp_roll = config["pid"]["roll"]["kp"];
        ki_roll = config["pid"]["roll"]["ki"];
        kd_roll = config["pid"]["roll"]["kd"];

        // YAW controller gains
        kp_yaw = config["pid"]["yaw"]["kp"];
        ki_yaw = config["pid"]["yaw"]["ki"];
        kd_yaw = config["pid"]["yaw"]["kd"];

        // SPEED controller gains
        kp_speed = config["pid"]["speed"]["kp"];
        ki_speed = config["pid"]["speed"]["ki"];
        kd_speed = config["pid"]["speed"]["kd"];

        // Print the loaded values for verification
        std::cout << "[FlightController] PID configuration loaded from: " << filename << std::endl;
        std::cout << "  Pitch: kp=" << kp_pitch << ", ki=" << ki_pitch << ", kd=" << kd_pitch << std::endl;
        std::cout << "  Roll:  kp=" << kp_roll << ", ki=" << ki_roll << ", kd=" << kd_roll << std::endl;
        std::cout << "  Yaw:   kp=" << kp_yaw << ", ki=" << ki_yaw << ", kd=" << kd_yaw << std::endl;
        std::cout << "  Speed: kp=" << kp_speed << ", ki=" << ki_speed << ", kd=" << kd_speed << std::endl;
    }
    catch (const std::exception& e) {
        std::cerr << "[FlightController] ERROR parsing PID config: " << e.what() << std::endl;
        
        // Set default values on error
        kp_pitch = 0.8f; ki_pitch = 0.01f; kd_pitch = 0.7f;
        kp_roll = 0.7f;  ki_roll = 0.01f;  kd_roll = 0.6f;
        kp_yaw = 0.6f;   ki_yaw = 0.01f;   kd_yaw = 0.5f;
        kp_speed = 0.5f; ki_speed = 0.1f;  kd_speed = 0.2f;
        
        std::cout << "[FlightController] Using default PID values due to error" << std::endl;
    }
}

void FlightController::setActuators(Servo* left, Servo* right, Servo* v1, Servo* v2, ESC* m) {
    /*
     * Connects the flight controller to the physical actuators
     * 
     * This must be called before update() to ensure control outputs
     * can be sent to the actual servos and motor
     */
    leftAileron = left;
    rightAileron = right;
    vTailLeft = v1;
    vTailRight = v2;
    motor = m;
    
    // Safety check - initialize servos to neutral position
    if (leftAileron) leftAileron->setAngle(0.0f);
    if (rightAileron) rightAileron->setAngle(0.0f);
    if (vTailLeft) vTailLeft->setAngle(0.0f);
    if (vTailRight) vTailRight->setAngle(0.0f);
    if (motor) motor->setThrottle(0.0f);
    
    std::cout << "[FlightController] Actuators connected and initialized to neutral" << std::endl;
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

std::array<float, 5> FlightController::getActuators() const {
    // Returns all current actuator positions in a single array
    // Format: {left aileron, right aileron, left v-tail, right v-tail, motor speed}
    return {aileronL, aileronR, vTailL, vTailR, motorSpeed};
}

FlightController::~FlightController() {
    // Clean shutdown of the flight controller
    
    // Safety: set all actuators to neutral/off position
    if (leftAileron) leftAileron->setAngle(0.0f);
    if (rightAileron) rightAileron->setAngle(0.0f);
    if (vTailLeft) vTailLeft->setAngle(0.0f);
    if (vTailRight) vTailRight->setAngle(0.0f);
    if (motor) motor->setThrottle(0.0f);
    
    std::cout << "[FlightController] Shutdown complete - all actuators set to neutral" << std::endl;
}
