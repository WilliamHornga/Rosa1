#include "../include/Plane.h"
#include "../include/IMU.h"
#include "../include/GPS.h"
#include "../include/ESC.h"
#include "FlightController.h"
#include <chrono>
#include <algorithm>

Plane::Plane(){
    currentPitch = 0.0f;
    currentRoll  = 0.0f;
    currentYaw   = 0.0f;
    currentSpeed = 0.0f;
    desiredPitch = 0.0f;
    desiredRoll  = 0.0f;
    desiredYaw   = 0.0f;
    desiredSpeed = 0.0f;

    
    // Init other members if needed
    std::cout << "[Plane] init" << std::endl;
}

void Plane::begin() {
    std::cout << "[Plane] Initializing hardware..." << std::endl;

    // initialize sensors
    imu.begin();
    gps.begin();
    esc.begin();
    receiver.begin();

    // Initialize servos
    aileronR.begin();
    aileronL.begin();
    vTailR.begin();
    vTailL.begin();

    planeController.begin();
    planeController.setActuators(&aileronL, &aileronR, &vTailL, &vTailR, &esc);
    updateDesiredStates(0.0f, 0.0f, 0.0f, 0.0f); // Set initial desired states
    std::cout << "[Plane] Initialization complete." << desiredPitch << std::endl;

};

void Plane::updateSensors(const std::array<uint8_t, 6>& gyroData, const std::array<uint8_t, 6>& accelData, const float dt) {

    // Takes accelerometer and gyro data as input from the simulation
    imu.update(accelData, gyroData, dt);
    gps.updatePosition();
    currentPitch = imu.getPitch();
    currentRoll  = imu.getRoll();
    //std::cout << "update sensor Current Roll: " << currentRoll << std::endl;
    currentYaw   = imu.getYaw();    
}

// New method that replaces updateSensors
void Plane::update(float dt) {
    // Read from IMU hardware registers directly
    imu.updateFromHardware(dt);
    
    // Update current state variables from IMU
    currentPitch = imu.getPitch();
    currentRoll = imu.getRoll();
    currentYaw = imu.getYaw();
    
    // Continue with stabilization
    stabilize(dt);
}

void Plane::stabilize(float dt) {
    // Call this function to make the flight controller adjust the flaps


    planeController.update(
        currentPitch, currentRoll, currentYaw, currentSpeed,
        desiredPitch, desiredRoll, desiredYaw, desiredSpeed,
        dt
    );

}

void Plane::updateDesiredStates(float newDesiredPitch, float newDesiredRoll, float newDesiredYaw, float newDesiredSpeed) {
    // Create variables pitch, roll, yaw input inside the plane class that is taken from the receiver method created called get____input()
    // When wanting to simulate with a controller i have to create another receiver class and init that in the plane class instead
    
    desiredPitch = newDesiredPitch;
    desiredRoll = newDesiredRoll;
    desiredYaw = newDesiredYaw;
    desiredSpeed = newDesiredSpeed;
}


void Plane::printCurrentStates() const {
    std::cout << "Current Roll: " << currentRoll
              << ", Current Pitch: " << currentPitch
              << ", Current Yaw: " << currentYaw
              << ", Current Speed: " << currentSpeed << std::endl;
}

void Plane::printDesiredStates() const {
    std::cout << "Desired Roll: " << desiredRoll
              << ", Desired Pitch: " << desiredPitch
              << ", Desired Yaw: " << desiredYaw
              << ", Desired Speed: " << desiredSpeed << std::endl;
}


// getactuators
std::array<float, 5> Plane::getActuators() const {
    return planeController.getActuators();
}


void Plane::setReceiverChannels(const uint16_t* channels, size_t numChannels) {
    // Set the receiver channels for the plane
    if (numChannels < 4) {
        std::cerr << "[Plane] Not enough channels provided!" << std::endl;
        return;
    }
    // Assuming channels are in the order: leftX, leftY, rightX, rightY
    receiver.setChannel(0, channels[0]); // leftX
    receiver.setChannel(1, channels[1]); // leftY
    receiver.setChannel(2, channels[2]); // rightX
    receiver.setChannel(3, channels[3]); // rightY

    // Optional: handle buttons if provided
    if (numChannels > 4) {
        receiver.setButtons(channels + 4, numChannels - 4);
    }
}

void Plane::controllerToDesiredStates() {
    if (receiver.getNumChannels() < 4) {
        std::cerr << "[Plane] Not enough channels provided!" << std::endl;
        return;
    }
    // clamping values with max and min desired states
    float desRoll = receiver.getChannelValue(0) * maxDesiredRoll;
    float desPitch  = receiver.getChannelValue(1) * maxDesiredPitch;
    float desSpeed = receiver.getChannelValue(2) * maxDesiredSpeed;
    float desYaw   = receiver.getChannelValue(3) * maxDesiredYaw;


    // print desired states for debugging
    std::cout << "channel to Desired Pitch: " << desPitch
              << ", Desired Roll: " << desRoll
              << ", Desired Yaw: " << desYaw
              << ", Desired Speed: " << desSpeed << std::endl;  

    // Clamp desired states
    desPitch = std::clamp(desPitch, minDesiredPitch, maxDesiredPitch);
    desRoll  = std::clamp(desRoll, minDesiredRoll, maxDesiredRoll);
    desYaw   = std::clamp(desYaw, minDesiredYaw, maxDesiredYaw);
    desSpeed = std::clamp(desSpeed, minDesiredSpeed, maxDesiredSpeed);

    // Map channels to desired states
    updateDesiredStates(desPitch, desRoll, desYaw, desSpeed);
}

Plane::~Plane() {
    // Deconstruct all hardware components
    imu.~IMU();
    gps.~GPS();
    esc.~ESC();
    receiver.~Receiver();
    aileronR.~Servo();
    aileronL.~Servo();
    vTailR.~Servo();
    vTailL.~Servo();
    planeController.~FlightController();
    std::cout << "[Plane] Destroyed" << std::endl;

}