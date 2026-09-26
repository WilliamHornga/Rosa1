#pragma once

#include "IMU.h"
#include "GPS.h"
#include "ESC.h"
#include "Receiver.h"
//#include "Servo.h"
#include "FlightController.h"
#include <chrono>
#include <cstdint> 

class Plane {
public:
    Plane();
    void begin(); // Initialize all hardware
    void update(float dt); // Update the plane state, called in the main loop
    // Access sensor data
    float getPitch() const { return currentPitch; };
    float getRoll() const { return currentRoll; };
    float getYaw() const { return currentYaw; };
    float getSpeed() const { return currentSpeed; };

    void stabilize(float dt); // Placeholder for control logic

    void printSimulationData();

    // get desired states
    float getDesiredPitch() const { return desiredPitch; }
    float getDesiredRoll() const { return desiredRoll; }
    float getDesiredYaw() const { return desiredYaw; }
    float getDesiredSpeed() const { return desiredSpeed; }
    
    // Get actuator values (for visualization)
    float getAileronL() const { return aileronL.getPosition(); }
    float getAileronR() const { return aileronR.getPosition(); }
    float getTailL() const { return vTailL.getPosition(); }
    float getTailR() const { return vTailR.getPosition(); }
    float getMotorOutput() const { return esc.getSpeed(); }
    
    // Set receiver channel values: leftX, leftY, rightX, rightY, and optional buttons (as bitmask)
    void setReceiverChannels(const uint16_t* channels, size_t numChannels);

    //IMU& getIMU() { return imu; }
    //GPS& getGPS() { return gps; }
    //ESC& getESC() { return esc; }
    //Receiver& getReceiver() { return receiver; }


    ~Plane();

private:
    Servo aileronL;
    Servo aileronR;
    Servo vTailL;
    Servo vTailR;
    IMU imu;
    GPS gps;
    ESC esc;
    Receiver receiver;

    FlightController planeController;


    float currentPitch, currentRoll, currentYaw, currentSpeed;
    float desiredPitch, desiredRoll, desiredYaw, desiredSpeed;
    // maximum and minimum values for desired states
    const float maxDesiredPitch = 0.785398f; // 45 degrees in radians
    const float minDesiredPitch = -0.785398f; // -45 degrees in radians
    const float maxDesiredRoll = 0.785398f; // 45 degrees in radians
    const float minDesiredRoll = -0.785398f; // -45 degrees in radians
    const float maxDesiredYaw = 0.1;
    const float minDesiredYaw = -0.1; 
    const float maxDesiredSpeed = 20.0f; // m/s
    const float minDesiredSpeed = 0.0f; // m/s

};
