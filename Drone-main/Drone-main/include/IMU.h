#ifndef IMU_H
#define IMU_H
#pragma once
#include <iostream>
#include <array>
#include <cmath>
#include "Vector3.h"
#include <cstdint> 

#include <unordered_map>

// IMU Register Definitions (for MPU6050)
#define GYRO_XOUT_H_REG  0x43
#define GYRO_XOUT_L_REG  0x44
#define GYRO_YOUT_H_REG  0x45
#define GYRO_YOUT_L_REG  0x46
#define GYRO_ZOUT_H_REG  0x47
#define GYRO_ZOUT_L_REG  0x48

#define ACCEL_XOUT_H_REG 0x3B
#define ACCEL_XOUT_L_REG 0x3C
#define ACCEL_YOUT_H_REG 0x3D
#define ACCEL_YOUT_L_REG 0x3E
#define ACCEL_ZOUT_H_REG 0x3F
#define ACCEL_ZOUT_L_REG 0x40

#define SMPLRT_DIV_REG   0x19
#define CONFIG_REG       0x1A
#define GYRO_CONFIG_REG  0x1B
#define ACCEL_CONFIG_REG 0x1C
#define INT_ENABLE_REG   0x38
#define WHO_AM_I_REG     0x75

#define IMU_ADDR         0x68  // MPU6050 I2C address
#define IMU_ID           0x68  // WHO_AM_I value for MPU6050

// Define if we're in simulation mode
#define SIMULATION



class IMU {
public:
    IMU();
    void begin();                   // Initialize IMU hardware (I2C/SPI)
    void update(const std::array<uint8_t, 6>& gyroRaw, const std::array<uint8_t, 6>& accelRaw, const float dt); // Updates states and accelerations 

    // Hardware communication methods
    uint8_t readRegister(uint8_t reg);
    void writeRegister(uint8_t reg, uint8_t value);
    void readRegisters(uint8_t reg, uint8_t* buffer, uint8_t length);
    
    // Hardware-specific configuration
    bool configure();
    
    // New method to update from hardware directly
    bool updateFromHardware(float dt);

    // Return state values in radians
    float getPitch() const { return pitch; }
    float getRoll()  const { return roll; }
    float getYaw()   const { return yaw; }

    float getAccelX() const { return accelData[0]; }
    float getAccelY() const { return accelData[1]; }
    float getAccelZ() const { return accelData[2]; }

    float getAltitude() const { return altitude; }
    
    #ifdef SIMULATION
    // Method to update simulated sensor values - public so simulation can use it
    // These values should represent the raw physical measurements an IMU would see
    // rollRate, pitchRate, yawRate are in radians/second
    // accelX, accelY, accelZ are in g-forces (where 1.0 = 1g = 9.81 m/s²)
    void updateSimulatedSensorValues(float rollRate, float pitchRate, float yawRate, 
                                     float accelX, float accelY, float accelZ);
    #endif

    // destructor
    ~IMU();

private:
    float pitch = 0.0f, roll = 0.0f, yaw = 0.0f;
    std::array<float, 3> gyroData {};   // angular velocity
    std::array<float, 3> accelData {};  // linear acceleration
    float altitude = 0.0f;                     // Yaw angle (in degrees)
    //const float dt = 0.01f;                    // Time step (in seconds), adjust as per your loop rate
    const float alpha = 0.98f;                 // Complementary filter constant (tune if needed)
    const float PI = 3.14159265f;

    #ifdef SIMULATION
    // Simulation-specific members
    std::unordered_map<uint8_t, uint8_t> simulatedRegisters;
    int16_t simulatedGyroX, simulatedGyroY, simulatedGyroZ;
    int16_t simulatedAccelX, simulatedAccelY, simulatedAccelZ;
    
    uint8_t simulateRegisterValue(uint8_t reg);
    #endif
};

#endif