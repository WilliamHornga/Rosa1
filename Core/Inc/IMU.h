#pragma once
#include "main.h"
#include <cmath>

// Define M_PI if missing
#ifndef M_PI
#define M_PI 3.14159265359f
#endif

// --- SENSOR I2C ADDRESSES ---
#define MPU6050_ADDR 0xD0  // (0x68 << 1)
#define BMP280_ADDR  0xEC  // (0x76 << 1) - Common for Baro
#define MAG_ADDR     0x1E  // (0x0D << 1) - Common for QMC/HMC Compass

// --- MPU6050 REGISTERS ---
#define REG_WHO_AM_I   0x75
#define REG_PWR_MGMT_1 0x6B
#define REG_ACCEL_XOUT_H 0x3B

struct SensorData {
    // --- MPU6050 ---
    float ax, ay, az;    // Accelerometer (m/s^2)
    float gx, gy, gz;    // Gyroscope (rad/s)

    // --- COMPASS (Future) ---
    float mx, my, mz;    // Magnetometer (uT)

    // --- BAROMETER ---
    float pressure;      // Pa
    float temperature;   // Celsius
    float altitude;      // Meters

    // --- FUSION RESULTS (The important part!) ---
    float roll;          // Radians
    float pitch;         // Radians
    float yaw;           // Radians
};

class IMU {
private:
    I2C_HandleTypeDef* hi2c;
    uint32_t lastUpdate; // For dt calculation
    
    const float accelScale = 9.81f / 16384.0f;
    const float alpha = 0.80f;
    // Helper to read MPU6050
    void readMPU6050(float dt);
    
    // Bias drift values
    float gyroBiasX = 0.0f;
	float gyroBiasY = 0.0f;
	float gyroBiasZ = 0.0f;
	const float gyroScaleRad = M_PI / (180.0f * 131.0f);
    // Helper to read Barometer (Placeholder for now)
    void readBarometer();



public:
    SensorData data; // Public access to all sensor values

    IMU(I2C_HandleTypeDef* i2cHandle);
    void calibrate();
    uint8_t begin();  // Inits ALL sensors
    void update(float dt);   // Reads ALL sensors and runs fusion filter

};
