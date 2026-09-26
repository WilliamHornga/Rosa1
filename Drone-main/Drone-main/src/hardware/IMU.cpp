#include "../../include/IMU.h"
#include <math.h>

IMU::IMU() {
    // Default constructor logic (if needed)
    // You can leave this empty if no initialization is required here
#ifdef SIMULATION
    // Initialize simulated registers
    simulatedRegisters.clear();
    simulatedGyroX = simulatedGyroY = simulatedGyroZ = 0;
    simulatedAccelX = simulatedAccelY = 0;
    simulatedAccelZ = 16384; // 1g in +Z direction (sitting still)
#endif
}

void IMU::begin() {
    std::cout << "[IMU] Initialized" << std::endl;
    pitch = roll = yaw = 0.0f;
    gyroData = {0, 0, 0};
    accelData = {0, 0, 0};
    altitude = 0.0f;

    configure();
}

void IMU::update(const std::array<uint8_t, 6>& gyroRaw, const std::array<uint8_t, 6>& accelRaw, const float dt) {
    // UNIT FLOW:
    // 1. Raw values (16-bit integers from MPU6050 registers)
    // 2. Convert to physical units: deg/s for gyro, g for accel
    // 3. Convert deg/s to rad/s for internal processing
    // 4. Integrate rad/s over time to get angles in radians
    
    // Decode gyro raw values to 16-bit integers
    int16_t gx = static_cast<int16_t>((gyroRaw[0] << 8) | gyroRaw[1]);
    int16_t gy = static_cast<int16_t>((gyroRaw[2] << 8) | gyroRaw[3]);
    int16_t gz = static_cast<int16_t>((gyroRaw[4] << 8) | gyroRaw[5]);
    
    // Scale factor to convert from raw to rad/s:
    // Step 1: 1/131.0 (deg/s per LSB in ±250°/s mode)
    // Step 2: PI/180.0 (rad per deg)
    // Combined: PI/(180.0f * 131.0f) = rad/s per LSB
    const float gyroScaleRad = PI / (180.0f * 131.0f);
    
    // Store angular velocity in radians per second
    gyroData[0] = gx * gyroScaleRad;  // rad/s
    gyroData[1] = gy * gyroScaleRad;  // rad/s
    gyroData[2] = gz * gyroScaleRad;  // rad/s

    // Decode accelerometer raw values
    int16_t ax = static_cast<int16_t>((accelRaw[0] << 8) | accelRaw[1]);
    int16_t ay = static_cast<int16_t>((accelRaw[2] << 8) | accelRaw[3]);
    int16_t az = static_cast<int16_t>((accelRaw[4] << 8) | accelRaw[5]);
    
    // Scale factor to convert from raw to m/s²:
    // Step 1: 1/16384.0 (g per LSB in ±2g mode)
    // Step 2: 9.81 (m/s² per g)
    // Combined: 9.81/16384.0 = m/s² per LSB
    constexpr float accelScale = 9.81f / 16384.0f; // Convert to m/s²
    
    // Store linear acceleration in m/s²
    accelData[0] = ax * accelScale;  // m/s²
    accelData[1] = ay * accelScale;  // m/s²
    accelData[2] = az * accelScale;  // m/s²
    
    // Calculate pitch and roll from accelerometer (in radians)
    // Note: These formulas assume the accelerometer is measuring gravity when stationary
    float accelRoll = atan2f(accelData[1], accelData[2]); 
    float accelPitch = atan2f(-accelData[0], sqrtf(accelData[1] * accelData[1] + accelData[2] * accelData[2]));
    
    // Complementary filter for pitch and roll
    // Alpha determines how much we trust the gyro vs. accelerometer
    // Higher alpha = more trust in gyro (good for short term)
    // Lower alpha = more trust in accelerometer (good for long term stability)
    
    // Make all axes respond at the same rate by using the same alpha value
    const float rollAlpha = 0.80f;     // Less gyro dominance for better response time
    const float pitchAlpha = 0.80f;    // Same as roll for consistent behavior
    const float yawAlpha = 0.98f;      // Yaw needs more gyro trust due to no accelerometer reference
    
    // Gyro integration: rad/s * s = rad
    // Accelerometer angles already in rad
    // Final result: radians
    roll = rollAlpha * (roll + gyroData[0] * dt) + (1.0f - rollAlpha) * accelRoll;    // rad
    pitch = pitchAlpha * (pitch + gyroData[1] * dt) + (1.0f - pitchAlpha) * accelPitch; // rad
    
    // For yaw, we can only use the gyro (no good accelerometer reference for yaw)
    // Gyro integration: rad/s * s = rad
    yaw += gyroData[2] * dt;  // rad
    
    // Normalize yaw to range [0, 2π] radians
    while (yaw < 0) yaw += 2 * PI;
    while (yaw >= 2 * PI) yaw -= 2 * PI;
    
    // Debug output - all angles in radians
    std::cout << "IMU Current State (rad): Roll=" << roll 
              << ", Pitch=" << pitch 
              << ", Yaw=" << yaw 
              << ", Roll rate=" << gyroData[0]
              << ", Pitch rate=" << gyroData[1]
              << ", Yaw rate=" << gyroData[2] << std::endl;
}


// Hardware communication implementations
uint8_t IMU::readRegister(uint8_t reg) {
#ifdef SIMULATION
    // In simulation, return simulated register values
    return simulateRegisterValue(reg);
#else
    // On hardware, use I2C/SPI to read
    uint8_t value;
    // For STM32 using HAL:
    // HAL_I2C_Mem_Read(&hi2c1, IMU_ADDR<<1, reg, 1, &value, 1, HAL_MAX_DELAY);
    return value;
#endif
}

void IMU::writeRegister(uint8_t reg, uint8_t value) {
#ifdef SIMULATION
    // In simulation, store the value
    simulatedRegisters[reg] = value;
#else
    // On hardware, use I2C/SPI to write
    // For STM32 using HAL:
    // HAL_I2C_Mem_Write(&hi2c1, IMU_ADDR<<1, reg, 1, &value, 1, HAL_MAX_DELAY);
#endif
}

void IMU::readRegisters(uint8_t reg, uint8_t* buffer, uint8_t length) {
#ifdef SIMULATION
    // In simulation, fill buffer with simulated values
    for (uint8_t i = 0; i < length; i++) {
        buffer[i] = simulateRegisterValue(reg + i);
    }
#else
    // On hardware, use I2C/SPI to read multiple registers
    // For STM32 using HAL:
    // HAL_I2C_Mem_Read(&hi2c1, IMU_ADDR<<1, reg, 1, buffer, length, HAL_MAX_DELAY);
#endif
}


bool IMU::configure() {
    // Write to configuration registers
    
    // Set gyro range (±250°/s)
    writeRegister(GYRO_CONFIG_REG, 0x00);
    
    // Set accel range (±2g)
    writeRegister(ACCEL_CONFIG_REG, 0x00);
    
    // Set sample rate divider
    writeRegister(SMPLRT_DIV_REG, 0x07); // 1kHz / (1 + 7) = 125Hz
    
    // Enable interrupts if needed
    // writeRegister(INT_ENABLE_REG, 0x01);
    
    return true;
}

bool IMU::updateFromHardware(float dt) {
    uint8_t gyroData[6];
    uint8_t accelData[6];
    
    // Read gyroscope data
    readRegisters(GYRO_XOUT_H_REG, gyroData, 6);
    
    // Read accelerometer data
    readRegisters(ACCEL_XOUT_H_REG, accelData, 6);
    
    // Use the existing update method with the data we just read
    update(std::array<uint8_t, 6>{gyroData[0], gyroData[1], gyroData[2], 
                                 gyroData[3], gyroData[4], gyroData[5]}, 
           std::array<uint8_t, 6>{accelData[0], accelData[1], accelData[2], 
                                 accelData[3], accelData[4], accelData[5]}, 
           dt);
           
    return true;
}


#ifdef SIMULATION

// Function to simulate register values based on the physical state
uint8_t IMU::simulateRegisterValue(uint8_t reg) {
    // This would be expanded based on the specific IMU you're using
    // For example, with MPU6050:
    
    switch (reg) {
        // Gyroscope data registers
        case GYRO_XOUT_H_REG: return (simulatedGyroX >> 8) & 0xFF;
        case GYRO_XOUT_L_REG: return simulatedGyroX & 0xFF;
        case GYRO_YOUT_H_REG: return (simulatedGyroY >> 8) & 0xFF;
        case GYRO_YOUT_L_REG: return simulatedGyroY & 0xFF;
        case GYRO_ZOUT_H_REG: return (simulatedGyroZ >> 8) & 0xFF;
        case GYRO_ZOUT_L_REG: return simulatedGyroZ & 0xFF;
        
        // Accelerometer data registers
        case ACCEL_XOUT_H_REG: return (simulatedAccelX >> 8) & 0xFF;
        case ACCEL_XOUT_L_REG: return simulatedAccelX & 0xFF;
        case ACCEL_YOUT_H_REG: return (simulatedAccelY >> 8) & 0xFF;
        case ACCEL_YOUT_L_REG: return simulatedAccelY & 0xFF;
        case ACCEL_ZOUT_H_REG: return (simulatedAccelZ >> 8) & 0xFF;
        case ACCEL_ZOUT_L_REG: return simulatedAccelZ & 0xFF;
        
        // WHO_AM_I register
        case WHO_AM_I_REG: return IMU_ID;
        
        // Configuration registers - return what was previously written
        default:
            if (simulatedRegisters.find(reg) != simulatedRegisters.end()) {
                return simulatedRegisters[reg];
            }
            return 0;
    }
}

// Function to update the simulated sensor values
// This simulates what a real IMU sensor would measure on a real aircraft
// with the given physical state
//
// Parameters:
// - rollRate, pitchRate, yawRate: Angular velocities in radians/second
// - accelX, accelY, accelZ: Accelerations in g-forces (1.0 = 9.81 m/s²)
//
// These values are converted to raw sensor readings (16-bit integers)
// that mimic what a real MPU6050 would output
void IMU::updateSimulatedSensorValues(float rollRate, float pitchRate, float yawRate, 
                                     float accelX, float accelY, float accelZ) {
    // UNIT FLOW:
    // 1. Input: Angular velocities in rad/s, accelerations in g
    // 2. Convert angular velocities from rad/s to deg/s
    // 3. Scale to raw sensor values:
    //    - Gyro: 131.0 LSB/(deg/s) for ±250°/s range
    //    - Accel: 16384 LSB/g for ±2g range
    
    // Angular rates in rad/s are converted to raw sensor values
    // Step 1: Convert rad/s to deg/s with RAD_TO_DEG
    // Step 2: Convert deg/s to raw values with 131.0 LSB/(deg/s)
    const float RAD_TO_DEG = 57.2957795f;
    simulatedGyroX = static_cast<int16_t>(rollRate * RAD_TO_DEG * 131.0f);  // LSB
    simulatedGyroY = static_cast<int16_t>(pitchRate * RAD_TO_DEG * 131.0f); // LSB
    simulatedGyroZ = static_cast<int16_t>(yawRate * RAD_TO_DEG * 131.0f);   // LSB
    
    // Accelerations in g are converted directly to raw sensor values
    // Scale factor: 16384 LSB/g for ±2g range
    simulatedAccelX = static_cast<int16_t>(accelX * 16384.0f); // LSB
    simulatedAccelY = static_cast<int16_t>(accelY * 16384.0f); // LSB
    simulatedAccelZ = static_cast<int16_t>(accelZ * 16384.0f); // LSB
    
    std::cout << "Simulated IMU Raw Values - Gyro: [" << simulatedGyroX << ", " 
              << simulatedGyroY << ", " << simulatedGyroZ 
              << "], Accel: [" << simulatedAccelX << ", " 
              << simulatedAccelY << ", " << simulatedAccelZ << "]" << std::endl;
}

// The updateDirectState method has been removed since we want the IMU
// to calculate its own state based on sensor data, just like in real hardware
#endif


IMU::~IMU() {
    // Destructor logic (if needed)
    std::cout << "[IMU] Destroyed" << std::endl;
}

