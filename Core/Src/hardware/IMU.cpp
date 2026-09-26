#include "IMU.h"

IMU::IMU(I2C_HandleTypeDef* i2cHandle) {
    this->hi2c = i2cHandle;

    // Zero out data
    this->data.roll = 0.0f;
    this->data.pitch = 0.0f;
    this->data.yaw = 0.0f;
    this->data.altitude = 0.0f;
}

uint8_t IMU::begin() {
    uint8_t check;
    uint8_t val = 0;
    uint8_t successCount = 0;

    // --- 1. INIT MPU6050 ---
        HAL_I2C_Mem_Read(this->hi2c, MPU6050_ADDR, REG_WHO_AM_I, 1, &check, 1, 100);

        if (check == 0x68) {
            // --- 2. WAKE UP ---
            // Write 0 to PWR_MGMT_1 to wake the sensor and use internal 8MHz oscillator
            val = 0x00;
            HAL_I2C_Mem_Write(this->hi2c, MPU6050_ADDR, REG_PWR_MGMT_1, 1, &val, 1, 100);

            // --- 3. SET SAMPLE RATE (CRITICAL) ---
            // Set SMPRT_DIV to 7. Formula: Sample Rate = 1kHz / (1 + 7) = 125Hz.
            // This ensures the sensor doesn't update its internal registers faster than your I2C reads.
            val = 0x07;
            HAL_I2C_Mem_Write(this->hi2c, MPU6050_ADDR, 0x19, 1, &val, 1, 100);

            // --- 4. CONFIGURE LOW PASS FILTER (DLPF) ---
            // Set CONFIG register to 3 (42Hz filter).
            // This removes high-frequency motor vibration and electrical noise before the data hits the I2C buffer.
            val = 0x03;
            HAL_I2C_Mem_Write(this->hi2c, MPU6050_ADDR, 0x1A, 1, &val, 1, 100);

            // --- 5. SET GYRO RANGE ---
            // Set FS_SEL to 0 (±250 deg/s) so your gyroScaleRad is accurate.
            val = 0x00;
            HAL_I2C_Mem_Write(this->hi2c, MPU6050_ADDR, 0x1B, 1, &val, 1, 100);

            successCount++;
        }

    // --- 2. INIT BAROMETER (Example for BMP280) ---
    // Check ID for BMP280 (usually register 0xD0 is 0x58)
    // HAL_I2C_Mem_Read(this->hi2c, BMP280_ADDR, 0xD0, 1, &check, 1, 100);
    // if(check == 0x58) {
    //     // Configure BMP280 here...
    //     successCount++;
    // }

    // --- 3. INIT COMPASS (Future) ---

    // Start timer
    this->lastUpdate = HAL_GetTick();

    calibrate();

    return successCount; // Returns number of sensors found
}

void IMU::update(float dt) {
    // 1. Calculate dt
    //uint32_t now = HAL_GetTick();
    //float dt = (now - this->lastUpdate) / 1000.0f;
    //this->lastUpdate = now;

    // Safety clamp for first run
    //if(dt > 0.1f) dt = 0.01f;

    // 2. Read Sensors
    readMPU6050(dt);
    readBarometer();
    // readCompass();
}


void IMU::calibrate() {
    // Reset bias totals
    long double sumGX = 0, sumGY = 0, sumGZ = 0;
    const int numSamples = 1000;

    // --- 1. Read Many Samples ---
    for (int i = 0; i < numSamples; i++) {
        uint8_t buffer[14];
        // Read 14 bytes (Accel/Temp/Gyro)
        HAL_I2C_Mem_Read(this->hi2c, MPU6050_ADDR, REG_ACCEL_XOUT_H, 1, buffer, 14, 100);

        // Raw Gyro Conversion (Same as in update())
        int16_t raw_gx = (int16_t)(buffer[8] << 8 | buffer[9]);
        int16_t raw_gy = (int16_t)(buffer[10] << 8 | buffer[11]);
        int16_t raw_gz = (int16_t)(buffer[12] << 8 | buffer[13]);

        // Scale to rad/s (using your existing scale factor)
        //const float gyroScaleRad = M_PI / (180.0f * 131.0f);

        sumGX += raw_gx * gyroScaleRad;
        sumGY += raw_gy * gyroScaleRad;
        sumGZ += raw_gz * gyroScaleRad;

        HAL_Delay(1); // Wait a millisecond for stability
    }

    // --- 2. Calculate and Store Average Bias ---
    this->gyroBiasX = sumGX / numSamples;
    this->gyroBiasY = sumGY / numSamples;
    this->gyroBiasZ = sumGZ / numSamples;


    // After calibration, set the initial orientation so the filter doesn't start at zero
    uint8_t buffer[6];
    HAL_I2C_Mem_Read(this->hi2c, MPU6050_ADDR, REG_ACCEL_XOUT_H, 1, buffer, 6, 100);
    int16_t raw_ax = (int16_t)((buffer[0] << 8) | buffer[1]);
    int16_t raw_ay = (int16_t)((buffer[2] << 8) | buffer[3]);
    int16_t raw_az = (int16_t)((buffer[4] << 8) | buffer[5]);

    // Initial "Seed" for the filter
    this->data.roll = atan2f((float)raw_ax, (float)raw_az);
    this->data.pitch = atan2f((float)raw_ay, (float)raw_az);


}



void IMU::readMPU6050(float dt) {
    uint8_t buffer[14];
    HAL_I2C_Mem_Read(this->hi2c, MPU6050_ADDR, REG_ACCEL_XOUT_H, 1, buffer, 14, 100);

    // --- RAW CONVERSION ---
    // --- CORRECTED RAW CONVERSION ---
    /**
    int16_t raw_ax = (int16_t)((buffer[0] << 8) | buffer[1]);
    int16_t raw_ay = (int16_t)((buffer[2] << 8) | buffer[3]);
    int16_t raw_az = (int16_t)((buffer[4] << 8) | buffer[5]);

    // Bytes 6 and 7 are TEMPERATURE. We jump to 8 for Gyro.
    int16_t raw_gx = (int16_t)((buffer[8] << 8)  | buffer[9]);
    int16_t raw_gy = (int16_t)((buffer[10] << 8) | buffer[11]);
    int16_t raw_gz = (int16_t)((buffer[12] << 8) | buffer[13]);

    **/
    uint8_t accelBuf[6];
	uint8_t gyroBuf[6];

	// Check if the read actually works
	HAL_StatusTypeDef statusA = HAL_I2C_Mem_Read(this->hi2c, MPU6050_ADDR, 0x3B, 1, accelBuf, 6, 20);
	HAL_StatusTypeDef statusG = HAL_I2C_Mem_Read(this->hi2c, MPU6050_ADDR, 0x43, 1, gyroBuf, 6, 20);

	if (statusA != HAL_OK || statusG != HAL_OK) {
		// If it hits here, the communication is DEAD.
		// The values you see in the debugger are just old garbage in memory.
		return;
	}


	uint8_t whoAmI = 0;
	HAL_StatusTypeDef status = HAL_I2C_Mem_Read(this->hi2c, (0x68 << 1), 0x75, 1, &whoAmI, 1, 100);

	if (status == HAL_OK && whoAmI == 0x68) {
	    // CHIP IS ALIVE: The issue is likely the sensor state or initialization.
	} else {
	    // CHIP IS DEAD/UNREACHABLE: The issue is wiring, address mismatch, or a fried chip.
	}

	// Map Accel (Indices 0, 2, 4)
	int16_t raw_ax = (int16_t)((accelBuf[0] << 8) | accelBuf[1]);
	int16_t raw_ay = (int16_t)((accelBuf[2] << 8) | accelBuf[3]);
	int16_t raw_az = (int16_t)((accelBuf[4] << 8) | accelBuf[5]);

	// Map Gyro (Indices 0, 2, 4 because we started a new read at 0x43)
	int16_t raw_gx = (int16_t)((gyroBuf[0] << 8) | gyroBuf[1]);
	int16_t raw_gy = (int16_t)((gyroBuf[2] << 8) | gyroBuf[3]);
	int16_t raw_gz = (int16_t)((gyroBuf[4] << 8) | gyroBuf[5]);




    // --- SCALING ---
    // Accel (m/s^2)

    this->data.ax = raw_ax* this->accelScale;
    this->data.ay = raw_ay * this->accelScale;
    this->data.az = raw_az * this->accelScale;

    // Gyro (rad/s)
    // Borde ta bort scaling för bias och göra scalingen
    this->data.gx = raw_gx * gyroScaleRad;
    this->data.gy = raw_gy * gyroScaleRad;
    this->data.gz = raw_gz * gyroScaleRad;

    // --- CRITICAL FIX: SUBTRACT BIAS ---
    this->data.gx -= this->gyroBiasX; // <-- FIXES ROLL DRIFT
    this->data.gy -= this->gyroBiasY;
    this->data.gz -= this->gyroBiasZ;

    // --- COMPLEMENTARY FILTER ---
    // Calculate Pitch/Roll from Gravity (Accel)
    // Corrected coordinate system for mounting of gyro with y = forward, x = right and z is down
    float accelRoll = -atan2f((float)this->data.ax, (float)this->data.az);
    float accelPitch = atan2f((float)this->data.ay, sqrtf((float)this->data.ax * (float)this->data.ax + (float)this->data.az * (float)this->data.az));

    // Filter Constant (Trust Gyro 80%)

    // Fuse Data
    this->data.roll = alpha * (this->data.roll + this->data.gy * dt) + (1.0f - alpha) * accelRoll;
    this->data.pitch = alpha * (this->data.pitch + this->data.gx * dt) + (1.0f - alpha) * accelPitch;
    
    // Yaw (Gyro integration only - will drift without Compass)
    this->data.yaw -= this->data.gz * dt;
    
    // Normalize Yaw
    if(this->data.yaw < 0) this->data.yaw += 2 * M_PI;
    if(this->data.yaw >= 2 * M_PI) this->data.yaw -= 2 * M_PI;
}

void IMU::readBarometer() {
    // --- PLACEHOLDER FOR BMP280 CODE ---
    // 1. Read Pressure Registers
    // 2. Apply Compensation Formula (Long math)
    // 3. Calculate Altitude:
    //    altitude = 44330 * (1.0 - pow(pressure / 101325.0, 0.1903));

    // For now, let's just set a dummy value to verify logic
    // this->data.altitude = 0.0f;
}
