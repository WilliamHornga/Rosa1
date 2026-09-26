/*
 * controlLoopCPP.cpp
 *
 *  Created on: Dec 7, 2025
 *      Author: willi
 */

// Includes C++

#include "controlLoopCPP.hpp"
#include <cmath>
#include "Plane.h"
#include "Servo.h"
#include "IMU.h"
#include "ESC.h"

// Includes C
#include "stdint.h"
#include "main.h"
#include "tim.h"
#include "i2c.h"

extern "C"
{
	extern TIM_HandleTypeDef htim2; // For Servos
	extern I2C_HandleTypeDef hi2c1; // For IMU
	extern TIM_HandleTypeDef htim3; // For ESC
	extern UART_HandleTypeDef huart1; // For the Receiver on PA10

}






// === DEFINE SERVOS HERE ===
// PA0 -> TIM2 Channel 1



volatile int iter = 1;
Plane* plane = nullptr;

// 1. Definiera strukturen
struct LiveTelemetry {
    // Ärfart & Vinklar (Sensorer)
    float currentPitch;
    float currentRoll;
    float currentYaw;
    float currentSpeed;

    // Målvärden (Från RC-kontrollen/L1-navigering)
    float desiredPitch;
    float desiredRoll;
    float desiredYaw;
    float desiredSpeed;

    // Styrsignaler (PWM till servon)
    uint32_t aileronLeft;
    uint32_t aileronRight;
    uint32_t VTailLeft;
    uint32_t VTailRight;
};

// 2. Skapa den globala instansen som CubeMonitor kommer att läsa av
LiveTelemetry debug_data;

void controlLoopCPP()
{
	if (plane == nullptr)
	{
	        plane = new Plane(); // Construct plane
	        plane->begin();      // Activate the hardware
	}

	const uint32_t loopTimeMs = 20; // 50Hz
	float dt = 0.02;

	HAL_Delay(2000); // Wait for the "Ready" beeps from the motor
	uint32_t lastTick = HAL_GetTick();

	{


	    }

	    // === LOOP ===
	    while(1)
	    {
	    	// Måste ändra så att freq är rätt för alla enheter. just nu 50Hz är bara bra för servon
	    	iter++;

	    	// A. UPDATE SENSOR DATA
			// This reads I2C, converts raw values, and runs the Complementary Filter
			//imu.update();
	    	while ((HAL_GetTick() - lastTick) < loopTimeMs)
	    	{
	    		// Delay
	    	}


	    	plane->update(dt);
			//float testThrottle = 0.20f;

	    	lastTick += loopTimeMs;
			//esc.setThrottle(testThrottle);


	}
}



// Creates callable C function

extern "C"
{
	void controlLoopC()
	{
		controlLoopCPP();
	}
}
