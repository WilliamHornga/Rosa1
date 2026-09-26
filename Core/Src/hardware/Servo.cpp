#include <iostream>
#include <cmath>
#include "Servo.h"



// Constructor: Save the hardware pins for this specific servo
Servo::Servo(TIM_HandleTypeDef* timerHandle, uint32_t timerChannel) {
    this->htim = timerHandle;
    this->channel = timerChannel;
    this->angle = 90.0f; // Default center position
}


// Init method to set up the servo
void Servo::begin() {
	if (this->htim == nullptr) return;

	HAL_TIM_PWM_Start(this->htim, this->channel);
	setRawAngle(90.0f); // Move to center on startup
}

// Method to set the angle of the servo (in degrees)
void Servo::setAngle(float actuatorAngle)
{
	float targetAngle = actuatorAngle + 90.0f;
	setRawAngle(targetAngle);
}


void Servo::setRawAngle(float newAngle)
{
	// Set appropriate clamping values

    // Clamp angle values
	//if (newAngle < 45.0f) newAngle = 45.0f;
    if (newAngle > 135.0f) newAngle = 135.0f;

    this->angle=newAngle;

    // Map the angle (0-180) to the CCR Pulse range (1000-2000)
    // 1000 = 0 degrees (1.0ms pulse)
    // 2000 = 180 degrees (2.0ms pulse)
    // Formula: Pulse = MinPulse + (Angle * (PulseRange / AngleRange))

    // We use float to avoid integer truncation during the division/multiplication
    float pulse_range = 2000.0f - 1000.0f; // 1000.0f
    float angle_range = 180.0f;

    // Calculate pulse, then cast the result back to the integer type (uint16_t)
    uint16_t pulse = 1000 + static_cast<uint16_t>(angle * (pulse_range / angle_range));


    __HAL_TIM_SET_COMPARE(this->htim, this->channel, pulse);
}


// Method to get the current angle of the servo
float Servo::getPosition() const {
    return this->angle;
}


Servo::~Servo() {
	HAL_TIM_PWM_Stop(this->htim, this->channel);
}
