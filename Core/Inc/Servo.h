#pragma once
#include "main.h"
#include <cmath>

class Servo {
private:
	TIM_HandleTypeDef* htim; // Pointer to the timer (e.g., &htim2)
	uint32_t channel;        // The PWM channel (e.g., TIM_CHANNEL_1)
	float angle;      // Stored in degrees (0.0 to 180.0)

public:
    // Constructor: Takes the hardware details when you create the object
	Servo(TIM_HandleTypeDef* timerHandle, uint32_t timerChannel);
    void begin();
    void setAngle(float actuatorAngle);
    void setRawAngle(float degrees);
    float getPosition() const;
    ~Servo(); 
};
