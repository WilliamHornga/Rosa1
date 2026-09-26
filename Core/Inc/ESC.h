#pragma once
#include "main.h"

class ESC {
private:
    float throttle = 0.0f;      // Range: 0.0 (stopped) to 1.0 (full speed)
	TIM_HandleTypeDef* htim; // Pointer to the timer (e.g., &htim2)
	uint32_t channel;        // The PWM channel (e.g., TIM_CHANNEL_1)
public:
	ESC(TIM_HandleTypeDef* timerHandle, uint32_t timerChannel);
    void begin();               // Setup PWM output (simulated)
    void setThrottle(float value); // Set throttle between 0.0 and 1.0
    void setRawThrottle(float rawvalue);
    float getThrottle() const;        // Get current throttle value
    float getSpeed() const { return throttle; } // For visualization
    // destructor
    ~ESC();

};
