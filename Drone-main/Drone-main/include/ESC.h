#pragma once

class ESC {
public:
    void begin();               // Setup PWM output (simulated)
    void setThrottle(float value); // Set throttle between 0.0 and 1.0
    float getThrottle() const;        // Get current throttle value
    float getSpeed() const { return throttle; } // For visualization
    // destructor
    ~ESC();
private:
    float throttle = 0.0f;      // Range: 0.0 (stopped) to 1.0 (full speed)
};
