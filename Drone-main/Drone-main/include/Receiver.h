#pragma once
#include <array>
#include <string>
#include <cstdint> // For uint16_t

class Receiver {
public:
    void begin();                           // Initialize receiver (simulated)
    void update();                          // Simulate receiving new data
    float getChannelValue(int channel);     // Get value for a given channel (0-5)
    float getDesiredPitch() const;
    float getDesiredRoll() const;
    float getThrottle() const;
    void setChannel(int channel, uint16_t value); // Set a specific channel value (0-5)
    void setButtons(const uint16_t* buttons, size_t numButtons); // Set button states
    size_t getNumChannels() const;
    ~Receiver();
private:
    std::array<float, 6> channels {};       // Stores normalized channel values (0.0–1.0)
};
