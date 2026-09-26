#pragma once
#include <array>
#include <string>
#include <cstdint> // For uint16_t
#include "main.h"



struct ReceiverData {
	float desiredPitch;
	float desiredRoll;
	float desiredYaw;
	float desiredSpeed;
	bool coms;
};

class Receiver {


public:
	Receiver(UART_HandleTypeDef* uartHandle);
    void begin();                           // Initialize receiver (simulated)
    void update();                          // Simulate receiving new data
    static const int MAX_CHANNELS = 8;
    /**
    float getChannelValue(int channel);     // Get value for a given channel (0-5)
    float getDesiredPitch() const;
    float getDesiredRoll() const;
    float getThrottle() const;
    **/
    void setChannel(int channel, uint16_t value); // Set a specific channel value (0-5)
    void setButtons(const uint16_t* buttons, size_t numButtons); // Set button states

    size_t getNumChannels() const;
    ReceiverData data;
    ~Receiver();

private:

    UART_HandleTypeDef* huart;
    float channels[MAX_CHANNELS];

    uint8_t rxBuffer[32];


};
