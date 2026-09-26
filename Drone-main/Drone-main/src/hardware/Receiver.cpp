#include "../../include/Receiver.h"
#include <iostream>
#include <cstdint>

void Receiver::begin() {
    // Purpose of this class is to take controller inputs and transform into desired states that are returned to the plane class
    std::cout << "[Receiver] Initialized" << std::endl;

    // Simulate default channel values (e.g., sticks centered)
    for (auto& ch : channels) {
        ch = 0.5f;
    }
}

void Receiver::update() {
    // This function is where the data will be read from the PWM protocal or whatever is used. Currently it just prints a value
    std::cout << "[Receiver] Channel values: ";
    for (float ch : channels) {
        std::cout << ch << " ";
    }
    std::cout << std::endl;
}

float Receiver::getChannelValue(int channel) {
    // This function is called from other places like the stabilization algorithm to get the values.
    if (channel < 0 || channel >= static_cast<int>(channels.size())) {
        std::cerr << "[Receiver] Invalid channel: " << channel << std::endl;
        return 0.0f;
    }
    // Rescale from [0, 1] to [-1, 1]
    return channels[channel] * 2.0f - 1.0f;
}

void Receiver::setChannel(int channel, uint16_t value) {
    // Set a specific channel value (0-5)
    if (channel < 0 || channel >= static_cast<int>(channels.size())) {
        //std::cerr << "[Receiver] Invalid channel: " << channel << std::endl;
        return;
    }
    // Normalize the value to [0.0, 1.0]
    channels[channel] = static_cast<float>(value) / 65535.0f; // Assuming 16-bit resolution

    // print channel value for debugging
    //std::cout << "[Receiver] Channel " << channel << " set to " << channels[channel] << std::endl;
}

void Receiver::setButtons(const uint16_t* buttons, size_t numButtons) {
    // Set button states (if applicable)
    // For simplicity, we won't implement button handling in this example
    std::cout << "[Receiver] Buttons set (not implemented)" << std::endl;
}

size_t Receiver::getNumChannels() const {
    return channels.size(); // Assuming channels is a std::vector or similar container
}

Receiver::~Receiver() {
    std::cout << "[Receiver] Destroyed" << std::endl;
}
