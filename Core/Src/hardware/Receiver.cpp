#include "Receiver.h"
#include <iostream>
#include <cstdint>
#include <algorithm>

Receiver::Receiver(UART_HandleTypeDef* uartHandle){
	this->huart = uartHandle;

	// Initialize your struct to zero/safe values
	this->data.desiredRoll = 0.0f;
	this->data.desiredPitch = 0.0f;
	this->data.desiredYaw = 0.0f;
	this->data.desiredSpeed = 0.0f;

	for (int i = 0; i < 8; i++) {
		this->channels[i] = 0.5f;
	}
}

void Receiver::begin() {
    if (this->huart == nullptr) return;

    // 1. Clear any silent Overrun Errors that might be blocking the port
    __HAL_UART_CLEAR_OREFLAG(this->huart);

    // 2. Turn on the "invisible robot" to constantly fill the buffer
    HAL_UART_Receive_DMA(this->huart, this->rxBuffer, 32);
}

void Receiver::update() {
	// i-BUS packets are 32 bytes. First byte is 0x20, second is 0x40.
	if (rxBuffer[0] != 0x20 || rxBuffer[1] != 0x40) return;

	// i-BUS uses simple 16-bit little-endian values (2 bytes per channel)
	// Channel 1 is at bytes 2 and 3
	uint16_t rawCh1 = rxBuffer[2] | (rxBuffer[3] << 8);
	uint16_t rawCh2 = rxBuffer[4] | (rxBuffer[5] << 8);
	uint16_t rawCh3 = rxBuffer[6] | (rxBuffer[7] << 8);
	uint16_t rawCh4 = rxBuffer[8] | (rxBuffer[9] << 8);

	// i-BUS range is 1000 to 2000
	this->data.desiredRoll  = (float)(rawCh1 - 1500) / 1000.0f;
	this->data.desiredPitch = (float)(rawCh2 - 1500) / 1000.0f;
	this->data.desiredSpeed = (float)(rawCh3 - 1000) / 1000.0f;

	this->data.desiredYaw = 0.0f;

	this->data.desiredRoll = std::clamp(this->data.desiredRoll, -1.0f, 1.0f);
	this->data.desiredPitch = std::clamp(this->data.desiredPitch, -1.0f, 1.0f);
	this->data.desiredSpeed = std::clamp(this->data.desiredSpeed, 0.0f, 1.0f);

	/**
	// Clamp to make sure we don't exceed 0.0-1.0
	for(int i=0; i<8; i++) {
		if(this->channels[i] < 0.0f) this->channels[i] = 0.0f;
		if(this->channels[i] > 1.0f) this->channels[i] = 1.0f;
	}
	**/
}
/**
float Receiver::getChannelValue(int channel) {
    // This function is called from other places like the stabilization algorithm to get the values.
    if (channel < 0 || channel >= MAX_CHANNELS) {
        return 0.0f;
    }
    // Rescale from [0, 1] to [-1, 1]
    return this->channels[channel] * 2.0f - 1.0f;
}
**/
void Receiver::setChannel(int channel, uint16_t value) {
    // Set a specific channel value (0-5)
    if (channel < 0 || channel >= MAX_CHANNELS) {
        return;
    }
    // Normalize the value to [0.0, 1.0]
    this->channels[channel] = static_cast<float>(value) / 65535.0f; // Assuming 16-bit resolution
}

void Receiver::setButtons(const uint16_t* buttons, size_t numButtons) {

}

size_t Receiver::getNumChannels() const {
    return MAX_CHANNELS; // Assuming channels is a std::vector or similar container
}

Receiver::~Receiver() {

}
