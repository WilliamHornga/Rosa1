#include "ESC.h"
#include <iostream>


ESC::ESC(TIM_HandleTypeDef* timerHandle, uint32_t timerChannel) {
	this->htim = timerHandle;
	this->channel = timerChannel;
	this->throttle = 0.0f;
}


void ESC::begin() {
	if (this->htim == nullptr) return;

	HAL_TIM_PWM_Start(this->htim, this->channel);
	// Safety: Ensure we start at 0 throttle
	this->setThrottle(0.0f);
}

void ESC::setThrottle(float value) {
    if (value < 0.0f) value = 0.0f;
    if (value > 1.0f) value = 1.0f;
    this->throttle = value;

    this->setRawThrottle(this->throttle);
}

void ESC::setRawThrottle(float speed) {
	if (this->htim == nullptr) return;


	uint32_t pulse = (uint32_t)(1000 + (speed * 1000));

	__HAL_TIM_SET_COMPARE(this->htim, this->channel, pulse);
}


float ESC::getThrottle() const{
    return throttle;
}

ESC::~ESC() {
    std::cout << "[ESC] Destroyed" << std::endl;
}
