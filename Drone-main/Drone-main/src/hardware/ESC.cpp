#include "../../include/ESC.h"
#include <iostream>

void ESC::begin() {
    std::cout << "[ESC] Initialized" << std::endl;
}

void ESC::setThrottle(float value) {
    if (value < 0.0f) value = 0.0f;
    if (value > 1.0f) value = 1.0f;
    throttle = value;
    std::cout << "[ESC] Throttle set to: " << (throttle * 100) << "%" << std::endl;
}

float ESC::getThrottle() const{
    return throttle;
}

ESC::~ESC() {
    std::cout << "[ESC] Destroyed" << std::endl;
}