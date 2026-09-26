#include "../include/GPS.h"
#include <iostream>  // for std::cout

void GPS::begin() {
    std::cout << "[GPS] Initialized" << std::endl;
}

void GPS::updatePosition() {
    // Simulated dummy data for now
    latitude = 59.3293f;    // Stockholm coordinates (example)
    longitude = 18.0686f;
    altitude = 50.0f;

    //std::cout << "[GPS] Reading - Lat: " << latitude << ", Lon: " << longitude << ", Alt: " << altitude << std::endl;
}

float GPS::getLatitude() {
    return latitude;
}

float GPS::getLongitude() {
    return longitude;
}

float GPS::getAltitude() {
    return altitude;
}

GPS::~GPS() {
    std::cout << "[GPS] Destroyed" << std::endl;
}