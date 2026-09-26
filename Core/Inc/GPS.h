#pragma once

class GPS {
public:
    void begin();             // Initializes GPS hardware
    void updatePosition();              // Reads new data (placeholder for now)
    float getLatitude();      // Returns current latitude
    float getLongitude();     // Returns current longitude
    float getAltitude();      // Returns current altitude
    ~GPS(); // destructor

private:
    float latitude = 0.0f;
    float longitude = 0.0f;
    float altitude = 0.0f;
};