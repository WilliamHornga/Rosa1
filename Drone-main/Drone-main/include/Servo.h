#include <iostream>
#include <cmath>

class Servo {
public:
    void begin();
    void setAngle(float );
    float getAngle() const;
    float getPosition() const;  // Returns angle in radians for use with visualizer
    void update();
    ~Servo(); 

private:
    float angle;  // Angle of the servo in degrees
};
