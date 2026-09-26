#ifndef SIMULATION_H
#define SIMULATION_H

#include <array>
#include <cstdint>
#include "Plane.h"
#include <chrono>
#include <fstream>
#include <SDL2/SDL.h>
#include <arpa/inet.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <unistd.h>

inline int16_t floatToRaw(float val, float scale);

class Simulation {
public:
    Simulation(Plane& plane); // Constructor that accepts a Plane object
    void begin();

    void updatePhysics(float dt, float tl, float tr, float al, float ar, float motorinput); // Update drone state
    std::array<uint8_t, 6> getGyroData() const;       // Returns 3-axis gyro data as 3x 16-bit
    std::array<uint8_t, 6> getAccelData() const;      // Returns 3-axis accel data as 3x 16-bit
    std::array<uint8_t, 3> getBarometerData() const;  // 24-bit pressure value

    // Return GPS position (can be stubbed or randomized for now)
    std::array<double, 2> getGPSData() const;// lat, lon

    // Set angular velocity in degrees/sec (for simulation)
    void setAngularVelocity(float x_dps, float y_dps, float z_dps);

    // Set acceleration in g
    void setAcceleration(float x_g, float y_g, float z_g);

    void step();
    void printSimulationData() const;
    void printPlaneActuators() const;
    float getDt() const { return dt; }

    void readKeyboardInput();
    void printDesiredStates() const; // Print desired states for debugging

    int getSign(float value) const {
        return (value < 0) ? -1 : (value > 0) ? 1 : 0; // Returns -1, 0, or 1
    }
    
    ~Simulation(); // Destructor to close log file if open

    void readControllerInput(); // Read controller input for simulation
    void enableVisualization(bool enable = true);

private:
    // Internal state (e.g., orientation, velocity, etc.)
    Plane& plane; // Instance of Plane class to simulate



    float mass = 1.5; // kg
    float wingspan = 1.5f; // meters
    float wingArea = 0.3f; // square meters
    float fuselageLength = 1.0f;        // meters
    float massCenter2Tail = 0.7f;
    float momentOfInertiaRoll;   // kg·m²
    float momentOfInertiaPitch;  // kg·m²
    float momentOfInertiaYaw;    // kg·m²
    float airDensity = 1.225f;   // kg/m³ (standard at sea level)

    float rollDampingCoeff;  // Damping coefficient for roll
    float pitchDampingCoeff; // Damping coefficient for pitch
    float yawDampingCoeff;   // Damping coefficient for yaw


    float aileronArea = 0.01f; // square meters
    float tailArea = 0.01f; // square meters
    float centerOfMassX = 0.0f, centerOfMassY = 0.0f, centerOfMassZ = 0.0f;
    float liftCoefficient = 0.5f; // Example value
    float dragCoefficient = 0.02f; // Example 
    
    float aileronDeflectionCoefficient = 0.1f; // per degree
    float tailDeflectionCoefficient = 0.1f; // per degree
    float KAileron = 0.5f; //aileronArea * aileronDeflectionCoefficient * (wingspan / 2.0f);
    float KTail = 0.5f; //tailArea * tailDeflectionCoefficient * massCenter2Tail;
    float KPropeller = 1.0f, KDrag = 0.1f;

    float pitch, roll, yaw, velocity;
    float dt,tl, tr, al, ar, motorSpeed;
    float altitude, heading;

    float torquePitch, torqueRoll, torqueYaw;
    
    
    float VTailAngle;
    float gyroX, gyroY, gyroZ, accelBodyX, accelBodyY, accelBodyZ;
    float angularVelRoll = 0.0, angularVelPitch = 0.0, angularVelYaw = 0.0;
    const float Ixx = 0.03f; //  1.0f/12.0f * mass * (wingspan * wingspan);  // kg·m²
    const float Iyy = 0.05f; //1.0f/12.0f * mass * (fuselageLength * fuselageLength); // kg·m²
    const float Izz = 0.07f; //1.0f/12.0f * mass * (wingspan * wingspan + fuselageLength * fuselageLength); // kg·m²
    //const float Ixx = 0.05, Iyy = 0.06, Izz = 0.04;
    
    float thrust, drag;

    float velocityGlobalX = 0, velocityGlobalY=0,velocityGlobalZ = 0;
    float positionGlobalX = 0, positionGlobalY = 0;
    std::chrono::steady_clock::time_point lastUpdateTime;

    std::ofstream logFile;
    float simulationTime = 0.0f;
    SDL_Joystick* joystick = nullptr;

    // Socket for visualization
    int visualizationSocket;
    struct sockaddr_in visualizationAddr;
    bool isVisualizationEnabled;
    
    // Send data to visualization
    void sendDataToVisualizer();
};

#endif
