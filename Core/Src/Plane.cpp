#include "Plane.h"
#include "IMU.h"
#include "GPS.h"
#include "ESC.h"
#include "FlightController.h"
#include <chrono>
#include <algorithm>


extern "C"
{
	#include "tim.h"
	#include "i2c.h"
	#include "usart.h"
	#include "main.h"
}


// 1. Berätta hur structen ser ut
struct LiveTelemetry {
    float currentPitch, currentRoll, currentYaw, currentSpeed;
    float desiredPitch, desiredRoll, desiredYaw, desiredSpeed;
    uint32_t aileronLeft, aileronRight, VTailLeft, VTailRight;
};

// 2. Berätta för kompilatorn: "Denna variabel finns någonstans i systemet"
extern LiveTelemetry debug_data;



Plane::Plane()
	:

		aileronL(&htim2, TIM_CHANNEL_1),  // Left Aileron
		aileronR(&htim2, TIM_CHANNEL_2),  // Right Aileron
		vTailL(&htim2, TIM_CHANNEL_3),    // Left V-Tail
		vTailR(&htim2, TIM_CHANNEL_4),    // Right V-Tail
		imu(&hi2c1),                      // IMU
		gps(),						      // Add function later
		esc(&htim3, TIM_CHANNEL_3),		  // Motor
		receiver(&huart1),                // Reciever
		planeController()                 // Control algorithm


{
    currentPitch = 0.0f;
    currentRoll  = 0.0f;
    currentYaw   = 0.0f;
    currentSpeed = 0.0f;
    desiredPitch = 0.0f;
    desiredRoll  = 0.0f;
    desiredYaw   = 0.0f;
    desiredSpeed = 0.0f;


}

void Plane::begin() {
    // initialize sensors

    //gps.begin();
    //;

    // Initialize servos
    aileronL.begin();
    aileronR.begin();
    vTailL.begin();
    vTailR.begin();

    // initialize sensors
    uint8_t sensorStatus = imu.begin();

    // initialize motor control
    esc.begin();
    esc.setThrottle(0.0f);
    HAL_Delay(3000);

    // Initialize receiver
    receiver.begin();

    // Initialize Flight stabilization control
    planeController.begin();

};


// New method that replaces updateSensors
void Plane::update(float dt) {

	// Read new IMU data
    imu.update(dt);
    
    // Update current state
    this->currentPitch = imu.data.pitch;
    this->currentRoll = imu.data.roll;
    this->currentYaw = imu.data.yaw;

    // Read new reciever data
	receiver.update();

	// Update desired state
	this->desiredRoll = receiver.data.desiredRoll;
	this->desiredPitch = receiver.data.desiredPitch;
	this->desiredYaw = receiver.data.desiredYaw;
	this->desiredSpeed = receiver.data.desiredSpeed;

	// Stabilize aircrafe around desired state
    stabilize(dt);

    debug_data.currentPitch = this->currentPitch;
	debug_data.currentRoll  = this->currentRoll;
	debug_data.currentYaw   = this->currentYaw;
	debug_data.currentSpeed = this->currentSpeed;

	debug_data.desiredPitch = this->desiredPitch;
	debug_data.desiredRoll  = this->desiredRoll;
	debug_data.desiredYaw   = this->desiredYaw;
	debug_data.desiredSpeed = this->desiredSpeed;

	debug_data.aileronLeft  = this->aileronL.getPosition();
	debug_data.aileronRight = this->aileronR.getPosition();
	debug_data.VTailLeft    = this->vTailL.getPosition();
	debug_data.VTailRight   = this->vTailR.getPosition();
}


void Plane::stabilize(float dt) {
    // Call this function to make the flight controller adjust the flaps

    ControlOutput result = planeController.update(
        this->currentPitch, this->currentRoll, this->currentYaw, this->currentSpeed,
		this->desiredPitch, this->desiredRoll, this->desiredYaw, this->desiredSpeed,
        dt
    );


    float aileronLeft = result.roll * 60.0f;
    float aileronRight = -result.roll * 60.0f;
    // Ailerons are used for roll control
    aileronL.setAngle(aileronLeft);
    aileronR.setAngle(aileronRight);

    // Limit servo angle to +- 30 degrees
    float vTailLeft = (result.pitch - result.yaw) * 30.0f;
	float vTailRight = (-result.pitch - result.yaw) * 30.0f;
    vTailL.setAngle(vTailLeft);
    vTailR.setAngle(vTailRight);

    // Set motor throttle
    //esc.setThrottle(result.throttle);
    esc.setThrottle(desiredSpeed);
}


void Plane::setReceiverChannels(const uint16_t* channels, size_t numChannels) {
    // Set the receiver channels for the plane
    if (numChannels < 4) {
        return;
    }
    // Assuming channels are in the order: leftX, leftY, rightX, rightY
    receiver.setChannel(0, channels[0]); // leftX
    receiver.setChannel(1, channels[1]); // leftY
    receiver.setChannel(2, channels[2]); // rightX
    receiver.setChannel(3, channels[3]); // rightY

    // Optional: handle buttons if provided
    if (numChannels > 4) {
        receiver.setButtons(channels + 4, numChannels - 4);
    }
}


Plane::~Plane() {

}
