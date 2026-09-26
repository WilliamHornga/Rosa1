#include "include/Plane.h"
#include "include/Simulation.h"
#include <iostream>
#include <thread>
#include <chrono>
#include <vector>



int main(int argc, char* argv[]) {
    // Next STEP IS TO CORRECT THE SIM.PHYSICS TO BETTER REPRESENT THE REAL WORLD. THEN I NEED TO LOOK AT DT SO THAT IT DOESN'T UPDATE THAT FREQUENCTLY. THE GYRO READING RIGHT NOW ARE EXTREMLY HIGH AND NOT REALISTIC
    std::cout << "=== Drone Flight Controller ===" << std::endl;
    
    // Check if visualization is enabled via command line flag
    bool enableVis = false;
    for (int i = 1; i < argc; i++) {
        std::string arg(argv[i]);
        if (arg == "--visualize" || arg == "-v") {
            enableVis = true;
        }
    }
    
    Plane plane;
    plane.begin(); // Initialize all hardware
    Simulation sim(plane); // Create a Plane object and pass it to Simulation
    sim.begin();
    
    // Only enable visualization if explicitly requested via command line
    // This makes it easier to run the same code on actual hardware later
    if (enableVis) {
        std::cout << "Visualization enabled via command line flag" << std::endl;
        sim.enableVisualization(true);
    }

    //bool simulation = true;

    // Initialize all hardware (IMU, ESC, GPS, etc.)
    
    int iter = 0;

    float newDesiredPitch = 0.5f;
    float newDesiredRoll = 0.5f;
    float newDesiredYaw = 0.0f;
    float newDesiredSpeed = 5.0f;
    plane.updateDesiredStates(newDesiredPitch, newDesiredRoll, newDesiredYaw, newDesiredSpeed);
    // Simulate control loop
    while (true) {
        std::cout << "___________________________Iteration: " << iter << std::endl;
        //std::this_thread::sleep_for(std::chrono::milliseconds(100));
        
        // Read controller input for simulation
        sim.readControllerInput();
        
        // Convert controller input to desired states
        plane.controllerToDesiredStates();
        
        // Step the simulation - this will:
        // 1. Update simulated IMU registers based on physics
        // 2. Call plane.update() which reads from IMU registers
        // 3. Call plane.stabilize() to update control outputs
        // 4. Update physics based on control outputs
        sim.step();
        
        // OLD APPROACH - keeping commented out for reference
        // sim.step(); // Update the simulation state
        // plane.updateSensors(sim.getGyroData(), sim.getAccelData(), sim.getDt());
        // sim.readControllerInput(); // Read controller input for simulation
        // plane.controllerToDesiredStates();
        
        //plane.printCurrentStates(); // Print current states for debugging
        iter +=1;     
        // Logga och printa alla värden som är intressanta för debugging
        // sleep for 1 second
        std::this_thread::sleep_for(std::chrono::milliseconds(10));

        // exit condition for the loop
        if (iter >= 1000) {
            std::cout << "Exiting simulation after 100 iterations." << std::endl;
            break;
        }   
    }

    plane.~Plane();
    sim.~Simulation();
    return 0;
}

// Example of how to enable visualization
// Add this to your initialization code


// Then start the Python visualizer in a separate terminal:
// python3 visualize_aircraft.py
