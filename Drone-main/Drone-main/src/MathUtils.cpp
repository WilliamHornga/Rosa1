#include "../include/MathUtils.h"
#include <cmath>

Vector3 rotateBodyToGlobal(float x_body, float y_body, float z_body, float roll, float pitch, float yaw) {
    float c_roll = cos(roll);
    float s_roll = sin(roll);
    float c_pitch = cos(pitch);
    float s_pitch = sin(pitch);
    float c_yaw = cos(yaw);
    float s_yaw = sin(yaw);

    Vector3 global;
    global.x = c_pitch * c_yaw * x_body + (s_roll * s_pitch * c_yaw - c_roll * s_yaw) * y_body + (c_roll * s_pitch * c_yaw + s_roll * s_yaw) * z_body;
    global.y = c_pitch * s_yaw * x_body + (s_roll * s_pitch * s_yaw + c_roll * c_yaw) * y_body + (c_roll * s_pitch * s_yaw - s_roll * c_yaw) * z_body;
    global.z = -s_pitch * x_body + s_roll * c_pitch * y_body + c_roll * c_pitch * z_body;

    return global;
}
