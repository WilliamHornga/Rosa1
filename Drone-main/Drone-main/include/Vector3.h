#ifndef VECTOR3_H
#define VECTOR3_H

#include <cmath>  // for sqrt, etc.
#include <cstdint> 

struct Vector3 {
    float x, y, z;

    // Constructor
    Vector3(float x = 0.0f, float y = 0.0f, float z = 0.0f)
        : x(x), y(y), z(z) {}

    // Add and subtract assignment
    Vector3& operator+=(const Vector3& other) {
        x += other.x; y += other.y; z += other.z;
        return *this;
    }

    Vector3& operator-=(const Vector3& other) {
        x -= other.x; y -= other.y; z -= other.z;
        return *this;
    }

    // Magnitude (optional utility)
    float magnitude() const {
        return std::sqrt(x * x + y * y + z * z);
    }
};


// Non-member operators
inline Vector3 operator+(const Vector3& a, const Vector3& b) {
    return Vector3(a.x + b.x, a.y + b.y, a.z + b.z);
}

inline Vector3 operator-(const Vector3& a, const Vector3& b) {
    return Vector3(a.x - b.x, a.y - b.y, a.z - b.z);
}

inline Vector3 operator*(const Vector3& v, float scalar) {
    return Vector3(v.x * scalar, v.y * scalar, v.z * scalar);
}

inline Vector3 operator/(const Vector3& v, float scalar) {
    return Vector3(v.x / scalar, v.y / scalar, v.z / scalar);
}

#endif // VECTOR3_H
