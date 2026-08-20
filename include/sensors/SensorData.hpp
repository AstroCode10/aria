// SensorData.hpp

#pragma once
#include <vector>
#include <cstdint>
#include <variant>

// Vector3 structure to represent 3D vectors for IMU data
struct Vector3 {
    double x{0.0}, y{0.0}, z{0.0};
};

// IMUData structure to hold accelerometer, gyroscope, and magnetometer data
struct IMUData {
    Vector3 accel; // m/s^2
    Vector3 gyro; // rad/s
};

// SpectrometerData structure to hold wavelength and intensity data
struct SpectrometerData {
    std::vector<double> wavelengths; // nm
    std::vector<double> intensities; // arbitrary units
};

// CameraData structure to hold image data
struct CameraData {
    int width{0};
    int height{0};
    int channels{0}; // e.g., 3 for RGB, 1 for grayscale
    double variance{0.0}; // Measurement variance
    std::vector<uint8_t> raw_pixels; // raw image data
};

// DistanceData structure to hold distance measurements
struct DistanceData {
    double distance{0.0}; // Meters
    double variance{0.0}; // Distance measurement variance
};

// SensorData variant to hold any type of sensor data, but only one type at a time
using SensorData = std::variant<std::monostate, IMUData, SpectrometerData, CameraData, DistanceData>;

struct SensorMeasurement {
    uint64_t timestamp{0}; // Unix timestamp in milliseconds
    bool valid{false}; 
    SensorData data; 
}; 