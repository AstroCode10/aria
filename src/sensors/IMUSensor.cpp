// IMUSensor.cpp

#include "sensors/IMUSensor.hpp"
#include <chrono>

IMUSensor::IMUSensor(const std::string& id, bool status = true) :
    Sensor("IMU", id, status), rng_(std::random_device{}()), accel_noise_(0.0, 0.15), gyro_noise_(0.0, 0.02), pitch_(0.0) {}

const SensorMeasurement IMUSensor::read_data() const {
    SensorMeasurement measurement;
    auto now = std::chrono::system_clock::now();
    
    measurement.timestamp = static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()).count()
    );

    // Calculate gravity vector based on rover pitch angle + sensor noise
    // Gravity shifts between X and Z axes as the rover tilts
    double ax = 3.71 * std::sin(pitch_) + accel_noise_(rng_);
    double az = -3.71 * std::cos(pitch_) + accel_noise_(rng_);
    double ay = accel_noise_(rng_);

    IMUData imu_data {
        .accel = {ax, ay, az},
        .gyro = {gyro_noise_(rng_), gyro_noise_(rng_), gyro_noise_(rng_)},
    }

    return measurement;
}

void IMUSensor::set_state(double pitch_rad) {
    pitch_ = pitch_rad;
}