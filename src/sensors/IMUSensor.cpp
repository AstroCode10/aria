// IMUSensor.cpp

#include "sensors/IMUSensor.hpp"
#include "constants/Constants.hpp"
#include <chrono>

IMUSensor::IMUSensor(const std::string& id) :
    Sensor("IMU", id), rng_(std::random_device{}()), accel_noise_(0.0, 0.005), gyro_noise_(0.0, 0.005){}

const SensorMeasurement IMUSensor::read_data() const {
    SensorMeasurement measurement;
    auto now = std::chrono::system_clock::now();
    
    measurement.timestamp = static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()).count()
    );

    // Calculate gravity vector based on rover pitch angle + sensor noise
    // Gravity shifts between X and Z axes as the rover tilts

    double ax = Constants::MARS_GRAVITY * std::sin(pitch_) + accel_noise_(rng_);
    double ay = -Constants::MARS_GRAVITY * std::sin(roll_) * std::cos(pitch_) + accel_noise_(rng_);
    double az = -Constants::MARS_GRAVITY * std::cos(pitch_) + accel_noise_(rng_);

    // Gyroscope reads angular velocity (turning speed + noise)
    double gx = gyro_noise_(rng_);
    double gy = gyro_noise_(rng_);
    double gz = yaw_rate + gyro_noise_(rng_);

    IMUData data {
        .accel = {ax, ay, az},
        .gyro = {gx, gy, gz},
    };

    measurement.data = data;
    measurement.valid = true;

    return measurement;
}

void IMUSensor::set_state(double pitch_rad, double roll_rad, double yaw_rate_rad_s) {
    pitch_ = pitch_rad;
    roll_ = roll_rad;
    yaw_rate = yaw_rate_rad_s;
}