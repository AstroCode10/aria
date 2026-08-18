// FusionWorker.cpp

#include "concurrency/FusionWorker.hpp"
#include "constants/Constants.hpp"
#include <cmath>

FusionWorker::FusionWorker(const SensorBuffer& imu_buffer, const SensorBuffer& dist_buffer, const SensorBuffer& cam_buffer)
    : imu_buffer_(imu_buffer), dist_buffer_(dist_buffer), cam_buffer_(cam_buffer) {}

void FusionWorker::predict_(double dt) {
    std::optional<SensorMeasurement> latest_imu_reading = imu_buffer_.get_latest();

    if (!latest_imu_reading.has_value()) {
        return;
    }

    if (const auto* imu_data = std::get_if<IMUData>(&latest_imu_reading->data)) {
        // Angular rate integration (X = Roll, Y = Pitch, Z = Yaw)
        state_.roll  += imu_data->gyro.x * dt;
        state_.pitch += imu_data->gyro.y * dt;
        state_.yaw   += imu_data->gyro.z * dt;

        // Precompute trig values
        double cr = std::cos(state_.roll),  sr = std::sin(state_.roll);
        double cp = std::cos(state_.pitch), sp = std::sin(state_.pitch);
        double cy = std::cos(state_.yaw),   sy = std::sin(state_.yaw);

        double ax = imu_data->accel.x;
        double ay = imu_data->accel.y;
        double az = imu_data->accel.z;

        // Rotate body acceleration to world frame
        double ax_world = ax * (cp * cy) + ay * (sr * sp * cy - cr * sy) + az * (cr * sp * cy + sr * sy);
        double ay_world = ax * (cp * sy) + ay * (sr * sp * sy + cr * cy) + az * (cr * sp * sy - sr * cy);
        double az_world = ax * (-sp)     + ay * (sr * cp)                + az * (cr * cp);

        // Subtract Mars gravity from world Z acceleration
        az_world -= Constants::MARS_GRAVITY;

        // Integrate acceleration into position

        state_.x += state_.vx * dt + ax_world * 0.5 * std::pow(dt, 2);
        state_.y += state_.vy * dt + ay_world * 0.5 * std::pow(dt, 2);
        state_.z += state_.vz * dt + az_world * 0.5 * std::pow(dt, 2);

        // Integrate acceleration into velocity
        state_.vx += ax_world * dt;
        state_.vy += ay_world * dt;
        state_.vz += az_world * dt;

        // Update state timestamp
        state_.timestamp = latest_imu_reading->timestamp;
    }
}

void FusionWorker::correct_dist_(const SensorMeasurement& meas) {
    std::optional<SensorMeasurement> latest_dist_reading = dist_buffer_.get_latest();

    if (!latest_dist_reading.has_value()) {
        return;
    }

    if (const auto* dist_data = std::get_if<DistanceData>(&latest_dist_reading->data)) {
        
    }
}