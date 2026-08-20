// FusionWorker.cpp

#include "concurrency/FusionWorker.hpp"
#include "constants/Constants.hpp"
#include <cmath>

FusionWorker::FusionWorker(const SensorBuffer& imu_buffer, 
                           const SensorBuffer& dist_buffer, 
                           const SensorBuffer& cam_buffer)
    : imu_buffer_(imu_buffer), dist_buffer_(dist_buffer), cam_buffer_(cam_buffer), P_z_(0.1), Q_z_(0.05) {}

void FusionWorker::update(uint64_t curr_timestamp) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Calculate time delta dt (convert ms to seconds)
    if (state_.timestamp == 0) {
        state_.timestamp = curr_timestamp;
        return; // First tick initialization
    }

    if (curr_timestamp <= state_.timestamp) {
        return; // No time elapsed
    }

    double dt = static_cast<double>(curr_timestamp - state_.timestamp) / 1000.0;

    // Predict step using IMU kinematics
    predict_(dt);

    // Process the latest distance sensor reading
    if (auto opt_dist = dist_buffer_.get_latest()) {
        if (opt_dist->valid && opt_dist->timestamp <= curr_timestamp) {
            correct_dist_(*opt_dist);
        }
    }

    // Process the latest camera reading
    if (auto opt_cam = cam_buffer_.get_latest()) {
        if (opt_cam->valid && opt_cam->timestamp <= curr_timestamp) {
            correct_cam_(*opt_cam);
        }
    }

    // Advance filter timestamp to current
    state_.timestamp = curr_timestamp;
}

RoverState FusionWorker::get_state() const {
    std::lock_guard<std::mutex> lock(mutex_);

    return state_;
}

void FusionWorker::predict_(double dt) {
    std::optional<SensorMeasurement> latest_imu_reading = imu_buffer_.get_latest();

    if (!latest_imu_reading.has_value() || !latest_imu_reading->valid) {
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
        double az_world = ax * (-sp)     + ay * (sr * cp)               + az * (cr * cp);

        // Subtract gravity from world Z acceleration
        az_world -= Constants::MARS_GRAVITY;

        // Integrate acceleration into position
        state_.x += state_.vx * dt + 0.5 * ax_world * std::pow(dt, 2);
        state_.y += state_.vy * dt + 0.5 * ay_world * std::pow(dt, 2);
        state_.z += state_.vz * dt + 0.5 * az_world * std::pow(dt, 2);

        // Integrate acceleration into velocity
        state_.vx += ax_world * dt;
        state_.vy += ay_world * dt;
        state_.vz += az_world * dt;

        // Increase position uncertainty over time
        P_z_ += Q_z_ * dt;
    }
}

void FusionWorker::correct_dist_(const SensorMeasurement& meas) {
    if (const auto* dist_data = std::get_if<DistanceData>(&meas.data)) {
        if (dist_data->distance >= 0.0 && dist_data->variance > 0.0) {
            double R = dist_data->variance;
            double y = dist_data->distance - state_.z;
            double K = P_z_ / (P_z_ + R);
            
            state_.z += K * y;
            P_z_ *= (1.0 - K);
        }
    }
}

void FusionWorker::correct_cam_(const SensorMeasurement& meas) {
    if (const auto* cam_data = std::get_if<CameraData>(&meas.data)) {
        if (cam_data->width <= 0 || cam_data->height <= 0 || cam_data->variance <= 0.0) {
            return;
        }

        int center_x = cam_data->width / 2;
        int center_y = cam_data->height / 2;
        size_t center_idx = static_cast<size_t>(center_y * cam_data->width + center_x);

        // Bounds check to avoid memory crash
        if (cam_data->raw_pixels.size() <= center_idx) {
            return;
        }

        uint8_t center_pixel = cam_data->raw_pixels[center_idx];

        double R = cam_data->variance;
        double d_meas = (static_cast<double>(center_pixel) / 255.0) * Constants::MAX_RANGE;
        double y = d_meas - state_.z;
        double K = P_z_ / (P_z_ + R);

        state_.z += K * y;
        P_z_ *= (1.0 - K);
    }
}