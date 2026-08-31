// Rover.cpp

#include "rover/Rover.hpp"

#include "constants/Constants.hpp"
#include "mission/MissionControl.hpp"

#include <algorithm>
#include <iostream>
#include <utility>
#include <variant>
#include <vector>

Rover::Rover(std::string name, std::string id, size_t step_count, Logger* logger_ptr)
    : name_(std::move(name)),
      id_(std::move(id)),
      step_count_(step_count),
      logger_ptr_(logger_ptr),
      battery_(360000.0, 360000.0, 0.90),
      active_subsystems_( Subsystem::Compute | Subsystem::IMU | Subsystem::Lidar | Subsystem::Camera | Subsystem::Motors),
      imu_sensor_("IMU-01"),
      spect_sensor_("SPECT-01"),
      cam_sensor_("CAM-01", 16, 0.01, 1.047),
      dist_sensor_("LiDAR-01"),
      imu_buffer_(10),
      cam_buffer_(10),
      dist_buffer_(10),
      spect_buffer_(10),
      fusion_worker_(imu_buffer_, dist_buffer_, cam_buffer_) {}

void Rover::set_mission_control(MissionControl* mission_control_ptr) {
    mission_control_ptr_ = mission_control_ptr;
}

void Rover::connect_to_world(Grid* grid) {
    grid_ptr_ = grid;

    if (grid_ptr_ == nullptr) {
        return;
    }

    cam_sensor_.map_world(grid_ptr_);
    dist_sensor_.map_world(grid_ptr_);
}

void Rover::step(double x, double y, double yaw, double dt, uint64_t timestamp) {
    ++step_count_;

    const double current_draw_watts = calculate_active_power(active_subsystems_);
    battery_.update(dt, current_draw_watts, 0.0);

    if (logger_ptr_ != nullptr) {
        logger_ptr_->log_telemetry(timestamp, x, y, current_draw_watts, battery_.get_soc());
    }

    dist_sensor_.update_pos(x, y, yaw);
    cam_sensor_.update_pos(x, y, yaw);

    // Read, log and buffer the standard telemetry payloads.
    SensorMeasurement imu_meas = imu_sensor_.read_data();
    SensorMeasurement dist_meas = dist_sensor_.read_data();
    SensorMeasurement cam_meas = cam_sensor_.read_data();

    imu_meas.timestamp = timestamp;
    dist_meas.timestamp = timestamp;
    cam_meas.timestamp = timestamp;

    if (logger_ptr_ != nullptr) {
        logger_ptr_->log_payload(timestamp, imu_sensor_.get_id(), x, y, imu_meas);
        logger_ptr_->log_payload(timestamp, dist_sensor_.get_id(), x, y, dist_meas);
        logger_ptr_->log_payload(timestamp, cam_sensor_.get_id(), x, y, cam_meas);
    }

    if (mission_control_ptr_ != nullptr) {
        mission_control_ptr_->add_to_readings(imu_sensor_.get_id());
        mission_control_ptr_->add_to_readings(dist_sensor_.get_id());
        mission_control_ptr_->add_to_readings(cam_sensor_.get_id());
    }

    // Trigger the science payload only when the camera reports an anomaly.
    if (grid_ptr_ != nullptr && is_anomaly(cam_meas)) {
        // The sparse science-material map uses world (x, y) coordinates.
        const MaterialType material = grid_ptr_->get_material(
            static_cast<int>(x),
            static_cast<int>(y)
        );

        spect_sensor_.set_target_material(material);

        SensorMeasurement spect_meas = spect_sensor_.read_data();
        spect_meas.timestamp = timestamp;

        spect_buffer_.push(spect_meas);

        if (logger_ptr_ != nullptr) {
            logger_ptr_->log_payload(timestamp, spect_sensor_.get_id(), x, y, cam_meas);
        }

        if (mission_control_ptr_ != nullptr) {
            mission_control_ptr_->add_to_readings(
                spect_sensor_.get_id()
            );
        }
    }

    imu_buffer_.push(imu_meas);
    dist_buffer_.push(dist_meas);
    cam_buffer_.push(cam_meas);

    if (logger_ptr_ != nullptr) {
        logger_ptr_->log_event(timestamp, LogLevel::INFO, "FUSION", "Updating FusionWorker");
    }

    fusion_worker_.update(timestamp);
}

bool Rover::is_anomaly(SensorMeasurement& cam_meas) {
    const auto* cam_data = std::get_if<CameraData>(&cam_meas.data);

    if (cam_data == nullptr || cam_data->raw_pixels.empty()) {
        return false;
    }

    const size_t total_pixels = cam_data->raw_pixels.size();

    if (total_pixels < Constants::WINDOW_SIZE) {
        return false;
    }

    std::vector<double> window_variances;
    window_variances.reserve(
        total_pixels - Constants::WINDOW_SIZE + 1
    );

    for (size_t i = 0; i <= total_pixels - Constants::WINDOW_SIZE; i++) {

        double sum = 0.0;

        for (size_t j = 0; j < Constants::WINDOW_SIZE; j++) {
            sum += cam_data->raw_pixels[i + j];
        }

        const double window_mean = sum / static_cast<double>(Constants::WINDOW_SIZE);

        double sq_diff_sum = 0.0;

        for (size_t j = 0; j < Constants::WINDOW_SIZE; j++) {
            const double diff = cam_data->raw_pixels[i + j] - window_mean;
            sq_diff_sum += diff * diff;
        }

        window_variances.push_back(sq_diff_sum / static_cast<double>(Constants::WINDOW_SIZE));
    }

    std::sort(window_variances.begin(), window_variances.end());

    const size_t n = window_variances.size();
    double median_variance = 0.0;

    if (n % 2 == 0) {
        median_variance =
            (window_variances[n / 2 - 1] +
             window_variances[n / 2]) /
            2.0;
    } 
    
    else {
        median_variance = window_variances[n / 2];
    }

    if (median_variance < 1.0) {
        median_variance = 1.0;
    }

    // 5.42: chi-square-derived multiplier used by the existing detector.
    double dynamic_threshold = median_variance * 5.42;

    if (dynamic_threshold < 20.0) {
        dynamic_threshold = 20.0;
    }

    const double max_variance = window_variances.back();

    std::cout << "[DEBUG] Median Noise: " << median_variance<< " | Dynamic Threshold: " << dynamic_threshold
              << " | Max Variance: " << max_variance << "\n";

    return max_variance > dynamic_threshold;
}

IMUSensor& Rover::get_imu_sensor() {
    return imu_sensor_;
}

SpectrometerSensor& Rover::get_spect_sensor() {
    return spect_sensor_;
}

CameraSensor& Rover::get_cam_sensor() {
    return cam_sensor_;
}

DistanceSensor& Rover::get_dist_sensor() {
    return dist_sensor_;
}

SensorBuffer& Rover::get_imu_buffer() {
    return imu_buffer_;
}

SensorBuffer& Rover::get_spect_buffer() {
    return spect_buffer_;
}

SensorBuffer& Rover::get_cam_buffer() {
    return cam_buffer_;
}

SensorBuffer& Rover::get_dist_buffer() {
    return dist_buffer_;
}

FusionWorker& Rover::get_fusion_worker() {
    return fusion_worker_;
}

BatteryModel& Rover::get_battery() {
    return battery_;
}
