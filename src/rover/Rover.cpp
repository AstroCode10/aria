// Rover.cpp

#include "rover/Rover.hpp"
#include "constants/Constants.hpp"

#include <iostream>
#include <iomanip>
#include <variant>
#include <algorithm>

Rover::Rover(std::string name, std::string id, size_t step_count, Logger* logger_ptr) :
    name_(std::move(name)),
    id_(std::move(id)),
    step_count_(step_count),
    logger_ptr_(logger_ptr),
    battery_(360000.0, 360000.0, 0.90),
    active_subsystems_(Subsystem::Compute | Subsystem::IMU | Subsystem::Lidar | Subsystem::Camera | Subsystem::Motors),
    imu_sensor_("IMU-01"),
    spect_sensor_("SPECT-01"),
    cam_sensor_("CAM-01", 16, 0.01, 1.047),
    dist_sensor_("LiDAR-01"),
    imu_buffer_(10),
    cam_buffer_(10),
    dist_buffer_(10),
    spect_buffer_(10),
    fusion_worker_(imu_buffer_, dist_buffer_, cam_buffer_) {}

void Rover::connect_to_world(Grid* grid) {
    grid_ptr_ = grid;
    cam_sensor_.map_world(grid_ptr_);
    dist_sensor_.map_world(grid_ptr_);
}

void Rover::step(double x, double y, double yaw, double dt, uint64_t timestamp) {
    step_count_++;

    double current_draw_watts = calculate_active_power(active_subsystems_);
    battery_.update(dt, current_draw_watts, 0.0);

    logger_ptr_->log_telemetry(timestamp, x, y, current_draw_watts, battery_.get_soc());

    std::cout << "  Step " << std::setw(2) << step_count_ 
                  << " | Rover at (" << x << ", " << y << ")"
                  << " | Draw: " << std::fixed << std::setprecision(1) << current_draw_watts << "W"
                  << " | SoC: " << std::setprecision(4) << (battery_.get_soc() * 100.0) << "%\n" << std::flush;

    // Emergency low-power check
    if (battery_.is_depleted()) {
        std::cout << "  [CRITICAL] Mission Aborted: Battery completely depleted!\n" << std::flush;
    }

    else {
        dist_sensor_.update_pos(x, y, yaw);
        cam_sensor_.update_pos(x, y, yaw);

        // Read and push measurements to respective buffers
        logger_ptr_->log_event(timestamp, LogLevel::INFO, "SENSORS", "Reading sensors");

        std::cout << "Reading IMU...\n" << std::flush;
        SensorMeasurement imu_meas  = imu_sensor_.read_data();
        
        std::cout << "Reading Distance Sensor...\n" << std::flush;
        SensorMeasurement dist_meas = dist_sensor_.read_data();
        
        std::cout << "Reading Camera Sensor...\n" << std::flush;
        SensorMeasurement cam_meas = cam_sensor_.read_data();

        if (is_anomaly(cam_meas)) {
            // Take the reading and attach the timestamp
            MaterialType mat = grid_ptr_->get_material(static_cast<int>(x), static_cast<int>(y));
            spect_sensor_.set_target_material(mat);
            SensorMeasurement spect_meas = spect_sensor_.read_data();
            spect_meas.timestamp = timestamp;
            
            // Save it to the buffer so it isn't lost!
            spect_buffer_.push(spect_meas);

            if (const auto* spect_data = std::get_if<SpectrometerData>(&spect_meas.data)) {
                logger_ptr_->log_payload(timestamp, "SPECT-01", x, y, spect_data->wavelengths, spect_data->intensities);
            } else {
                logger_ptr_->log_event(timestamp, LogLevel::WARN, "SPECT", "Anomaly detected but payload missing");
            }

            std::cout << "  [SPECTROMETER] Reading taken at: ("<< x << ", " << y << ")\n";
        }

        imu_meas.timestamp  = timestamp;
        dist_meas.timestamp = timestamp;
        cam_meas.timestamp  = timestamp;

        imu_buffer_.push(imu_meas);
        dist_buffer_.push(dist_meas);
        cam_buffer_.push(cam_meas);

        logger_ptr_->log_event(timestamp, LogLevel::INFO, "FUSION", "Updating FusionWorker");
        std::cout << "  Updating FusionWorker...\n" << std::flush;
        fusion_worker_.update(timestamp);
    }
}

bool Rover::is_anomaly(SensorMeasurement& cam_meas) {
    const auto* cam_data = std::get_if<CameraData>(&cam_meas.data);
    if (!cam_data || cam_data->raw_pixels.empty()) {
        return false; 
    }

    const size_t WINDOW_SIZE = 4;
    const size_t total_pixels = cam_data->raw_pixels.size();

    if (total_pixels < WINDOW_SIZE) {
        return false;
    }

    // Store the variance of every single window in this frame
    std::vector<double> window_variances;
    window_variances.reserve(total_pixels - WINDOW_SIZE + 1);

    // Calculate variance for all segments
    for (size_t i = 0; i <= total_pixels - WINDOW_SIZE; ++i) {
        double sum = 0.0;
        for (size_t j = 0; j < WINDOW_SIZE; ++j) {
            sum += cam_data->raw_pixels[i + j];
        }
        double window_mean = sum / WINDOW_SIZE;

        double sq_diff_sum = 0.0;
        for (size_t j = 0; j < WINDOW_SIZE; ++j) {
            double diff = cam_data->raw_pixels[i + j] - window_mean;
            sq_diff_sum += diff * diff;
        }
        window_variances.push_back(sq_diff_sum / WINDOW_SIZE);
    }
    // We sort the array to easily find the median and the maximum
    std::sort(window_variances.begin(), window_variances.end());
    
    double median_variance = 0.0;
    size_t n = window_variances.size();
    if (n % 2 == 0) {
        median_variance = (window_variances[n / 2 - 1] + window_variances[n / 2]) / 2.0;
    } else {
        median_variance = window_variances[n / 2];
    }

    // Prevent threshold from collapsing to zero if the ground is perfectly flat
    if (median_variance < 1.0) {
        median_variance = 1.0; 
    }

    // 5.42 is the Chi-Square critical value multiplier for 99.9% confidence with a window of 4
    double dynamic_threshold = median_variance * 5.42;

    // Hard minimum threshold (safety net) to prevent micro-jitters from triggering an alarm
    // on incredibly smooth terrain where the median variance is near 0.
    if (dynamic_threshold < 20.0) {
        dynamic_threshold = 20.0;
    }

    // Because we sorted the vector earlier, the last element is our maximum variance
    double max_variance = window_variances.back();

     std::cout << "[DEBUG] Median Noise: " << median_variance 
               << " | Dynamic Threshold: " << dynamic_threshold 
               << " | Max Variance: " << max_variance << "\n";

    return max_variance > dynamic_threshold;
}

IMUSensor& Rover::get_imu_sensor() { return imu_sensor_; }
SpectrometerSensor& Rover::get_spect_sensor() { return spect_sensor_; }
CameraSensor& Rover::get_cam_sensor() { return cam_sensor_; }
DistanceSensor& Rover::get_dist_sensor() { return dist_sensor_; }

SensorBuffer& Rover::get_imu_buffer() { return imu_buffer_; }
SensorBuffer& Rover::get_spect_buffer() { return spect_buffer_; }
SensorBuffer& Rover::get_cam_buffer() { return cam_buffer_; }
SensorBuffer& Rover::get_dist_buffer() { return dist_buffer_; }

FusionWorker& Rover::get_fusion_worker() { return fusion_worker_; }
BatteryModel& Rover::get_battery() { return battery_; }