// Rover.cpp

#include "rover/Rover.hpp"
#include "constants/Constants.hpp"

#include <iostream>
#include <iomanip>
#include <variant>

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

bool Rover::is_anomaly(SensorMeasurement& cam_meas){
    const auto* cam_data = std::get_if<CameraData>(&cam_meas.data);
    if (!cam_data || cam_data->raw_pixels.empty()) {
        return false; 
    }

    double sum = 0.0;

    for (uint8_t pixel : cam_data->raw_pixels) {
        sum += pixel;
    }
    double step_mean = sum / cam_data->raw_pixels.size();

    // 2. Compute Z-score relative to regolith baseline
    double z_score = std::abs(step_mean - Constants::REGOLISH_DUST_MEAN) / Constants::REGOLITH_DUST_STD_DEV ;

    // 3. Trigger science payload if 3-sigma threshold is breached
    return z_score > 3.0;
}

SensorBuffer& Rover::get_imu_buffer() { return imu_buffer_; }
SensorBuffer& Rover::get_spect_buffer() { return spect_buffer_; }
FusionWorker& Rover::get_fusion_worker() { return fusion_worker_; }
BatteryModel& Rover::get_battery() { return battery_; }