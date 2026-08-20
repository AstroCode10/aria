// CameraSensor.cpp

#include "sensors/CameraSensor.hpp"
#include "constants/Constants.hpp"
#include <cmath>
#include <algorithm>
#include <chrono>

CameraSensor::CameraSensor(const std::string& id, int pixel_res, double stereo_error_coeff, double fov) 
    : Sensor("NavCam", id),  rng_(std::random_device{}()), pixel_res_(pixel_res), 
      stereo_error_coeff_(stereo_error_coeff), fov_(fov) {}

void CameraSensor::map_world(const Grid* grid) {
    world_grid_ = grid; // Safe non-owning assignment
}

void CameraSensor::update_pos(double x, double y, double yaw) {
    curr_x_ = x;
    curr_y_ = y;
    curr_yaw_ = yaw;
}

double CameraSensor::noisy_dist(double true_dist) const {
    double std_dev = stereo_error_coeff_ * std::pow(true_dist, 2);
    var_ = std::pow(std_dev, 2);
    double noisy_dist = true_dist + distance_noise_(rng_) * std_dev;

    return std::max(0.0, noisy_dist);
}

double CameraSensor::cast_ray(double grid_x, double grid_y, double yaw) const {
    double step_size = 0.10; // 10 cm ray step resolution
    double curr_dist = 0.0; 

    while (curr_dist < Constants::MAX_RANGE) {
        double x = grid_x + curr_dist * std::cos(yaw);
        double y = grid_y + curr_dist * std::sin(yaw);

        // Out of Bounds Check
        if (x < 0 || x >= world_grid_->get_width() || y < 0 || y >= world_grid_->get_height()) {
            return noisy_dist(curr_dist); 
        }

        // Obstacle Hazard Check
        size_t cell_x = static_cast<size_t>(std::floor(x));
        size_t cell_y = static_cast<size_t>(std::floor(y));

        if (world_grid_->is_hazard(cell_y, cell_x)) {
            return noisy_dist(curr_dist); 
        }

        curr_dist += step_size;
    }

    return Constants::MAX_RANGE; // No obstacle detected within max range
}

const SensorMeasurement CameraSensor::read_data() const {
    SensorMeasurement measurement;
    
    // Null Pointer Guard
    if (world_grid_ == nullptr) {
        measurement.valid = false;
        return measurement;
    }

    auto now = std::chrono::system_clock::now();
    measurement.timestamp = static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()).count()
    );

    CameraData data;
    data.width = pixel_res_;
    data.height = 1;
    data.channels = 1;

    double start_angle = curr_yaw_ - (fov_ / 2); // Start angle is left-most edge of the symmetrical FOV
    double angle_step = fov_ / (pixel_res_ - 1); // Divided by pixel resolution - 1 to ensure camera sweeps across entire field

    // Sweep across the FOV
    for (size_t col = 0; col < static_cast<size_t>(pixel_res_); col++) {
        double curr_angle = start_angle + (col * angle_step);
        double depth = cast_ray(curr_x_, curr_y_, curr_angle);
        
        double normalized = std::min(1.0, depth / Constants::MAX_RANGE);
        uint8_t pixel_byte = static_cast<uint8_t>(normalized * 255.0);

        data.raw_pixels.push_back(pixel_byte);
    }

    data.variance = var_;
    measurement.data = data;
    measurement.valid = true;

    return measurement;
}