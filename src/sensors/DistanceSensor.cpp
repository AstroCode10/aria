// DistanceSensor.cpp

#include "sensors/DistanceSensor.hpp"
#include "sensors/SensorData.hpp"
#include <cmath>
#include <chrono>
#include <algorithm>

DistanceSensor::DistanceSensor(const std::string& id)
    : Sensor("LiDAR", id),
      rng_(std::random_device{}()), 
      timing_noise_(0.0, 1e-10) {} // 100 picoseconds noise (~1.5 cm distance error)

void DistanceSensor::map_world(const Grid* grid) {
    world_grid_ = grid; // Safe non-owning assignment
}

void DistanceSensor::update_pos(double x, double y, double yaw) {
    curr_x_ = x;
    curr_y_ = y;
    curr_yaw_ = yaw;
}

double DistanceSensor::sim_tof_jitter(double true_dist) const {
    constexpr double C = 299792458.0; // Speed of light (m/s)
    double time_of_flight = (2.0 * true_dist) / C; 
    double jittered_time = time_of_flight + timing_noise_(rng_);
    
    return std::max(0.0, (jittered_time * C) / 2.0);
}

double DistanceSensor::cast_ray(double grid_x, double grid_y, double yaw, const Grid& grid) const {
    double step_size = 0.05; // 5 cm ray step resolution
    double max_dist = 10.0;  // 10 meters max reach
    double curr_dist = 0.0; 

    while (curr_dist < max_dist) {
        double x = grid_x + curr_dist * std::cos(yaw);
        double y = grid_y + curr_dist * std::sin(yaw);

        // Out of Bounds Check
        if (x < 0 || x >= grid.get_width() || y < 0 || y >= grid.get_height()) {
            return sim_tof_jitter(curr_dist); 
        }

        // Obstacle Hazard Check
        size_t cell_x = static_cast<size_t>(std::floor(x));
        size_t cell_y = static_cast<size_t>(std::floor(y));

        if (grid.is_hazard(cell_y, cell_x)) {
            return sim_tof_jitter(curr_dist); 
        }

        curr_dist += step_size;
    }

    return max_dist;
}

const SensorMeasurement DistanceSensor::read_data() const {
    SensorMeasurement measurement;
    
    auto now = std::chrono::system_clock::now();
    measurement.timestamp = static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()).count()
    );

    // Null Pointer Guard
    if (world_grid_ == nullptr) {
        measurement.valid = false;
        return measurement;
    }

    DistanceData data;
    data.distance = cast_ray(curr_x_, curr_y_, curr_yaw_, *world_grid_);

    measurement.data = data;
    measurement.valid = true;
    return measurement;
}