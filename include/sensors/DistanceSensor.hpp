// DistanceSensor.hpp

#pragma once

#include "Sensor.hpp"
#include "terrain/Grid.hpp"
#include <random>

class DistanceSensor : public Sensor {
private:
    // Non-owning pointer to the global grid map
    const Grid* world_grid_{nullptr}; 

    double curr_x_{0.0};
    double curr_y_{0.0};
    double curr_yaw_{0.0};
    double sigma_t_{0.0};
    double var_{0.0};

    constexpr static double MAX_DIST_{10.0}; // 10 meters max reach
    constexpr static double C = 299792458.0; // Speed of light (m/s)

    // Marked mutable so RNG state can mutate inside const read_data()
    mutable std::mt19937 rng_;
    mutable std::normal_distribution<double> timing_noise_;

    // Simulates Time-of-Flight (ToF) clock jitter
    double tof_jitter(double true_dist) const;

    // Raymarching algorithm
    double cast_ray(double grid_x, double grid_y, double yaw) const;

public:
    explicit DistanceSensor(const std::string& id);

    void map_world(const Grid* grid); // Binds the sensor to the physical world map
    void update_pos(double x, double y, double yaw);  // Updates physical position
    void cal_var(); // Calculates variance of time jitter

    // Polymorphic sensor read override
    const SensorMeasurement read_data() const override;
};