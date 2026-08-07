// DistanceSensor.hpp

#pragma once

#include "sensors/Sensor.hpp"
#include "terrain/Grid.hpp"
#include <random>

class DistanceSensor : public Sensor {
private:
    // Non-owning pointer to the global grid map
    const Grid* world_grid_{nullptr}; 

    double curr_x_{0.0};
    double curr_y_{0.0};
    double curr_yaw_{0.0};

    // Marked mutable so RNG state can mutate inside const read_data()
    mutable std::mt19937 rng_;
    mutable std::normal_distribution<double> timing_noise_;

    // Simulates Time-of-Flight (ToF) clock jitter
    double sim_tof_jitter(double true_dist) const;

    // Raymarching algorithm
    double cast_ray(double grid_x, double grid_y, double yaw, const Grid& grid) const;

public:
    explicit DistanceSensor(const std::string& id);

    // Binds the sensor to the physical world map
    void map_world(const Grid* grid);

    // Updates physical pose
    void update_pos(double x, double y, double yaw);

    // Polymorphic sensor read override
    const SensorMeasurement read_data() const override;
};