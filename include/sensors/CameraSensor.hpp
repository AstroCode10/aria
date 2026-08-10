// CameraSensor.hpp

#pragma once

#include "Sensor.hpp"
#include "terrain/Grid.hpp"
#include <random>

class CameraSensor : public Sensor {
    private:
        // Non-owning pointer to the global grid map
        const Grid* world_grid_{nullptr}; 

        double curr_x_{0.0};
        double curr_y_{0.0};
        double curr_yaw_{0.0};

        constexpr static double MAX_RANGE_{15.0}; // 15 meters max reach

        // Marked mutable so RNG state can mutate inside const read_data()
        mutable std::mt19937 rng_;
        mutable std::normal_distribution<double> distance_noise_;

        size_t pixel_res_; // Pixel resolution of the camera sensor
        double stereo_error_coeff_; // Coefficient for stereo error simulation
        double fov_; // Field of View in radians

        double noisy_dist(double true_dist) const; // Distance measurement jitter 
        double cast_ray(double grid_x, double grid_y, double yaw) const; // Raymarching algorithm

    public:
        explicit CameraSensor(const std::string& id, int pixel_res, double stereo_error_coeff, double fov);

        void map_world(const Grid* grid); // Binds the sensor to the physical world map
        void update_pos(double x, double y, double yaw);  // Updates physical position

        // Override the read_data function to return camera data
        const SensorMeasurement read_data() const override;
};