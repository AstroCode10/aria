// DistanceSensor.hpp

#pragma once
#include "Sensor.hpp"
#include <random>

class DistanceSensor : public Sensor {
    private:
        double distance_; // Distance measurement in meters
        std::mt19937 rng_;
        std::normal_distribution<double> timing_noise_;

    public:
        DistanceSensor(const std::string& id);

        // Override the read_data function to return distance measurement
        const SensorMeasurement read_data() const override;

        // Getter for distance
        double get_distance() const;
};