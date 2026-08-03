// IMUSensor.hpp

#include "Sensor.hpp"
#pragma once
#include <random>

class IMUSensor : public Sensor {
    private:
        std::mt19937 rng_;
        std::normal_distribution<double> accel_noise_;
        std::normal_distribution<double> gyro_noise_;
        double pitch_;
    
    public:
        IMUSensor(const std::string& id, bool status = true);

        // Override the read_data function to provide IMU-specific data
        const SensorMeasurement read_data() const override;

        // Allows updating the rover's physical tilt/motion state
        void set_state(double pitch_rad);
};