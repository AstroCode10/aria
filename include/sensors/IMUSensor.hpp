// IMUSensor.hpp

#include "Sensor.hpp"
#pragma once
#include <random>

class IMUSensor : public Sensor {
    private:
        mutable std::mt19937 rng_;
        mutable std::normal_distribution<double> accel_noise_;
        mutable std::normal_distribution<double> gyro_noise_;
        
        double pitch_;
        double roll_;
        double yaw_rate;
    
    public:
        static constexpr double MARS_GRAVITY = 3.71; // Mars gravity in m/s^2
        explicit IMUSensor(const std::string& id);

        // Override the read_data function to provide IMU-specific data
        const SensorMeasurement read_data() const override;

        // Allows updating the rover's physical tilt/motion state
        void set_state(double pitch_rad, double roll_rad, double yaw_rate_rad_s);
};