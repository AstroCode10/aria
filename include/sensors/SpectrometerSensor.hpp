// SpectrometerSensor.hpp

#pragma once
#include "Sensor.hpp"
#include "materials/MaterialType.hpp"
#include <random>

class SpectrometerSensor : public Sensor {
    private:
        MaterialType current_material_{MaterialType::REGOLITH_DUST};
        mutable std::mt19937 rng_;
        mutable std::normal_distribution<double> thermal_noise_;

        // Helper method to compute Gaussian spectral peak intensity
        double gaussian_peak(double lambda, double center, double amplitude, double width) const;


    public:
        explicit SpectrometerSensor(const std::string& id);

        // Allows updating the target material for the spectrometer
        void set_target_material(MaterialType material);

        // Override the read_data function to provide spectrometer-specific data
        const SensorMeasurement read_data() const override;
};