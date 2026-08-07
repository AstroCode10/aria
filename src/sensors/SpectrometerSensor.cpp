// SpectrometerSensor.cpp

#include "sensors/SpectrometerSensor.hpp"
#include <cmath>
#include <algorithm>
#include <chrono>

SpectrometerSensor::SpectrometerSensor(const std::string& id) :
      Sensor("Spectrometer", id),
      rng_(std::random_device{}()), 
      thermal_noise_(0.0, 0.15) {}

double SpectrometerSensor::gaussian_peak(double lambda, double center, double amplitude, double width) const {
    return amplitude * std::exp(-0.5 * std::pow((lambda - center) / width, 2));
}

void SpectrometerSensor::set_target_material(MaterialType material) {
    current_material_ = material;
}

const SensorMeasurement SpectrometerSensor::read_data() const {
    
    // Simulate reading spectral data based on the current material
    SensorMeasurement measurement;
    auto now = std::chrono::system_clock::now();
    measurement.timestamp = static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()).count()
    );

    SpectrometerData data;

    // Simulated spectral data (wavelengths in nm)
    for (double lambda = 400.0; lambda <= 800.0; lambda += 5.0) {
        double intensity = 5.0;

        switch (current_material_) {
            case MaterialType::HEMATITE:
                intensity += gaussian_peak(lambda, 540.0, 80.0, 15.0); // Primary Iron Peak
                intensity += gaussian_peak(lambda, 650.0, 50.0, 20.0); // Secondary Oxide Peak
                break;

            case MaterialType::BASALT_ROCK:
                intensity += gaussian_peak(lambda, 480.0, 70.0, 10.0); // Magnesium Peak
                intensity += gaussian_peak(lambda, 710.0, 40.0, 25.0); // Pyroxene Peak
                break;

            case MaterialType::QUARTZ_SILICA:
                intensity += gaussian_peak(lambda, 600.0, 90.0, 12.0); // Silicon Peak
                break;

            case MaterialType::REGOLITH_DUST:
            default:
                intensity += gaussian_peak(lambda, 520.0, 15.0, 40.0); // Dull dust bump
                break;
        }

        // Add thermal noise
        double noisy_intensity = std::max(0.0, intensity + thermal_noise_(rng_));
        data.wavelengths.push_back(lambda);
        data.intensities.push_back(noisy_intensity);
    }

    measurement.valid = true;
    measurement.data = data;
    return measurement;
}