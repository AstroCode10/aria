// SpectrometerSensor.hpp

#include "Sensor.hpp"
#pragma once

class SpectrometerSensor : public Sensor {
    public:
        SpectrometerSensor(const std::string& id, bool status = true);

        // Override the read_data function to provide spectrometer-specific data
        const SensorMeasurement read_data() const override;

        // Allows updating the target material for the spectrometer
        void set_target_material(int material_id);
};