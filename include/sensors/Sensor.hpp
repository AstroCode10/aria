// Sensor.hpp

#pragma once

#include "SensorData.hpp"

#include <iostream>


class Sensor {
    private:
        std::string type_;
        std::string id_;
        bool status_; // true if the sensor is active, false otherwise
    
    public:
        Sensor(const std::string& type, const std::string& id, bool status = true);

        // Pure virtual function to read sensor data
        virtual const SensorMeasurement read_data() const = 0; 
        
        // Getters for type, ID, and status
        const std::string& get_type() const;
        const std::string& get_id() const;
        bool get_status() const;

        virtual ~Sensor() = default; // Default destructor
};