// Rover.hpp

#pragma once

#include "BatteryModel.hpp"
#include "power/Subsystems.hpp"
#include "sensors/IMUSensor.hpp"
#include "sensors/SpectrometerSensor.hpp"
#include "sensors/CameraSensor.hpp"
#include "sensors/DistanceSensor.hpp"
#include "concurrency/SensorBuffer.hpp"
#include "concurrency/FusionWorker.hpp"
#include "terrain/Grid.hpp"
#include "telemetry/Logger.hpp"

#include <iostream>
#include <cstdint>

class Rover {
    private:
        // Rover Details
        std::string name_;
        std::string id_;
        size_t step_count_;

        // Pointer to logger
        Logger* logger_ptr_{nullptr};

        // Power System
        BatteryModel battery_;
        Subsystem active_subsystems_;

        // Sensors
        IMUSensor imu_sensor_;
        SpectrometerSensor spect_sensor_;
        CameraSensor cam_sensor_;
        DistanceSensor dist_sensor_;

        // Buffers and concurrent usage
        SensorBuffer imu_buffer_;
        SensorBuffer cam_buffer_;
        SensorBuffer dist_buffer_;
        SensorBuffer spect_buffer_;

        FusionWorker fusion_worker_;

        // Pointer to grid
        Grid* grid_ptr_{nullptr};
        

    public:
        Rover(std::string name, std::string id, size_t step_count, Logger* logger_ptr);

        void connect_to_world(Grid* grid);
        void step(double x, double y, double yaw, double dt, uint64_t timestamp);
        void sample_spectrometer(uint64_t timestamp);
        bool is_anomaly(SensorMeasurement& cam_meas);

        IMUSensor& get_imu_sensor();
        SpectrometerSensor& get_spect_sensor();
        CameraSensor& get_cam_sensor();
        DistanceSensor& get_dist_sensor();

        SensorBuffer& get_imu_buffer();
        SensorBuffer& get_spect_buffer();
        SensorBuffer& get_cam_buffer();
        SensorBuffer& get_dist_buffer();

        FusionWorker& get_fusion_worker();
        BatteryModel& get_battery();
};