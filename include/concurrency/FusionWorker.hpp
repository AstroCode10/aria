// FusionWorker.hpp

#pragma once
#include "SensorBuffer.hpp"
#include <cstdint>
#include <mutex>

struct RoverState {
    double x{0.0}, y{0.0}, z{0.0};            // Position in world space (meters)
    double vx{0.0}, vy{0.0}, vz{0.0};        // Linear velocity (m/s)
    double pitch{0.0}, roll{0.0}, yaw{0.0}; // Orientation angles (radians)
    uint64_t timestamp{0};                 // Timestamp of state estimate (ms)
};

class FusionWorker {
    private:
        const SensorBuffer& imu_buffer_;
        const SensorBuffer& dist_buffer_;
        const SensorBuffer& cam_buffer_;

        double P_z_;
        double Q_z_;

        RoverState state_;
        mutable std::mutex mutex_;

        void predict_(double dt);
        void correct_dist_(const SensorMeasurement& meas);
        void correct_cam_(const SensorMeasurement& meas);

    public:
        explicit FusionWorker(const SensorBuffer& imu_buffer, const SensorBuffer& dist_buffer, const SensorBuffer& cam_buffer);
        
        void update(uint64_t curr_timestamp); // Single public driver method to process telemetry up to current_timestamp
        [[nodiscard]] RoverState get_state() const; /* [[nodiscard]] throws a compiler error if return value is unassigned
                                                       to a variable */ 
};