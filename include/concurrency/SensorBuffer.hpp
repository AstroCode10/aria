// SensorBuffer.hpp

#pragma once
#include "sensors/SensorData.hpp"
#include <optional>
#include <deque>
#include <mutex>
#include <vector>

// Thread-safe circular buffer for holding recent sensor measurements
class SensorBuffer {
    private:
        std::deque<SensorMeasurement> buffer_;
        size_t capacity_;
        mutable std::mutex mutex_;
    
    public:
        explicit SensorBuffer(size_t capacity = 50);
        
        // Add a new measurement, dropping the oldest if full
        void push(const SensorMeasurement& measurement);

        // Clear all measurements from the buffer
        void clear();

        // Fetch the most recent measurement if available
        std::optional<SensorMeasurement> get_latest() const;

        // Retrieve the N most recent measurements (newest first)
        std::vector<SensorMeasurement> get_n_most_recent(size_t n) const;
        
        size_t size() const;
        bool empty() const;
        size_t capacity() const;
};