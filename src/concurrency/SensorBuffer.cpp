// SensorBuffer.cpp

#include "concurrency/SensorBuffer.hpp"
#include <algorithm>

SensorBuffer::SensorBuffer(size_t capacity) : capacity_(capacity) {}

void SensorBuffer::push(const SensorMeasurement& measurement) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Maintain maximum capacity by dropping the oldest element
    if (buffer_.size() >= capacity_) {
        buffer_.pop_front();
    }
    buffer_.push_back(measurement);
}

void SensorBuffer::clear() {
    std::lock_guard<std::mutex> lock(mutex_);
    buffer_.clear();
}

std::optional<SensorMeasurement> SensorBuffer::get_latest() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (buffer_.empty()) {
        return std::nullopt;
    }

    return buffer_.back();
}

std::vector<SensorMeasurement> SensorBuffer::get_n_most_recent(size_t n) const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (buffer_.empty()) {
        return {};
    }

    size_t items_to_copy = std::min(n, buffer_.size());

    // Creating deep copy of required subarray
    return {buffer_.rbegin(), buffer_.rbegin() + items_to_copy};
}

size_t SensorBuffer::size() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    return buffer_.size();
}

bool SensorBuffer::empty() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    return buffer_.empty();
}

size_t SensorBuffer::capacity() const {
    
    return capacity_;
}