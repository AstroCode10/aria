// DistanceSensor.cpp

#include "sensors/DistanceSensor.hpp"

DistanceSensor::DistanceSensor(const std::string& id) : 
    Sensor("Distance", id),
    distance_(0.0),
    rng_(std::random_device{}()), 
    timing_noise_(0.0, 0.05) {}

