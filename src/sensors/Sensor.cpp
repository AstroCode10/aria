// Sensor.cpp

#include "sensors/Sensor.hpp"
#include <iostream>

Sensor::Sensor(const std::string& type, const std::string& id, bool status) : type_(type), id_(id), status_(status) {}

// Getter for type
const std::string& Sensor::get_type() const {
    return type_;
}

// Getter for ID
const std::string& Sensor::get_id() const {
    return id_ ;
}

// Getter for status
bool Sensor::get_status() const {
    return status_;
}