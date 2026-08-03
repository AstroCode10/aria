// Sensor.cpp

#include "sensors/Sensor.hpp"
#include <iostream>

Sensor::Sensor(const std::string& type_, const std::string& id_, bool status_) : type_(type_), id_(id_), status_(status_) {}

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