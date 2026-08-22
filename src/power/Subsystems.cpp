// Subsystems.cpp

#include "power/Subsystems.hpp"

Subsystem operator|(Subsystem a, Subsystem b) {
    return static_cast<Subsystem>(static_cast<uint8_t>(a) | static_cast<uint8_t>(b)); 
}

bool has_subsystem(Subsystem active_mask, Subsystem target) {
    return (static_cast<uint8_t>(active_mask) & static_cast<uint8_t>(target)) != 0;
}

double calculate_active_power(Subsystem active_subsystems) {
    double total_power = 2.0;

    if (has_subsystem(active_subsystems, Subsystem::IMU))     total_power += 0.2;
    if (has_subsystem(active_subsystems, Subsystem::Camera))  total_power += 1.5;
    if (has_subsystem(active_subsystems, Subsystem::Lidar))   total_power += 3.5;
    if (has_subsystem(active_subsystems, Subsystem::Motors))  total_power += 35.0;
    if (has_subsystem(active_subsystems, Subsystem::Compute)) total_power += 10.0;

    return total_power;
}