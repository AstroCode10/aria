// Subsystems.hpp

#pragma once
#include <cstdint>

enum class Subsystem : uint8_t {
    None     = 0,
    IMU      = 1 << 0, // 0000 0001
    Camera   = 1 << 1, // 0000 0010
    Lidar    = 1 << 2, // 0000 0100
    Motors   = 1 << 3, // 0000 1000
    Compute  = 1 << 4  // 0001 0000
};

// Operator overload for bitwise OR
Subsystem operator|(Subsystem a, Subsystem b);

// Helper to check if a subsystem is active
bool has_subsystem(Subsystem active_mask, Subsystem target);

// Helper to sum active loads based on the bitmask
double calculate_active_power(Subsystem active_subsystems);