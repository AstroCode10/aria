// BatteryModel.cpp

#include "rover/BatteryModel.hpp"
#include <algorithm>

BatteryModel::BatteryModel(double max_capacity, double curr_capacity, double charging_efficiency)
    : max_capacity_(max_capacity), 
      curr_capacity_(std::clamp(curr_capacity, 0.0, max_capacity)), 
      charging_efficiency_(charging_efficiency) {}

void BatteryModel::update(double dt, double active_power_draw, double power_generated) {
    if (dt <= 0.0) return;
    
    double net_power = power_generated * charging_efficiency_ - active_power_draw; // Calculate net power in Watts
    double energy_delta = net_power * dt; // Integrate power over time to get energy change

    curr_capacity_ = std::clamp(curr_capacity_ + energy_delta, 0.0, max_capacity_); // Update capacity
}

double BatteryModel::get_soc() const {
    if (max_capacity_ <= 0.0) return 0.0;
    return curr_capacity_ / max_capacity_;
}

double BatteryModel::get_curr_energy() const {
    return curr_capacity_;
}   

double BatteryModel::get_max_capacity() const {
    return max_capacity_;
}   

bool BatteryModel::is_depleted() const {
    return curr_capacity_ <= 0.0;
}            