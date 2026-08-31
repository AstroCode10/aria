// BatteryModel.hpp

#pragma once

class BatteryModel {
    private:
        double max_capacity_; // Maximum capacity of battery in Joules
        double curr_capacity_; // Current capacity of battery in Joules
        double charging_efficiency_; // Transfer efficiency

    public:
        explicit BatteryModel(double max_capacity, double curr_capacity, double charging_efficiency);

        // Integrates energy change over dt seconds
        void update(double dt, double active_power_draw, double power_generated = 0.0); // Power draw and power generated in Watts
        
        
        // Getters for rover state decision-making
        [[nodiscard]] double get_soc() const;                // State of Charge (0.0 to 1.0)
        [[nodiscard]] double get_curr_capacity() const;     // Current energy remaining
        [[nodiscard]] double get_max_capacity() const;      // Total capacity
        [[nodiscard]] bool is_depleted() const;             // Emergency check (SoC == 0)
};