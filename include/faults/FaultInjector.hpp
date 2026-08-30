// FaultInjector.hpp

#pragma once
#include "terrain/Grid.hpp"
#include "telemetry/Logger.hpp"
#include "mission/MissionControl.hpp"
#include <random>

class FaultInjector {
    private:
        Grid* grid_ptr_;
        Logger* logger_ptr_;
        MissionControl* mission_control_ptr_;

        std::mt19937 rng_;
        void trigger_rockslide_(size_t row, size_t col); // Triggers a rock slide on one cell
        void trigger_meteor_crash_(size_t row, size_t col, int radius); /* Triggers a meteor crash that changes the elevation 
                                                                          of cells within its radius */

    public:
        FaultInjector(Grid* grid_ptr, Logger* logger_ptr, MissionControl* mission_control_ptr);
        void inject_fault(size_t row, size_t col);
};