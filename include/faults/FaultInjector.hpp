// FaultInjector.hpp

#pragma once

#include <cstddef>
#include <random>

class Grid;
class Logger;
class MissionControl;

class FaultInjector {
    private:
        Grid* grid_ptr_{nullptr};
        Logger* logger_ptr_{nullptr};
        MissionControl* mission_control_ptr_{nullptr};

        std::mt19937 rng_;

        void trigger_rockslide_(size_t row, size_t col);
        void trigger_meteor_crash_(size_t row, size_t col, int radius);

    public:
        FaultInjector(Grid* grid_ptr, Logger* logger_ptr, MissionControl* mission_control_ptr);

        void inject_fault(size_t row, size_t col);
};
