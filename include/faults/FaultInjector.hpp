// FaultInjector.hpp

#pragma once
#include "terrain/Grid.hpp"
#include <random>

class FaultInjector {
    private:
        Grid* grid_ptr_;
        std::mt19937 rng_;

    public:
        FaultInjector(Grid* grid_ptr);
        
        void trigger_rockslide(size_t row, size_t col); // Triggers a rock slide on one cell
        void trigger_meteor_crash(size_t row, size_t col, int radius); /* Triggers a meteor crash that changes the elevation 
                                                                          of cells within its radius */
};