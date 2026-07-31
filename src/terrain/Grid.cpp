// Grid.cpp

#include "Grid.hpp"
#include <iostream>
#include <random>

// Constructor
Grid::Grid(const size_t width, const size_t height) : width_(width), height_(height),
          grid_(height_, std::vector<std::pair<double, bool>>(width_, {0.0, false})) {};

// Function to generate the grid with random elevation and hazard status
void Grid::generate() {
    std::uniform_real_distribution<double> dis_elevation(0.0, 21900.0); // Maximum elevation on Mars (Olympus Mons)
    std::uniform_int_distribution<int> dis_hazard(1, 10);

    for (size_t y = 0; y < height_; y++) {
        for (size_t x = 0; x < width_; x++) {
            int is_hazard = dis_hazard(gen);
            if (is_hazard > 8){ // 20% chance of being a hazard
                grid_[y][x].second = true;
            }

            else {
                grid_[y][x].first = dis_elevation(gen);
            }
        }
    }
};