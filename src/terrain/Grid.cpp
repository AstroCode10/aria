// Grid.cpp

#include "terrain/Grid.hpp"
#include <iostream>
#include <random>
#include <limits>

double INF = std::numeric_limits<double>::infinity();

// Constructor
Grid::Grid(const size_t width, const size_t height) : width_(width), height_(height),
          grid_(height_, std::vector<double>(width_, 0.0)) {};

// Function to generate the grid with random elevation and hazard status
void Grid::generate() {
    std::uniform_real_distribution<double> dis_elevation(0.0, 21900.0); // Maximum elevation on Mars (Olympus Mons)
    std::uniform_int_distribution<int> dis_hazard(1, 10);

    for (size_t row = 0; row < height_; row++) {
        for (size_t col = 0; col < width_; col++) {
            int is_hazard = dis_hazard(gen);
            if (is_hazard > 8){ // 20% chance of being a hazard
                grid_[row][col] = INF;
            }

            else {
                grid_[row][col] = dis_elevation(gen);
            }
        }
    }
}

void Grid::set_hazard(const size_t row, const size_t col) {
    grid_[row][col] = INF;
}

void Grid::set_elev(const size_t row, const size_t col, const int new_elev) {
    if (grid_[row][col] != INF) {grid_[row][col] = new_elev;}
}

size_t Grid::get_width() const {
    return width_;
}

 size_t Grid::get_height() const {
    return height_;
}

 double Grid::get_elev(const size_t row, const size_t col) const {
    return grid_[row][col];
}

bool Grid::is_hazard(const size_t row, const size_t col) const {
    return grid_[row][col] == std::numeric_limits<double>::infinity();
}