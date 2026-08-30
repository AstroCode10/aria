// Grid.cpp

#include "terrain/Grid.hpp"
#include <iostream>
#include <random>
#include <limits>

double INF = std::numeric_limits<double>::infinity();

// Constructor
Grid::Grid(const size_t width, const size_t height) 
    : width_(width), height_(height),
      grid_(height_, std::vector<double>(width_, 0.0)) {}

// Function to generate the grid with realistic local terrain and hazards
void Grid::generate() {
    std::random_device rd;
    std::mt19937 gen(rd());
    
    // Keep elevation deltas small (0.0m to 0.15m) so neighbor slopes stay under 25 degrees
    std::uniform_real_distribution<double> dis_elevation(0.0, 0.15);
    std::uniform_int_distribution<int> dis_hazard(1, 10);

    for (size_t row = 0; row < height_; row++) {
        for (size_t col = 0; col < width_; col++) {
            int hazard_roll = dis_hazard(gen);
            
            // 10% chance of hazard
            if (hazard_roll > 9) {
                grid_[row][col] = INF;

            } else {
                grid_[row][col] = dis_elevation(gen);
            }
        }
    }

    // Guarantee start and goal nodes are clear and flat
    grid_[0][0] = 0.0;
    grid_[height_ - 1][width_ - 1] = 0.0;
}

void Grid::set_hazard(const size_t row, const size_t col) {
    grid_[row][col] = INF;
}

void Grid::clear_hazard(const size_t row, const size_t col) {
    grid_[row][col] = 0.0;
}

void Grid::set_elev(const size_t row, const size_t col, const double new_elev) {
    if (grid_[row][col] != INF) {
        grid_[row][col] = new_elev;
    }
}

void Grid::set_material(const size_t row, const size_t col, MaterialType material){
    material_map_.set_material(row, col, material);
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

MaterialType Grid::get_material(const size_t row, const size_t col) const{
    return material_map_.get_material(row, col);
}

bool Grid::is_hazard(const size_t row, const size_t col) const {
    return grid_[row][col] == std::numeric_limits<double>::infinity();
}