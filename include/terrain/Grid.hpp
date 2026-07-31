// Grid.hpp

#pragma once
#include <iostream>
#include <vector>
#include <random>

class Grid {
    private:
        const size_t width_;
        const size_t height_;
        std::random_device rd;
        std::mt19937 gen(rd());
        std::vector<std::vector<std::pair<double, bool>>> grid_; // Pair of elevation and hazard status
    
    public:

        // Constructor
        Grid(const size_t width, const size_t height) : width_(width), height_(height),
            grid_(height_, std::vector<std::pair<double, bool>>(width_, {0.0, false})) {};
        
        // Function to generate the grid with random elevation and hazard status
        void generate();

        // Getters to acceess grid width and height
        const size_t get_width() const;
        const size_t get_height() const;
};