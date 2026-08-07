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
        std::mt19937 gen{rd()};
        std::vector<std::vector<double>> grid_;
    
    public:

        // Constructor
        Grid(const size_t width, const size_t height);
        
        // Function to generate the grid with random elevation and hazard status
        void generate();

        // Getters to acceess grid width, height, and elevation at a specific cell
        size_t get_width() const;
        size_t get_height() const;
        double get_elev(const size_t& r, const size_t& c) const;
        bool is_hazard(const size_t& r, const size_t& c) const;
};