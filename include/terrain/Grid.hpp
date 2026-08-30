// Grid.hpp

#pragma once
#include <iostream>
#include <vector>
#include <random>
#include "materials/MaterialMap.hpp"
#include "materials/MaterialType.hpp"

class Grid {
    private:
        const size_t width_;
        const size_t height_;
        MaterialMap material_map_;

        std::random_device rd;
        std::mt19937 gen{rd()};
        std::vector<std::vector<double>> grid_;
    
    public:

        // Constructor
        Grid(const size_t width, const size_t height);
        
        
        void generate(); // Function to generate the grid with random elevation and hazard status
        void clear_hazard(const size_t row, const size_t col); // Function to remove hazard from a specific cell
        void set_hazard(const size_t row, const size_t col); // Function to create a hazard in a specific cell
        void set_elev(const size_t row, const size_t col, const double new_elev);
        void set_material(const size_t row, const size_t col, MaterialType material);

        // Getters to acceess grid width, height, and elevation at a specific cell
        size_t get_width() const;
        size_t get_height() const;
        double get_elev(const size_t row, const size_t col) const;
        MaterialType get_material(const size_t row, const size_t col) const;
        bool is_hazard(const size_t row, const size_t col) const;
};