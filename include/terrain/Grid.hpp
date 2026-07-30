// Grid.hpp

#pragma once
#include <vector>

class Grid {
    private:
        const size_t width_;
        const size_t height_;
        std::vector<std::vector<int>> grid_;
    
    public:
        Grid(const size_t width, const size_t height) : width_(width), height_(height),
            grid_(height_, std::vector<int>(width_, 0)) {};
        
        void generate();
};