// main.cpp

#include "Graph.hpp"
#include "Grid.hpp"
#include <iostream>
#include <limits>

double inf = std::numeric_limits<double>::infinity();

Graph grid_to_graph(const Grid& grid) {
    Graph graph;

    for (size_t y = 0; y < grid.get_height(); y++) {
        for (size_t x = 0; x < grid.get_width(); x++) {
            
        }
    }

    return graph;
}

int main () {
    return 0;
}