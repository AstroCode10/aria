// main.cpp

#include "terrain/Graph.hpp"
#include "terrain/Grid.hpp"

#include <iostream>
#include <cmath>

// Global constants
constexpr double SLOPE_PENALTY_WEIGHT = 2.0;

// Initializing functions
const Graph grid_to_graph(const Grid& grid);
double cal_cost(const size_t& r,
                const size_t& c,
                const size_t& new_r,
                const size_t& new_c,
                const double& f_elev,
                const double& t_elev);

// Main program
int main () {
    return 0;
}

// Function to convert grid to graph
const Graph grid_to_graph(const Grid& grid) {
    Graph graph;

    // Iterating through all cells in grid
    for (size_t row = 0; row < grid.get_height(); row++) {
        for (size_t col = 0; col < grid.get_width(); col++) {
            size_t node_id = row * grid.get_width() + col; // Assigning node ID to each node in the graph
            
            // Iterating across all possible neigbours of a particular cell
            for (int r = -1; r <=1; r++) {
                for (int c = -1; c <= 1; c++) {
                    if (r == 0 && c == 0) {
                        continue;
                    }

                    int new_row = row + r;
                    int new_col = col + c;

                    if (new_row >= 0 && static_cast<size_t>(new_row) < grid.get_height() && 
                        new_col >= 0 && static_cast<size_t>(new_col) < grid.get_width()) {
                        size_t new_node_id = new_row * grid.get_width() + new_col;

                        // Passing in nodes and elevation to calculate edge weighting
                        double cost = cal_cost(row,
                                               col,
                                               new_row,
                                               new_col,
                                               grid.get_elev(row, col),
                                               grid.get_elev(new_row, new_col));

                        // Adding each edge, neighbour, and weighhting into the graph
                        graph.add_edge(node_id, new_node_id, cost); 
                    }
                }
            }
        }
    }

    return graph;
}

// Function to calculate edge weighting
double cal_cost(const size_t& r,
                const size_t& c,
                const size_t& new_r,
                const size_t& new_c,
                const double& f_elev,
                const double& t_elev) {

    double dist = std::sqrt(std::pow(r - new_r, 2) + std::pow(c - new_c, 2)); // Calculating Euclidean distance

    // Weighting = Euclidean Distance + 0.2 * max(0, Elevation_target - Elevation_source)
    double cost = dist + SLOPE_PENALTY_WEIGHT * std::max(0.0, t_elev - f_elev);

    return cost;
}