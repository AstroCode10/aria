// Graph.cpp

#include "terrain/Graph.hpp"
#include "terrain/Grid.hpp"
#include <cmath>
#include <vector>
#include <unordered_map>

// Add an edge to the graph
void Graph::add_edge(size_t from, size_t to, double cost) {
    adj_list_[from].push_back(Edge{ .to = to, .cost = cost });
}

// Function to convert grid to graph
Graph Graph::grid_to_graph(const Grid& grid) {
    Graph graph;

    // Convert dimensions to signed integers for safe arithmetic
    const int height = static_cast<int>(grid.get_height());
    const int width = static_cast<int>(grid.get_width());

    for (int row = 0; row < height; row++) {
        for (int col = 0; col < width; col++) {
            
            // Skip hazard source cells (walls can't start paths)
            if (grid.is_hazard(row, col)) {
                continue;
            }

            size_t node_id = static_cast<size_t>(row * width + col);
            double curr_z = grid.get_elev(row, col);

            for (int r = -1; r <= 1; r++) {
                for (int c = -1; c <= 1; c++) {
                    if (r == 0 && c == 0) continue;

                    int new_row = row + r;
                    int new_col = col + c;

                    // Bounds Check: Skip if out-of-bounds in signed space
                    if (new_row < 0 || new_row >= height || new_col < 0 || new_col >= width) {
                        continue;
                    }

                    // Skip hazard target cells (walls can't end paths)
                    if (grid.is_hazard(new_row, new_col)) {
                        continue;
                    }

                    double neighbour_z = grid.get_elev(new_row, new_col);
                    double delta_z = std::abs(neighbour_z - curr_z);
                    double horizontal_dist = (r != 0 && c != 0) ? std::sqrt(2) : 1.0;
                    double slop_deg = std::atan2(delta_z, horizontal_dist) * 180/PI;

                    if (slop_deg <= MAX_SLOPE_DEG) {
                        size_t new_node_id = static_cast<size_t>(new_row * width + new_col);

                        double cost = cal_cost(
                            static_cast<size_t>(row),
                            static_cast<size_t>(col),
                            static_cast<size_t>(new_row),
                            static_cast<size_t>(new_col),
                            grid.get_elev(static_cast<size_t>(row), static_cast<size_t>(col)),
                            grid.get_elev(static_cast<size_t>(new_row), static_cast<size_t>(new_col))
                        );

                        graph.add_edge(node_id, new_node_id, cost);
                    }
                }
            }
        }
    }

    return graph;
}

// Function to calculate edge weighting
double Graph::cal_cost(
                const double r,
                const double c,
                const double new_r,
                const double new_c,
                const double f_elev,
                const double t_elev
            ) {

    double dist = std::sqrt(std::pow(r - new_r, 2) + std::pow(c - new_c, 2)); // Calculating Euclidean distance

    // Weighting = Euclidean Distance + (0.2 * (|Elevation_target - Elevation_source|) / Euclidean Distance)
    double cost = dist + (SLOPE_PENALTY_WEIGHT * (std::abs(t_elev - f_elev)) / dist);

    return cost;
}

const std::unordered_map<size_t, std::vector<Edge>>& Graph::get_adj_list() const {
            return adj_list_;
        }