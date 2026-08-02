// main.cpp

#include "terrain/Grid.hpp"
#include "terrain/Graph.hpp"
#include "navigation/AStar.hpp"

#include <iostream>
#include <iomanip>

int main() {
    constexpr size_t WIDTH = 10;
    constexpr size_t HEIGHT = 10;

    std::cout << "==========================================\n";
    std::cout << "        ARIA Navigation Test Run          \n";
    std::cout << "==========================================\n\n";

    // 1. Generate Terrain Grid
    std::cout << "[1/3] Generating " << WIDTH << "x" << HEIGHT << " procedural grid...\n";
    Grid grid(WIDTH, HEIGHT);
    grid.generate();

    // 2. Build Directed Physics Graph
    std::cout << "[2/3] Converting grid to directed physics graph...\n";
    Graph graph = Graph::grid_to_graph(grid);

    // Define Start (top-left) and Goal (bottom-right)
    size_t start_node = 0;
    size_t goal_node = (HEIGHT * WIDTH) - 1;

    std::cout << "      Start Node: " << start_node << " (0, 0)\n";
    std::cout << "      Goal Node:  " << goal_node << " (" << HEIGHT - 1 << ", " << WIDTH - 1 << ")\n\n";

    // 3. Execute A* Pathfinding
    std::cout << "[3/3] Running A* path planning...\n";
    Result result = a_star(graph, start_node, goal_node, WIDTH);

    // 4. Print Results
    if (result.path.empty()) {
        std::cout << "\nPathfinding Failed: Goal is unreachable or blocked by hazards.\n";
    } else {
        std::cout << "\nPath Successfully Found!\n";
        std::cout << "------------------------------------------\n";
        std::cout << "Total Steps: " << result.path.size() - 1 << "\n";
        std::cout << "Total Path Cost: " << std::fixed << std::setprecision(2) 
                  << result.shortest_path[goal_node] << " units\n";
        std::cout << "------------------------------------------\n";
        std::cout << "Waypoint Trajectory (Row, Col):\n";

        for (size_t i = 0; i < result.path.size(); ++i) {
            size_t node = result.path[i];
            size_t row = node / WIDTH;
            size_t col = node % WIDTH;
            double elev = grid.get_elev(row, col);

            std::cout << "  Step " << std::setw(2) << i << " -> Node " << std::setw(3) << node 
                      << " | Grid (" << row << ", " << col << ")"
                      << " | Elev: " << std::setw(8) << elev << "m\n";
        }
    }

    std::cout << "\n==========================================\n";
    return 0;
}