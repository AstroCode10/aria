// AStar.hpp

#pragma once
#include "terrain/Graph.hpp"
#include <iostream>
#include <vector>
#include <unordered_map>

// Struct to hold the result of the A* pathfinding algorithm
struct Result {
    std::vector<size_t> path;
    std::unordered_map<size_t, double> shortest_path;
};

// Heuristic function to calculate the Euclidean distance between the current node and the goal node
double heuristic(size_t curr, size_t goal, size_t grid_width);

// A* pathfinding algorithm
Result a_star(const Graph& graph, size_t start, size_t goal, size_t grid_width);