// AStar.cpp

#include "navigation/AStar.hpp"
#include <queue>
#include <vector>
#include <unordered_map>
#include <unordered_set>
#include <cmath>
#include <algorithm>

// Heuristic function to calculate the Euclidean distance between the current node and the goal node
double heuristic(size_t curr, size_t goal, size_t grid_width) {
    double curr_row = static_cast<double>(curr / grid_width);
    double curr_col = static_cast<double>(curr % grid_width);
    double goal_row = static_cast<double>(goal / grid_width);
    double goal_col = static_cast<double>(goal % grid_width);

    return std::sqrt(std::pow(goal_row - curr_row, 2) + std::pow(goal_col - curr_col, 2));
}

// A* pathfinding algorithm
Result a_star(const Graph& graph, size_t start, size_t goal, size_t grid_width) {
    Result result;
    std::unordered_map<size_t, size_t> came_from;
    std::vector<size_t> path;
    std::unordered_map<size_t, double> g_score;
    
    // Priority queue storing pair<f_score, node_id>
    using Element = std::pair<double, size_t>;
    std::priority_queue<Element, std::vector<Element>, std::greater<Element>> open_set;
    
    std::unordered_set<size_t> closed_set;

    // Initialize
    g_score[start] = 0.0;
    open_set.push({heuristic(start, goal, grid_width), start});

    while (!open_set.empty()) {
        auto [current_f, current_node] = open_set.top();
        open_set.pop();

        // Skip if already processed
        if (closed_set.contains(current_node)) {
            continue;
        }
        closed_set.insert(current_node);

        // Goal reached: reconstruct path
        if (current_node == goal) {
            size_t curr = goal;
            path.push_back(curr);

            while (curr != start) {
                curr = came_from[curr];
                path.push_back(curr);
            }
            
            std::reverse(path.begin(), path.end());
            result.path = path;
            result.shortest_path = g_score;
            return result;
        }

        // Safely fetch neighbors from adjacency map
        auto it = graph.get_adj_list().find(current_node);
        if (it == graph.get_adj_list().end()) continue;

        for (const Edge& edge : it->second) {
            if (closed_set.contains(edge.to)) {
                continue;
            }

            double tentative_g = g_score[current_node] + edge.cost;

            // If we found a better path to 'edge.to'
            if (g_score.find(edge.to) == g_score.end() || tentative_g < g_score[edge.to]) {
                came_from[edge.to] = current_node;
                g_score[edge.to] = tentative_g;
                
                double f_score = tentative_g + heuristic(edge.to, goal, grid_width);
                open_set.push({f_score, edge.to});            
            }
        }
    }
    
    // Return empty result if path not found
    return result;
}