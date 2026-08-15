// Graph.hpp

#include "terrain/Grid.hpp"
#pragma once
#include <iostream>
#include <unordered_map>
#include <vector>
#include <numbers>

struct Edge {
    size_t to;
    double cost;
};

class Graph {
    private:
        static constexpr double SLOPE_PENALTY_WEIGHT = 2.0;
        static constexpr double PI = std::numbers::pi;
        static constexpr double MAX_SLOPE_DEG = 25;

        // Adjacency list representation of the graph
        std::unordered_map<size_t, std::vector<Edge>> adj_list_;
    
    public: 
        // Add an edge to the adjacency list
        void add_edge(size_t from, size_t to, double cost);
        
        static Graph grid_to_graph(const Grid& grid);
        static double cal_cost(
                const double r,
                const double c,
                const double new_r,
                const double new_c,
                const double f_elev,
                const double t_elev
            );

        const std::unordered_map<size_t, std::vector<Edge>>& get_adj_list() const;
};