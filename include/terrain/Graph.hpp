// Graph.hpp

#pragma once
#include <iostream>
#include <unordered_map>
#include <vector>

struct Edge {
    size_t to;
    double cost;
};

class Graph {
    private:
        // Adjacency list representation of the graph
        std::unordered_map<size_t, std::vector<Edge>> adjacency_list_;
    
    public: 
        // Add an edge to the adjacency list
        void add_edge(size_t from, size_t to, double cost);
};