// Graph.cpp

#include "terrain/Graph.hpp"

// Add an edge to the graph
void Graph::add_edge(size_t from, size_t to, double cost) {
    // Bidirectional and undirected graph, so add edges in both directions
    adjacency_list_[from].push_back({to, cost});
}
