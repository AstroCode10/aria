// Graph.cpp

#include "Graph.hpp"

// Add an edge to the graph
void Graph::add_edge(size_t from, size_t to) {
    // Bidirectional and undirected graph, so add edges in both directions
    adjacency_list_[from].push_back({to});
    adjacency_list_[to].push_back({from}); 
}
