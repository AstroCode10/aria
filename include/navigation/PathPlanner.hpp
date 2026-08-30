// PathPlanner.hpp

#pragma once
#include "terrain/Graph.hpp"
#include "terrain/Grid.hpp"
#include "telemetry/Logger.hpp"
#include "AStar.hpp"
#include <optional>
#include <cstdint>

class PathPlanner {
    private:
        Graph* graph_ptr_;
        Grid* grid_ptr_;
        Logger* logger_ptr_;

        size_t start_node_;
        size_t goal_node_;

        std::optional<Result> curr_res_;
        bool is_valid_path_;
        
        bool is_new_path_better_(Result& new_res);
    
    public:
        PathPlanner(Graph* graph_ptr, Grid* grid_ptr, Logger* logger_ptr, size_t start, size_t goal);

        std::optional<size_t> get_next_step(const Grid& grid, uint64_t timestamp);
        void plan_path(uint64_t timestamp);
        size_t get_start_node();
        size_t get_goal_node();
};