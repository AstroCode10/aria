#include "navigation/PathPlanner.hpp"
#include "navigation/AStar.hpp"
#include <format>

PathPlanner::PathPlanner(Graph* graph_ptr, Grid* grid_ptr, Logger* logger_ptr, size_t start, size_t goal) :
    graph_ptr_(graph_ptr), grid_ptr_(grid_ptr), logger_ptr_(logger_ptr), start_node_(start), goal_node_(goal),
    is_valid_path_(false) {}

void PathPlanner::plan_path(uint64_t timestamp) {
    logger_ptr_->log_event(timestamp, LogLevel::INFO, "PATH_PLANNER", 
                           std::format("Computing path from Node {} to Node {}", start_node_, goal_node_));

    Result res = a_star(*graph_ptr_, start_node_, goal_node_, grid_ptr_->get_width());
    
    if (res.path.empty()) {
        is_valid_path_ = false; 
        logger_ptr_->log_event(timestamp, LogLevel::FAULT, "PATH_PLANNER", 
                               std::format("No valid path found between Node {} and Node {}", start_node_, goal_node_));
    } else {
        // Accept new path if no trajectory exists, if current path was invalidated,
        // or if the new path offers a notable improvement.
        if (!curr_res_.has_value() || !is_valid_path_ || is_new_path_better_(res)) {
            curr_res_ = res;
            is_valid_path_ = true;
            logger_ptr_->log_event(timestamp, LogLevel::INFO, "PATH_PLANNER", "Trajectory updated");
        }
    }
}

bool PathPlanner::is_new_path_better_(Result& new_res) {
    if (!curr_res_.has_value()) return true;

    double curr_cost = curr_res_->shortest_path[goal_node_];
    double new_cost = new_res.shortest_path[goal_node_];

    return new_cost < (0.95 * curr_cost); 
}

std::optional<size_t> PathPlanner::get_next_step(const Grid& grid, uint64_t timestamp) {
    if (!is_valid_path_ || !curr_res_.has_value() || curr_res_->path.empty()) {
        return std::nullopt;
    }

    size_t next_step = curr_res_->path.front();
    
    size_t row = next_step / grid.get_width();
    size_t col = next_step % grid.get_width();

    if (grid.is_hazard(row, col)) {
        logger_ptr_->log_event(timestamp, LogLevel::WARN, "PATH_PLANNER", 
                               std::format("Hazard detected at node ({}, {}) [Index {}]! Invalidating path.", row, col, next_step));
        is_valid_path_ = false; 
        return std::nullopt;
    }

    curr_res_->path.erase(curr_res_->path.begin()); 
    start_node_ = next_step;                        

    return next_step;
}

size_t PathPlanner::get_start_node() {
    return start_node_;
}

size_t PathPlanner::get_goal_node() {
    return goal_node_;
}