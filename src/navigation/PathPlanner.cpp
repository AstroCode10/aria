// PathPlanner.cpp

#include "navigation/PathPlanner.hpp"
#include "navigation/AStar.hpp"
#include <iostream>

// Constructor (Fixed to initialize grid_ptr_)
PathPlanner::PathPlanner(Graph* graph_ptr, Grid* grid_ptr, size_t start, size_t goal) :
    graph_ptr_(graph_ptr), grid_ptr_(grid_ptr), start_node_(start), goal_node_(goal), is_valid_path_(false) {}

void PathPlanner::plan_path() {
    // Generate a new candidate path from the rover's CURRENT location
    Result res = a_star(*graph_ptr_, start_node_, goal_node_, grid_ptr_->get_width());
    
    // Check if a physical path to the goal is impossible
    if (res.path.empty()) {
        is_valid_path_ = false; 
    } else {
        is_valid_path_ = true;
        
        // If we don't have an existing plan, accept this new one immediately
        if (!curr_res_.has_value()) {
            curr_res_ = res;
        } 
        // If we have an existing plan, evaluate if the new one is worth switching to
        else {
            if (is_new_path_better_(res)) {
                curr_res_ = res;
            }
        }
    }
}

bool PathPlanner::is_new_path_better_(Result& new_res) {
    double curr_cost = curr_res_->shortest_path[goal_node_];
    double new_cost = new_res.shortest_path[goal_node_];

    // Hysteresis check: Require at least a 5% improvement to switch paths.
    // This prevents the rover from oscillating between paths with near-identical costs.
    return new_cost < (0.95 * curr_cost); 
}

std::optional<size_t> PathPlanner::get_next_step(const Grid& grid) {
    // Ensure we actually have a path to follow
    if (!is_valid_path_ || !curr_res_.has_value() || curr_res_->path.empty()) {
        return std::nullopt;
    }

    size_t next_step = curr_res_->path.front();
    
    // Convert 1D node index to 2D grid coordinates for sensor evaluation
    size_t row = next_step / grid.get_width();
    size_t col = next_step % grid.get_width();

    // Verify the upcoming cell hasn't become a hazard (e.g., meteor strike)
    if (grid.is_hazard(row, col)) {
        std::cout << "[SENSOR ALERT] Hazard detected at node " << next_step << "!\n";
        is_valid_path_ = false; // Path is compromised, force a replan on the next tick
        return std::nullopt;
    }

    // Update the rover's state to move forward.
    curr_res_->path.erase(curr_res_->path.begin()); // Remove the step we just completed
    start_node_ = next_step;                        // Shift our starting point for future re-plans

    return next_step;
}