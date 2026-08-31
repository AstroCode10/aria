// PathPlanner.cpp

#include "navigation/PathPlanner.hpp"
#include "mission/MissionControl.hpp"

#include <format>
#include <utility>

PathPlanner::PathPlanner(Graph* graph_ptr, Grid* grid_ptr, Logger* logger_ptr, size_t start, size_t goal)
    : graph_ptr_(graph_ptr),
      grid_ptr_(grid_ptr),
      logger_ptr_(logger_ptr),
      curr_node_(start),
      goal_node_(goal) {}

void PathPlanner::set_mission_control(MissionControl* mission_control_ptr) {
    mission_control_ptr_ = mission_control_ptr;
}

void PathPlanner::publish_event_(uint64_t timestamp, LogLevel level, const std::string& message) {
    if (logger_ptr_ != nullptr) {
        logger_ptr_->log_event(timestamp, level, "PATH_PLANNER", message);
    }

    if (mission_control_ptr_ != nullptr) {
        mission_control_ptr_->add_to_events(message);
    }
}

void PathPlanner::plan_path() {
    if (graph_ptr_ == nullptr || grid_ptr_ == nullptr) {
        is_valid_path_ = false;
        curr_res_.reset();
        return;
    }

    const uint64_t timestamp = mission_control_ptr_ != nullptr ? mission_control_ptr_->get_current_sim_time() : 0;
    publish_event_(timestamp,LogLevel::INFO, std::format("Computing path from Node {} to Node {}", curr_node_, goal_node_)
    
);

    Result res = a_star(*graph_ptr_, curr_node_, goal_node_, grid_ptr_->get_width());

    if (res.path.empty()) {
        is_valid_path_ = false;
        curr_res_.reset();

        publish_event_(timestamp, LogLevel::FAULT, std::format("No valid path found between Node {} and Node {}",
                      curr_node_, goal_node_));
        
                      return;
    }

    // Accept a new trajectory when no trajectory exists, the old one was
    // explicitly invalidated, or the candidate is at least 5% cheaper.
    if (!curr_res_.has_value() ||
        !is_valid_path_ ||
        is_new_path_better_(res)) {

        curr_res_ = std::move(res);
        is_valid_path_ = true;

        publish_event_(timestamp, LogLevel::INFO, "Trajectory updated");
    }
}

bool PathPlanner::is_new_path_better_(Result& new_res) {
    if (!curr_res_.has_value()) {
        return true;
    }

    const double curr_cost = curr_res_->shortest_path[goal_node_];
    const double new_cost = new_res.shortest_path[goal_node_];

    return new_cost < (0.95 * curr_cost);
}

std::optional<size_t> PathPlanner::get_next_step(
    const Grid& grid,
    uint64_t timestamp
) {
    if (!is_valid_path_ || !curr_res_.has_value() || curr_res_->path.empty()) {
        return std::nullopt;
    }

    const size_t next_step = curr_res_->path.front();

    const size_t row = next_step / grid.get_width();
    const size_t col = next_step % grid.get_width();

    if (grid.is_hazard(row, col)) {
        publish_event_(timestamp, LogLevel::WARN, std::format("Hazard detected at node ({}, {}) | Invalidating path", row, col));

        invalidate_path();
        return std::nullopt;
    }

    curr_res_->path.erase(curr_res_->path.begin());
    curr_node_ = next_step;

    return next_step;
}

void PathPlanner::invalidate_path() {
    is_valid_path_ = false;
}

size_t PathPlanner::get_curr_node() const {
    return curr_node_;
}

size_t PathPlanner::get_goal_node() const {
    return goal_node_;
}

size_t PathPlanner::remaining_path() const {
    if (!curr_res_.has_value()) {
        return 0;
    }

    return curr_res_->path.size();
}
