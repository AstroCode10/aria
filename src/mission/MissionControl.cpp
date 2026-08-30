// MissionControl.cpp

#include "MissionControl.hpp"
#include <iostream>
#include <chrono>
#include <iomanip>
#include <algorithm>

MissionControl::MissionControl(Grid& grid, Graph& graph, PathPlanner& path_planner, Rover& rover, Logger& logger)
    : grid_(grid), graph_(graph), path_planner_(path_planner), rover_(rover), logger_(logger) {}

void MissionControl::tick_() {
    // 1. Check for mission failure conditions (Battery or Trapped)
    if (rover_.get_battery()->get_soc() <= 0.0) {
        std::cout << "\n[MISSION FAILED] ARIA ran out of battery at tick " << current_tick_ << "!\n";
        mission_complete_ = true;
        return;
    }

    std::optional<size_t> next_node = path_planner_.get_next_step(grid_, current_sim_time_);
    
    if (!next_node.has_value()) {
        std::cout << "\n[MISSION FAILED] No valid path available for ARIA!\n";
        mission_complete_ = true;
        return;
    }

    // 2. Advance physical movement to next step
    double rx = static_cast<double>(*next_node % grid_.get_width());
    double ry = static_cast<double>(*next_node / grid_.get_width());
    
    double yaw = std::atan2(ry - prev_y_, rx - prev_x_);
    rover_.step(rx, ry, yaw, dt_seconds_, current_sim_time_);

    prev_x_ = rx;
    prev_y_ = ry;

    // 3. Check if rover reached the goal AFTER executing step
    if (*next_node == path_planner_.get_goal_node()) {
        std::cout << "\n[MISSION SUCCESS] ARIA reached Goal Node " << path_planner_.get_goal_node() << "!\n";
        mission_complete_ = true;
        return;
    }

    create_fault_();
    current_sim_time_ += dt_seconds_;
    current_tick_++;
}

void MissionControl::create_fault_() {
    std::uniform_int_distribution<int> fault_prob(1, 100);
    if (fault_prob(rng_) <= 95) {
        return;
    }

    int curr_x = static_cast<int>(prev_x_);
    int curr_y = static_cast<int>(prev_y_);
    int goal_x = static_cast<int>(path_planner_.get_goal_node() % grid_.get_width());
    int goal_y = static_cast<int>(path_planner_.get_goal_node() / grid_.get_width());

    // Safe min/max bounds calculation prevents distribution crashes
    std::uniform_int_distribution<int> x_dist(std::min(curr_x, goal_x), std::max(curr_x, goal_x));
    std::uniform_int_distribution<int> y_dist(std::min(curr_y, goal_y), std::max(curr_y, goal_y));

    fault_injector_.inject_fault(x_dist(rng_), y_dist(rng_));
    path_planner_.plan_path(current_sim_time_);
}

void MissionControl::run() {
    // Fixed Millisecond calculation prevents 0ms sleep bug
    auto tick_duration = std::chrono::milliseconds(static_cast<int>(dt_seconds_ * 1000));
    path_planner_.plan_path(current_sim_time_);

    while (!mission_complete_) {
        auto tick_start = std::chrono::steady_clock::now();
        
        tick_();
        render_();

        auto tick_end = std::chrono::steady_clock::now();
        auto elapsed_time = tick_end - tick_start;

        if (elapsed_time < tick_duration) {
            std::this_thread::sleep_for(tick_duration - elapsed_time);
        }
    }
}

bool MissionControl::is_mission_complete() {
    return mission_complete_;
}

double MissionControl::get_current_sim_time() {
    return current_sim_time_;
}

std::vector<std::string>& MissionControl::get_recent_events() {
    return recent_events_;
}