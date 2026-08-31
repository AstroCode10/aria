// MissionControl.cpp

#include "mission/MissionControl.hpp"
#include "constants/Constants.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <optional>
#include <thread>

MissionControl::MissionControl(Grid& grid, Graph& graph, PathPlanner& path_planner, Rover& rover, Logger& logger)
    : grid_(grid), graph_(graph), path_planner_(path_planner), rover_(rover), logger_(logger),
      fault_injector_(&grid_, &logger_, this) {
    // Resolve the construction cycle after MissionControl itself exists
    path_planner_.set_mission_control(this);
    rover_.set_mission_control(this);
}

void MissionControl::tick_() {
    // Emergency power check before attempting another movement tick.
    if (rover_.get_battery().is_depleted()) {
        const std::string message = "[MISSION FAILED] Battery completely depleted";

        logger_.log_event(
            current_sim_time_ms_,
            LogLevel::WARN,
            "BATTERY",
            message
        );
        add_to_events(message);

        std::cout << "\n" << message << "\n";
        mission_complete_ = true;
        return;
    }

    // 2. Request the next safe step.
    std::optional<size_t> next_node = path_planner_.get_next_step(grid_, current_sim_time_ms_);

    // A missing next step can simply mean the current route was invalidated.
    // Replan once from ARIA's current node before declaring mission failure.
    if (!next_node.has_value()) {
        path_planner_.plan_path();
        next_node = path_planner_.get_next_step(grid_, current_sim_time_ms_);

        if (!next_node.has_value()) {
            const std::string message = "[MISSION FAILED] No valid path available for ARIA";

            logger_.log_event(current_sim_time_ms_, LogLevel::FAULT, "PATH_PLANNER", message);
            add_to_events(message);

            std::cout << "\n" << message << "\n";
            mission_complete_ = true;
            return;
        }
    }

    // 3. Convert the 1D graph node back into world X/Y coordinates.
    const double rx = static_cast<double>(*next_node % grid_.get_width());
    const double ry = static_cast<double>(*next_node / grid_.get_width());

    const double yaw = std::atan2(ry - prev_y_, rx - prev_x_);

    // Run the complete rover subsystem suite for this tick.
    rover_.step(rx, ry, yaw, dt_seconds_, current_sim_time_ms_);

    prev_x_ = rx;
    prev_y_ = ry;

    // One MissionControl tick represents 0.1 s = 100 ms.
    const auto dt_ms = static_cast<uint64_t>(dt_seconds_ * 1000.0);
    current_sim_time_ms_ += dt_ms;

    // 4. Goal check after movement has physically occurred.
    if (*next_node == path_planner_.get_goal_node()) {
        const std::string message = "[MISSION SUCCESS] ARIA reached Goal Node " + std::to_string(path_planner_.get_goal_node());

        logger_.log_event(current_sim_time_ms_, LogLevel::INFO, "MISSION", message);
        add_to_events(message);

        std::cout << "\n" << message << "!\n";
        mission_complete_ = true;
        return;
    }

    // 5. Dynamic environmental fault injection.
    create_fault_();
}

void MissionControl::render_() const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::cout << "\033[2J\033[H" << std::flush;  // Clear terminal + reset cursor.

    std::cout << "=== ARIA Mission Control ===\n";
    std::cout << std::fixed << std::setprecision(1);
    std::cout << "Current Simulation Time: " << (static_cast<double>(current_sim_time_ms_) / 1000.0) << " s\n";

    std::cout << "Rover position: (" << prev_x_ << ", " << prev_y_ << ")\n";

    std::cout << std::setprecision(2);
    std::cout << "Battery SoC: " << (rover_.get_battery().get_soc() * 100.0) << "%\n";

    std::cout << "Path remaining: " << path_planner_.remaining_path() << " steps\n";

    std::cout << "\n-- Latest sensor readings --\n";
    for (const auto& reading : recent_readings_) {
        std::cout << "Read " << reading << "\n";
    }

    std::cout << "\n-- Recent events --\n";
    for (const auto& event : recent_events_) {
        std::cout << event << "\n";
    }

    std::cout << std::flush;
}

void MissionControl::create_fault_() {
    // 5% chance of a dynamic fault on each mission tick.
    std::uniform_int_distribution<int> fault_probability(1, 100);
    if (fault_probability(rng_) <= 95) {
        return;
    }

    const int curr_x = static_cast<int>(prev_x_);
    const int curr_y = static_cast<int>(prev_y_);

    const int goal_x = static_cast<int>(
        path_planner_.get_goal_node() % grid_.get_width()
    );
    const int goal_y = static_cast<int>(
        path_planner_.get_goal_node() / grid_.get_width()
    );

    std::uniform_int_distribution<int> x_dist(
        std::min(curr_x, goal_x),
        std::max(curr_x, goal_x)
    );
    std::uniform_int_distribution<int> y_dist(
        std::min(curr_y, goal_y),
        std::max(curr_y, goal_y)
    );

    const int fault_x = x_dist(rng_);
    const int fault_y = y_dist(rng_);

    // FaultInjector uses (row, col), which corresponds to (y, x).
    fault_injector_.inject_fault(
        static_cast<size_t>(fault_y),
        static_cast<size_t>(fault_x)
    );

    // The grid changed, so rebuild the physics graph and force the old
    // trajectory to be discarded before replanning.
    graph_ = Graph::grid_to_graph(grid_);
    path_planner_.invalidate_path();
    path_planner_.plan_path();
}

void MissionControl::run() {
    const auto tick_duration = std::chrono::milliseconds(
        static_cast<int>(dt_seconds_ * 1000.0)
    );

    path_planner_.plan_path();

    while (!mission_complete_) {
        const auto tick_start = std::chrono::steady_clock::now();

        tick_();
        render_();

        const auto elapsed =
            std::chrono::steady_clock::now() - tick_start;

        if (!mission_complete_ && elapsed < tick_duration) {
            std::this_thread::sleep_for(tick_duration - elapsed);
        }
    }
}

bool MissionControl::is_mission_complete() const {
    return mission_complete_;
}

uint64_t MissionControl::get_current_sim_time() const {
    return current_sim_time_ms_;
}

void MissionControl::add_to_events(std::string message) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (recent_events_.size() >= Constants::MAX_EVENT_SIZE) {
        recent_events_.pop_front();
    }

    recent_events_.push_back(std::move(message));
}

void MissionControl::add_to_readings(std::string id) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (recent_readings_.size() >= Constants::MAX_EVENT_SIZE) {
        recent_readings_.pop_front();
    }

    recent_readings_.push_back(std::move(id));
}
