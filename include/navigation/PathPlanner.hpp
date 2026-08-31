// PathPlanner.hpp

#pragma once

#include "terrain/Graph.hpp"
#include "terrain/Grid.hpp"
#include "telemetry/Logger.hpp"
#include "navigation/AStar.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>

class MissionControl;

class PathPlanner {
private:
    Graph* graph_ptr_{nullptr};
    Grid* grid_ptr_{nullptr};
    Logger* logger_ptr_{nullptr};
    MissionControl* mission_control_ptr_{nullptr};

    size_t curr_node_;
    size_t goal_node_;

    std::optional<Result> curr_res_;
    bool is_valid_path_{false};

    bool is_new_path_better_(Result& new_res);
    void publish_event_(
        uint64_t timestamp,
        LogLevel level,
        const std::string& message
    );

public:
    PathPlanner(Graph* graph_ptr, Grid* grid_ptr, Logger* logger_ptr, size_t start, size_t goal);

    void set_mission_control(MissionControl* mission_control_ptr);

    std::optional<size_t> get_next_step(
        const Grid& grid,
        uint64_t timestamp
    );

    void plan_path();
    void invalidate_path();

    size_t get_curr_node() const;
    size_t get_goal_node() const;
    size_t remaining_path() const;
};
