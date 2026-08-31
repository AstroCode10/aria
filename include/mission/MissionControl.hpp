// MissionControl.hpp

#pragma once

#include "terrain/Grid.hpp"
#include "terrain/Graph.hpp"
#include "navigation/PathPlanner.hpp"
#include "faults/FaultInjector.hpp"
#include "rover/Rover.hpp"
#include "telemetry/Logger.hpp"

#include <cstdint>
#include <deque>
#include <mutex>
#include <random>
#include <string>

class MissionControl {
    private:
        // MissionControl coordinates the existing simulation objects.
        // It does not own/copy them.
        Grid& grid_;
        Graph& graph_;
        PathPlanner& path_planner_;
        Rover& rover_;
        Logger& logger_;

        FaultInjector fault_injector_;

        mutable std::mutex mutex_;

        bool mission_complete_{false};
        double prev_x_{0.0};
        double prev_y_{0.0};
        std::mt19937 rng_{std::random_device{}()};

        std::deque<std::string> recent_events_;
        std::deque<std::string> recent_readings_;

        // Keep simulation timestamps in milliseconds because the telemetry
        // interfaces use uint64_t millisecond timestamps.
        uint64_t current_sim_time_ms_{0};
        double dt_seconds_{0.1};

        void tick_();
        void create_fault_();
        void render_() const;

    public:
        MissionControl(Grid& grid, Graph& graph, PathPlanner& path_planner, Rover& rover, Logger& logger);

        void run();

        void add_to_events(std::string message);
        void add_to_readings(std::string id);

        bool is_mission_complete() const;
        uint64_t get_current_sim_time() const;
};
