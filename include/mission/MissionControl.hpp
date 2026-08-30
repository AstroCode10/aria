// MissionControl.hpp

#include "terrain/Grid.hpp"
#include "terrain/Graph.hpp"
#include "navigation/PathPlanner.hpp"
#include "faults/FaultInjector.hpp"
#include "rover/Rover.hpp" // Includes all sensors, buffers, battery, and fusion
#include "telemetry/Logger.hpp"

#include <random>
#include <vector>

class MissionControl {
    private:
        Grid grid_;
        Graph graph_;
        PathPlanner path_planner_;
        FaultInjector fault_injector_;
        Rover rover_;
        Logger logger_;

        bool mission_complete_{false};
        double prev_x_{0.0};
        double prev_y_{0.0};
        std::mt19937 rng_;
        std::vector<std::string> recent_events_;

        double current_sim_time_{0.0}; // Total elapsed simulation time (in seconds)
        double dt_seconds_{0.1};       // Time per tick (0.1s = 10Hz frequency)
        size_t current_tick_{0};       // Total ticks passed
        
        void tick_();
        void create_fault_();
        void render_() const;

    public:
        MissionControl(Grid& grid, Graph& graph, PathPlanner& path_planner, Rover& rover, Logger& logger);
        void run();
        bool is_mission_complete();
        double get_current_sim_time();
        std::vector<std::string>& get_recent_events();
};
