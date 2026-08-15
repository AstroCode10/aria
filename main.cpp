// main.cpp

#include "terrain/Grid.hpp"
#include "terrain/Graph.hpp"
#include "navigation/PathPlanner.hpp"
#include "faults/FaultInjector.hpp"

// Include all sensor headers
#include "sensors/SensorData.hpp"
#include "sensors/IMUSensor.hpp"
#include "sensors/CameraSensor.hpp"
#include "sensors/DistanceSensor.hpp"
#include "sensors/SpectrometerSensor.hpp"

#include <iostream>
#include <iomanip>
#include <variant>

int main() {
    constexpr size_t WIDTH = 100;
    constexpr size_t HEIGHT = 100;

    std::cout << "==========================================\n";
    std::cout << "        ARIA Navigation Test Run          \n";
    std::cout << "==========================================\n\n";

    // 1. Generate Terrain Grid & Fault Injector
    std::cout << "[1/4] Generating " << WIDTH << "x" << HEIGHT << " procedural grid...\n";
    Grid grid(WIDTH, HEIGHT);
    grid.generate();
    FaultInjector injector(&grid);

    // 2. Build Initial Physics Graph
    std::cout << "[2/4] Building physics graph from terrain...\n";
    Graph graph = Graph::grid_to_graph(grid);

    size_t start_node = 0;
    size_t goal_node = (HEIGHT * WIDTH) - 1;

    // 3. Instantiate PathPlanner Brain
    std::cout << "[3/4] Initializing PathPlanner...\n";
    PathPlanner planner(&graph, &grid, start_node, goal_node);
    planner.plan_path();

    // ==========================================
    // 4. STEP-BY-STEP SIMULATION & RE-PLANNING
    // ==========================================
    std::cout << "\n[4/4] Starting Rover Mission Execution...\n";
    std::cout << "------------------------------------------\n";

    size_t step_count = 0;
    bool mission_complete = false;

    while (!mission_complete) {
        // Attempt to fetch and consume the next safe step
        std::optional<size_t> next_node = planner.get_next_step(grid);

        // --- CASE 1: Step is blocked or invalid ---
        if (!next_node.has_value()) {
            std::cout << "  [STATUS] Path invalid or blocked. Requesting replan...\n";
            planner.plan_path();

            // Retry fetching step after replanning
            next_node = planner.get_next_step(grid);
            if (!next_node.has_value()) {
                std::cout << "  [CRITICAL] Mission Failed: No traversable routes remaining!\n";
                break;
            }
        }

        // --- CASE 2: Step is valid -> Take step ---
        step_count++;
        std::cout << "  Step " << std::setw(2) << step_count 
                  << " | Rover moved to Node " << std::setw(2) << *next_node 
                  << " (" << (*next_node / WIDTH) << ", " << (*next_node % WIDTH) << ")\n";

        // Check Goal Condition
        if (*next_node == goal_node) {
            std::cout << "\n[MISSION SUCCESS] ARIA successfully reached Goal Node " << goal_node << "!\n";
            mission_complete = true;
            break;
        }

        // --- DYNAMIC FAULT INJECTION SIMULATION ---
        // Inject a meteor crash midway through the mission (e.g., at Step 3)
        if (step_count == 3) {
            std::cout << "\n------------------------------------------\n";
            std::cout << " [EVENT] DYNAMIC FAULT: Meteor Impact at (4,4)!\n";
            std::cout << "------------------------------------------\n";
            
            // Deform grid geometry
            injector.trigger_meteor_crash(4, 4, 2);

            // Rebuild physical graph from updated terrain elevations
            graph = Graph::grid_to_graph(grid);

            // Trigger path planner to evaluate new environment
            planner.plan_path();
            std::cout << "------------------------------------------\n\n";
        }
    }

    // ==========================================
    // 5. POST-MISSION SENSOR DIAGNOSTICS
    // ==========================================
    std::cout << "\nRunning Final Sensor Diagnostics...\n";
    std::cout << "------------------------------------------\n";

    IMUSensor imu("IMU-01");
    DistanceSensor lidar("LIDAR-01");
    lidar.map_world(&grid);
    lidar.update_pos(0.0, 0.0, 0.0);

    SensorMeasurement imu_meas = imu.read_data();
    if (imu_meas.valid) {
        auto data = std::get<IMUData>(imu_meas.data);
        std::cout << "[IMU] Accel Z: " << std::fixed << std::setprecision(4) 
                  << data.accel.z << " m/s^2\n";
    }

    SensorMeasurement lidar_meas = lidar.read_data();
    if (lidar_meas.valid) {
        auto data = std::get<DistanceData>(lidar_meas.data);
        std::cout << "[LiDAR] Forward Obstacle Distance: " << data.distance << " m\n";
    }

    std::cout << "==========================================\n";
    return 0;
}