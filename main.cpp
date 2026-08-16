// main.cpp

#include "terrain/Grid.hpp"
#include "terrain/Graph.hpp"
#include "navigation/PathPlanner.hpp"
#include "faults/FaultInjector.hpp"
#include "concurrency/SensorBuffer.hpp"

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
    constexpr size_t WIDTH = 10;
    constexpr size_t HEIGHT = 10;

    std::cout << "==========================================\n";
    std::cout << "        ARIA Navigation Test Run          \n";
    std::cout << "==========================================\n\n";

    // 1. Generate Terrain Grid & Fault Injector
    std::cout << "[1/4] Generating " << WIDTH << "x" << HEIGHT << " procedural grid...\n";
    Grid grid(WIDTH, HEIGHT);
    grid.generate();

    // Clear start and goal nodes to ensure safe initial pathing
    grid.set_elev(0, 0, 0.0);
    for (size_t r = 0; r < 3; ++r) {
        for (size_t c = 0; c < 3; ++c) {
            grid.set_elev(r, c, 0.0);
        }
    }
    grid.set_elev(HEIGHT - 1, WIDTH - 1, 0.0);

    FaultInjector injector(&grid);

    // 2. Build Initial Physics Graph
    std::cout << "[2/4] Building physics graph from terrain...\n";
    Graph graph = Graph::grid_to_graph(grid);

    size_t start_node = 0;
    size_t goal_node = (HEIGHT * WIDTH) - 1;

    // 3. Instantiate PathPlanner Brain & Sensor Buffer
    std::cout << "[3/4] Initializing PathPlanner & Sensor Telemetry Buffer...\n";
    PathPlanner planner(&graph, &grid, start_node, goal_node);
    planner.plan_path();

    // Create IMU sensor and a small buffer (capacity 5) to test eviction easily
    IMUSensor imu("IMU-01");
    SensorBuffer imu_buffer(5);

    // ==========================================
    // 4. STEP-BY-STEP SIMULATION & RE-PLANNING
    // ==========================================
    std::cout << "\n[4/4] Starting Rover Mission Execution...\n";
    std::cout << "------------------------------------------\n";

    size_t step_count = 0;
    bool mission_complete = false;

    while (!mission_complete) {
        // Fetch and consume the next safe step
        std::optional<size_t> next_node = planner.get_next_step(grid);

        // --- CASE 1: Step is blocked or invalid ---
        if (!next_node.has_value()) {
            std::cout << "  [STATUS] Path invalid or blocked. Requesting replan...\n";
            planner.plan_path();

            next_node = planner.get_next_step(grid);
            if (!next_node.has_value()) {
                std::cout << "  [CRITICAL] Mission Failed: No traversable routes remaining!\n";
                break;
            }
        }

        // --- CASE 2: Step is valid -> Take step & record telemetry ---
        step_count++;
        std::cout << "  Step " << std::setw(2) << step_count 
                  << " | Rover moved to Node " << std::setw(2) << *next_node 
                  << " (" << (*next_node / WIDTH) << ", " << (*next_node % WIDTH) << ")\n";

        // Stream real-time telemetry into SensorBuffer during motion
        SensorMeasurement imu_meas = imu.read_data();
        imu_buffer.push(imu_meas);

        // Check Goal Condition
        if (*next_node == goal_node) {
            std::cout << "\n[MISSION SUCCESS] ARIA successfully reached Goal Node " << goal_node << "!\n";
            mission_complete = true;
            break;
        }

        // --- DYNAMIC FAULT INJECTION SIMULATION ---
        if (step_count == 3) {
            std::cout << "\n------------------------------------------\n";
            std::cout << " [EVENT] DYNAMIC FAULT: Meteor Impact at (4,4)!\n";
            std::cout << "------------------------------------------\n";
            
            injector.trigger_meteor_crash(4, 4, 2);
            graph = Graph::grid_to_graph(grid);
            planner.plan_path();
            std::cout << "------------------------------------------\n\n";
        }
    }

    // ==========================================
    // 5. POST-MISSION SENSOR DIAGNOSTICS
    // ==========================================
    std::cout << "\nRunning Final Sensor Diagnostics...\n";
    std::cout << "------------------------------------------\n";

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

    // ==========================================
    // 6. SENSORBUFFER VERIFICATION TESTS
    // ==========================================
    std::cout << "\nRunning SensorBuffer Unit Verification...\n";
    std::cout << "------------------------------------------\n";

    // Test 1: Capacity and Size Check
    std::cout << "[Test 1] Buffer Size: " << imu_buffer.size() 
              << " / Capacity: " << imu_buffer.capacity() << "\n";

    // Test 2: get_latest()
    std::optional<SensorMeasurement> latest = imu_buffer.get_latest();
    if (latest.has_value()) {
        auto data = std::get<IMUData>(latest->data);
        std::cout << "[Test 2] get_latest() Accel Z: " << data.accel.z << " m/s^2 (Timestamp: " 
                  << latest->timestamp << " ms)\n";
    }

    // Test 3: get_n_most_recent()
    auto recent_readings = imu_buffer.get_n_most_recent(3);
    std::cout << "[Test 3] Fetched " << recent_readings.size() << " recent entries:\n";
    for (size_t i = 0; i < recent_readings.size(); ++i) {
        auto data = std::get<IMUData>(recent_readings[i].data);
        std::cout << "         Entry [" << i << "] Timestamp: " << recent_readings[i].timestamp 
                  << " ms | Accel Z: " << data.accel.z << " m/s^2\n";
    }

    // Test 4: clear()
    imu_buffer.clear();
    std::cout << "[Test 4] After clear() -> empty(): " << (imu_buffer.empty() ? "true" : "false") 
              << " | size(): " << imu_buffer.size() << "\n";

    std::cout << "==========================================\n";
    return 0;
}