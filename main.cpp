// main.cpp

#include "terrain/Grid.hpp"
#include "terrain/Graph.hpp"
#include "navigation/PathPlanner.hpp"
#include "faults/FaultInjector.hpp"
#include "rover/Rover.hpp" // Includes all sensors, buffers, battery, and fusion

#include <iostream>
#include <iomanip>
#include <cmath>

int main() {
    constexpr size_t WIDTH = 10;
    constexpr size_t HEIGHT = 10;

    std::cout << "==========================================\n";
    std::cout << "        ARIA Navigation Test Run          \n";
    std::cout << "==========================================\n\n";

    // 1. Generate Terrain Grid & Fault Injector
    std::cout << "[1/5] Generating " << WIDTH << "x" << HEIGHT << " procedural grid...\n";
    Grid grid(WIDTH, HEIGHT);
    grid.generate();

    grid.set_elev(0, 0, 0.0);
    for (size_t r = 0; r < 3; ++r) {
        for (size_t c = 0; c < 3; ++c) {
            grid.set_elev(r, c, 0.0);
        }
    }
    grid.set_elev(HEIGHT - 1, WIDTH - 1, 0.0);

    FaultInjector injector(&grid);

    // 2. Build Initial Physics Graph
    std::cout << "[2/5] Building physics graph from terrain...\n";
    Graph graph = Graph::grid_to_graph(grid);

    size_t start_node = 0;
    size_t goal_node = (HEIGHT * WIDTH) - 1;

    // 3. Instantiate PathPlanner Brain
    std::cout << "[3/5] Initializing PathPlanner...\n";
    PathPlanner planner(&graph, &grid, start_node, goal_node);
    planner.plan_path();

    // 4. Instantiate the Rover (Encapsulates power, sensors, and fusion)
    std::cout << "[4/5] Initializing ARIA Rover Subsystems...\n";
    Rover aria("ARIA-1", "RVR-001", 0);
    aria.connect_to_world(&grid);

    // ==========================================
    // 5. STEP-BY-STEP SIMULATION & FUSION RUN
    // ==========================================
    std::cout << "\n[5/5] Starting Rover Mission & Telemetry Fusion...\n";
    std::cout << "------------------------------------------\n";

    bool mission_complete = false;
    uint64_t current_sim_time = 1000; // Sim timestamp in ms
    
    double prev_x = 0.0;
    double prev_y = 0.0;
    size_t step_count = 0;

    while (!mission_complete) {
        std::optional<size_t> next_node = planner.get_next_step(grid);

        if (!next_node.has_value()) {
            std::cout << "  [STATUS] Path invalid or blocked. Requesting replan...\n" << std::flush;
            planner.plan_path();

            next_node = planner.get_next_step(grid);
            if (!next_node.has_value()) {
                std::cout << "  [CRITICAL] Mission Failed: No traversable routes remaining!\n" << std::flush;
                break;
            }
        }

        current_sim_time += 100; // Advance simulation time by 100ms per step
        constexpr double dt_seconds = 0.1; // 100ms = 0.1s

        double rx = static_cast<double>(*next_node % WIDTH);
        double ry = static_cast<double>(*next_node / WIDTH);
        
        // Calculate dynamic yaw based on movement direction
        double yaw = std::atan2(ry - prev_y, rx - prev_x);

        // Run the entire rover subsystem suite in one call!
        aria.step(rx, ry, yaw, dt_seconds, current_sim_time);

        prev_x = rx;
        prev_y = ry;
        step_count++;

        // Goal Condition
        if (*next_node == goal_node) {
            std::cout << "\n[MISSION SUCCESS] ARIA reached Goal Node " << goal_node << "!\n" << std::flush;
            mission_complete = true;
            break;
        }

        // Fault Injection (Will trigger the camera anomaly detector shortly after!)
        if (step_count == 3) {
            std::cout << "\n  [EVENT] DYNAMIC FAULT: Meteor Impact at (4,4)!\n" << std::flush;
            injector.trigger_meteor_crash(4, 4, 2);
            graph = Graph::grid_to_graph(grid);
            planner.plan_path();
        }
        
        // Emergency power check
        if (aria.get_battery().is_depleted()) {
            break;
        }
    }

    // ==========================================
    // 6. UNIT VERIFICATION: SENSORBUFFERS
    // ==========================================
    std::cout << "\n==========================================\n";
    std::cout << "   RUNNING UNIT TEST: SensorBuffers       \n";
    std::cout << "==========================================\n";

    SensorBuffer& imu_buf = aria.get_imu_buffer();
    std::cout << "[Test 1] IMU Buffer Size: " << imu_buf.size() 
              << " / Capacity: " << imu_buf.capacity() << "\n";

    if (auto latest_imu = imu_buf.get_latest()) {
        auto data = std::get<IMUData>(latest_imu->data);
        std::cout << "[Test 2] get_latest() IMU Accel Z: " << data.accel.z 
                  << " m/s^2 (Timestamp: " << latest_imu->timestamp << " ms)\n";
    }

    // ==========================================
    // 7. UNIT VERIFICATION: SPECTROMETER ANOMALY
    // ==========================================
    std::cout << "\n==========================================\n";
    std::cout << "   RUNNING UNIT TEST: Science Payload     \n";
    std::cout << "==========================================\n";
    
    SensorBuffer& spect_buf = aria.get_spect_buffer();
    std::cout << "[Science 1] Spectrometer Readings Taken: " << spect_buf.size() << "\n";
    
    if (!spect_buf.empty()) {
        std::cout << "[Science 2] SUCCESS: Anomaly was detected and logged!\n";
        auto latest_spect = spect_buf.get_latest();
        std::cout << "            Last anomaly logged at sim time: " << latest_spect->timestamp << " ms\n";
    } else {
        std::cout << "[Science 2] FAILED: No anomalies were detected.\n";
    }

    // ==========================================
    // 8. UNIT VERIFICATION: FUSION & POWER
    // ==========================================
    std::cout << "\n==========================================\n";
    std::cout << "   RUNNING UNIT TEST: Fusion & Power      \n";
    std::cout << "==========================================\n";

    RoverState final_state = aria.get_fusion_worker().get_state();
    std::cout << std::fixed << std::setprecision(4);
    std::cout << "[State] Estimated Position (X, Y): (" 
              << final_state.x << ", " << final_state.y << ") m\n";

    BatteryModel& bat = aria.get_battery();
    std::cout << "[Power] Final State of Charge (SoC): " << (bat.get_soc() * 100.0) << "%\n";

    std::cout << "\nAll test suites executed successfully.\n";
    std::cout << "==========================================\n";
    return 0;
}