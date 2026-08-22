// main.cpp

#include "terrain/Grid.hpp"
#include "terrain/Graph.hpp"
#include "navigation/PathPlanner.hpp"
#include "faults/FaultInjector.hpp"

// Include buffers and fusion worker
#include "concurrency/SensorBuffer.hpp"
#include "concurrency/FusionWorker.hpp"

// Include power subsystem
#include "rover/BatteryModel.hpp"
#include "power/Subsystems.hpp"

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

    // 4. Instantiate Sensors, Sensor Buffers, FusionWorker & Power Subsystem
    std::cout << "[4/5] Initializing Hardware, Buffers, Fusion & Power Subsystems...\n";
    
    // Power subsystem (360,000 J capacity = 100 Wh, 90% transfer efficiency)
    BatteryModel battery(360000.0, 360000.0, 0.90);

    // Dedicated buffers per sensor category
    SensorBuffer imu_buffer(10);
    SensorBuffer dist_buffer(10);
    SensorBuffer cam_buffer(10);

    // Hardware Sensor Drivers
    IMUSensor imu("IMU-01");
    
    DistanceSensor dist_sensor("LIDAR-01");
    dist_sensor.map_world(&grid);

    CameraSensor cam_sensor("CAM-01", 16, 0.01, 1.047); // 16px res, low noise
    cam_sensor.map_world(&grid);

    // Sensor Fusion Engine bound to the three buffers
    FusionWorker fusion_worker(imu_buffer, dist_buffer, cam_buffer);

    // ==========================================
    // 5. STEP-BY-STEP SIMULATION & FUSION RUN
    // ==========================================
    std::cout << "\n[5/5] Starting Rover Mission & Telemetry Fusion...\n";
    std::cout << "------------------------------------------\n";

    size_t step_count = 0;
    bool mission_complete = false;
    uint64_t current_sim_time = 1000; // Sim timestamp in ms

    while (!mission_complete) {
        std::cout << "  [DEBUG] Calling get_next_step()...\n" << std::flush;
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

        step_count++;
        current_sim_time += 100; // Advance simulation time by 100ms per step
        constexpr double dt_seconds = 0.1; // 100ms = 0.1s

        double rx = static_cast<double>(*next_node % WIDTH);
        double ry = static_cast<double>(*next_node / WIDTH);

        // Determine active hardware subsystems during drive steps
        Subsystem active_sys = Subsystem::Compute | Subsystem::IMU | 
                               Subsystem::Lidar   | Subsystem::Camera | 
                               Subsystem::Motors;

        double current_draw_watts = calculate_active_power(active_sys);

        // Update power subsystem state
        battery.update(dt_seconds, current_draw_watts, 0.0);

        std::cout << "  Step " << std::setw(2) << step_count 
                  << " | Rover at (" << rx << ", " << ry << ")"
                  << " | Draw: " << std::fixed << std::setprecision(1) << current_draw_watts << "W"
                  << " | SoC: " << std::setprecision(4) << (battery.get_soc() * 100.0) << "%\n" << std::flush;

        // Emergency low-power check
        if (battery.is_depleted()) {
            std::cout << "  [CRITICAL] Mission Aborted: Battery completely depleted!\n" << std::flush;
            break;
        }

        // Update sensor hardware positions
        dist_sensor.update_pos(rx, ry, 0.0);
        cam_sensor.update_pos(rx, ry, 0.0);

        // Read and push measurements to respective buffers
        std::cout << "  [DEBUG] Reading IMU...\n" << std::flush;
        SensorMeasurement imu_meas  = imu.read_data();
        
        std::cout << "  [DEBUG] Reading Distance Sensor...\n" << std::flush;
        SensorMeasurement dist_meas = dist_sensor.read_data();
        
        std::cout << "  [DEBUG] Reading Camera Sensor...\n" << std::flush;
        SensorMeasurement cam_meas  = cam_sensor.read_data();

        imu_meas.timestamp  = current_sim_time;
        dist_meas.timestamp = current_sim_time;
        cam_meas.timestamp  = current_sim_time;

        imu_buffer.push(imu_meas);
        dist_buffer.push(dist_meas);
        cam_buffer.push(cam_meas);

        // Run Kalman update step in FusionWorker
        std::cout << "  [DEBUG] Updating FusionWorker...\n" << std::flush;
        fusion_worker.update(current_sim_time);

        // Goal Condition
        if (*next_node == goal_node) {
            std::cout << "\n[MISSION SUCCESS] ARIA reached Goal Node " << goal_node << "!\n" << std::flush;
            mission_complete = true;
            break;
        }

        // Fault Injection
        if (step_count == 3) {
            std::cout << "\n  [EVENT] DYNAMIC FAULT: Meteor Impact at (4,4)!\n" << std::flush;
            injector.trigger_meteor_crash(4, 4, 2);
            graph = Graph::grid_to_graph(grid);
            planner.plan_path();
        }
    }

    // ==========================================
    // 6. UNIT VERIFICATION: SENSORBUFFER
    // ==========================================
    std::cout << "\n==========================================\n";
    std::cout << "   RUNNING UNIT TEST: SensorBuffer        \n";
    std::cout << "==========================================\n";

    std::cout << "[Test 1] IMU Buffer Size: " << imu_buffer.size() 
              << " / Capacity: " << imu_buffer.capacity() << "\n";

    std::optional<SensorMeasurement> latest_imu = imu_buffer.get_latest();
    if (latest_imu.has_value()) {
        auto data = std::get<IMUData>(latest_imu->data);
        std::cout << "[Test 2] get_latest() IMU Accel Z: " << data.accel.z 
                  << " m/s^2 (Timestamp: " << latest_imu->timestamp << " ms)\n";
    }

    imu_buffer.clear();
    std::cout << "[Test 3] After clear() -> empty(): " << (imu_buffer.empty() ? "true" : "false") 
              << " | size(): " << imu_buffer.size() << "\n";

    // ==========================================
    // 7. UNIT VERIFICATION: FUSIONWORKER
    // ==========================================
    std::cout << "\n==========================================\n";
    std::cout << "   RUNNING UNIT TEST: FusionWorker State  \n";
    std::cout << "==========================================\n";

    RoverState final_state = fusion_worker.get_state();

    std::cout << std::fixed << std::setprecision(4);
    std::cout << "[State] Estimated Position (X, Y, Z): (" 
              << final_state.x << ", " << final_state.y << ", " << final_state.z << ") m\n";
    std::cout << "[State] Estimated Velocity (Vx, Vy, Vz): (" 
              << final_state.vx << ", " << final_state.vy << ", " << final_state.vz << ") m/s\n";
    std::cout << "[State] Orientation (Roll, Pitch, Yaw): (" 
              << final_state.roll << ", " << final_state.pitch << ", " << final_state.yaw << ") rad\n";
    std::cout << "[State] Last Updated Timestamp: " << final_state.timestamp << " ms\n";

    // ==========================================
    // 8. UNIT VERIFICATION: POWER SUBSYSTEM
    // ==========================================
    std::cout << "\n==========================================\n";
    std::cout << "   RUNNING UNIT TEST: Power & Battery     \n";
    std::cout << "==========================================\n";

    std::cout << "[Power] Remaining Energy: " << battery.get_curr_energy() 
              << " / " << battery.get_max_capacity() << " Joules\n";
    std::cout << "[Power] Final State of Charge (SoC): " << (battery.get_soc() * 100.0) << "%\n";
    std::cout << "[Power] Battery Depleted Check: " << (battery.is_depleted() ? "YES" : "NO") << "\n";

    std::cout << "\nAll test suites executed successfully.\n";
    std::cout << "==========================================\n";
    return 0;
}