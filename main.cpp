// main.cpp

#include "terrain/Grid.hpp"
#include "terrain/Graph.hpp"
#include "navigation/PathPlanner.hpp"
#include "rover/Rover.hpp"
#include "telemetry/Logger.hpp"
#include "mission/MissionControl.hpp"

#include <filesystem>
#include <iomanip>
#include <iostream>
#include <variant>

int main() {
    constexpr size_t WIDTH = 10;
    constexpr size_t HEIGHT = 10;

    constexpr size_t START_NODE = 0;
    constexpr size_t GOAL_NODE = (WIDTH * HEIGHT) - 1;

    std::cout << "==========================================\n";
    std::cout << "           ARIA Mission Startup           \n";
    std::cout << "==========================================\n\n";

    // ==========================================
    // 1. Generate the simulated Martian terrain
    // ==========================================
    std::cout << "[1/5] Generating " << WIDTH << "x" << HEIGHT << " terrain...\n";

    Grid grid(WIDTH, HEIGHT);
    grid.generate();

    // Seed geological science targets.
    grid.set_material(6, 7, MaterialType::HEMATITE);
    grid.set_material(8, 3, MaterialType::BASALT_ROCK);
    grid.set_material(2, 7, MaterialType::QUARTZ_SILICA);

    // Give ARIA a safe, flat deployment zone.
    for (size_t row = 0; row < 3; ++row) {
        for (size_t col = 0; col < 3; ++col) {
            grid.set_elev(row, col, 0.0);
        }
    }

    // Ensure the mission target itself starts traversable.
    grid.set_elev(HEIGHT - 1, WIDTH - 1, 0.0);

    // ==========================================
    // 2. Convert terrain into navigation graph
    // ==========================================
    std::cout << "[2/5] Building navigation graph...\n";

    Graph graph = Graph::grid_to_graph(grid);

    // ==========================================
    // 3. Initialize telemetry + path planning
    // ==========================================
    std::cout << "[3/5] Initializing mission systems...\n";

    std::filesystem::create_directories("logs");
    Logger logger("logs/mission.log");

    PathPlanner planner(&graph, &grid, &logger, START_NODE, GOAL_NODE);

    // ==========================================
    // 4. Initialize ARIA
    // ==========================================
    std::cout << "[4/5] Initializing ARIA rover...\n";

    Rover aria("ARIA-1", "RVR-001", 0, &logger);

    aria.connect_to_world(&grid);

    // ==========================================
    // 5. Give MissionControl full mission control
    // ==========================================
    std::cout << "[5/5] Starting Mission Control...\n\n";

    MissionControl mission_control(grid, graph, planner, aria, logger);

    mission_control.run();

    // ==========================================
    // Post-mission integration verification
    // ==========================================
    std::cout << "\n==========================================\n";
    std::cout << "       ARIA Integration Verification      \n";
    std::cout << "==========================================\n";

    SensorBuffer& imu_buffer = aria.get_imu_buffer();
    std::cout << "[IMU] Buffer: " << imu_buffer.size() << " / " << imu_buffer.capacity() << '\n';

    if (auto latest_imu = imu_buffer.get_latest()) {
        if (const auto* imu_data =
                std::get_if<IMUData>(&latest_imu->data)) {

            std::cout << std::fixed << std::setprecision(4);
            std::cout << "[IMU] Latest accel Z: " << imu_data->accel.z << " m/s^2 at " << latest_imu->timestamp << " ms\n";
        }
    }

    SensorBuffer& spect_buffer = aria.get_spect_buffer();
    std::cout << "[SCIENCE] Spectrometer readings: "
              << spect_buffer.size()
              << '\n';

    std::cout << std::setprecision(2); std::cout << "[POWER] Final battery SoC: " << (aria.get_battery().get_soc() * 100.0) 
              << "%\n";

    std::cout << "[TIME] Final simulation timestamp: " << mission_control.get_current_sim_time() << " ms\n";

    std::cout << "==========================================\n";
    std::cout << "             ARIA Run Complete            \n";
    std::cout << "==========================================\n";

    return 0;
}
