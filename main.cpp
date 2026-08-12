// main.cpp

#include "terrain/Grid.hpp"
#include "terrain/Graph.hpp"
#include "navigation/AStar.hpp"
#include "faults/FaultInjector.hpp" // Integrated FaultInjector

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
    FaultInjector injector(&grid);

    // 2. Build Initial Directed Physics Graph
    std::cout << "[2/5] Converting grid to directed physics graph...\n";
    Graph graph = Graph::grid_to_graph(grid);

    size_t start_node = 0;
    size_t goal_node = (HEIGHT * WIDTH) - 1;

    // 3. Initial A* Pathfinding
    std::cout << "[3/5] Running initial A* path planning...\n";
    Result result = a_star(graph, start_node, goal_node, WIDTH);

    if (result.path.empty()) {
        std::cout << "Pathfinding Failed: Goal unreachable.\n";
    } else {
        std::cout << "Initial Path Found! (Steps: " << result.path.size() - 1 << ")\n";
    }

    // ==========================================
    // 4. DYNAMIC FAULT INJECTION & RE-PLANNING
    // ==========================================
    std::cout << "\n[4/5] Injecting Dynamic Fault (Meteor Impact)...\n";
    std::cout << "------------------------------------------\n";
    
    // Trigger a meteor crash near the center of the grid (radius = 2)
    injector.trigger_meteor_crash(4, 4, 2);

    // Re-build physics graph with newly deformed terrain elevations
    std::cout << "\nRebuilding physics graph from modified terrain...\n";
    graph = Graph::grid_to_graph(grid);

    // Execute re-planning loop
    std::cout << "Re-running A* pathfinder around crash site...\n";
    Result new_result = a_star(graph, start_node, goal_node, WIDTH);

    if (new_result.path.empty()) {
        std::cout << "Re-planning Failed: Crater completely blocked all traversable routes!\n";
    } else {
        std::cout << "New Path Calculated! (Updated Steps: " << new_result.path.size() - 1 << ")\n";
    }

    // ==========================================
    // 5. SENSOR DIAGNOSTICS TEST SUITE
    // ==========================================
    std::cout << "\n[5/5] Running Sensor Diagnostics...\n";
    std::cout << "------------------------------------------\n";

    // Initialize Sensors
    IMUSensor imu("IMU-01");
    CameraSensor navcam("CAM-01", 10, 0.001, 1.57); // 10 pixels for cleaner console output
    DistanceSensor lidar("LIDAR-01");
    SpectrometerSensor spec("SPEC-01");

    // Mount sensors to updated grid
    navcam.map_world(&grid);
    lidar.map_world(&grid);
    
    // Simulate Rover state at Start Node (0, 0) pointing East (Yaw = 0.0)
    imu.set_state(0.05, 0.0, 0.0); // Slight pitch up
    navcam.update_pos(0.0, 0.0, 0.0);
    lidar.update_pos(0.0, 0.0, 0.0);
    spec.set_target_material(MaterialType::BASALT_ROCK);

    // --- TEST IMU ---
    SensorMeasurement imu_meas = imu.read_data();
    if (imu_meas.valid) {
        auto data = std::get<IMUData>(imu_meas.data);
        std::cout << "[IMU] Accel Z: " << std::fixed << std::setprecision(4) 
                  << data.accel.z << " m/s^2 | Gyro Z: " << data.gyro.z << " rad/s\n";
    }

    // --- TEST LiDAR ---
    SensorMeasurement lidar_meas = lidar.read_data();
    if (lidar_meas.valid) {
        auto data = std::get<DistanceData>(lidar_meas.data);
        std::cout << "[LiDAR] Forward Obstacle Distance: " << data.distance << " m\n";
    }

    // --- TEST Camera ---
    SensorMeasurement cam_meas = navcam.read_data();
    if (cam_meas.valid) {
        auto data = std::get<CameraData>(cam_meas.data);
        std::cout << "[NavCam] 1D Depth Map (Raw Pixels):\n[ ";
        for (uint8_t pixel : data.raw_pixels) {
            std::cout << static_cast<int>(pixel) << " "; 
        }
        std::cout << "]\n";
    }

    // --- TEST Spectrometer ---
    SensorMeasurement spec_meas = spec.read_data();
    if (spec_meas.valid) {
        auto data = std::get<SpectrometerData>(spec_meas.data);
        std::cout << "[Spectrometer] Spectral Sweep Complete. Peak detected at: ";
        
        double max_intensity = -1.0;
        double peak_wavelength = 0.0;
        for (size_t i = 0; i < data.wavelengths.size(); ++i) {
            if (data.intensities[i] > max_intensity) {
                max_intensity = data.intensities[i];
                peak_wavelength = data.wavelengths[i];
            }
        }
        std::cout << peak_wavelength << " nm (" << max_intensity << " intensity)\n";
    }

    std::cout << "==========================================\n";
    return 0;
}