// main.cpp

// main.cpp

#include "terrain/Grid.hpp"
#include "terrain/Graph.hpp"
#include "navigation/AStar.hpp"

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

    // 1. Generate Terrain Grid
    std::cout << "[1/4] Generating " << WIDTH << "x" << HEIGHT << " procedural grid...\n";
    Grid grid(WIDTH, HEIGHT);
    grid.generate();

    // 2. Build Directed Physics Graph
    std::cout << "[2/4] Converting grid to directed physics graph...\n";
    Graph graph = Graph::grid_to_graph(grid);

    size_t start_node = 0;
    size_t goal_node = (HEIGHT * WIDTH) - 1;

    // 3. Execute A* Pathfinding
    std::cout << "[3/4] Running A* path planning...\n";
    Result result = a_star(graph, start_node, goal_node, WIDTH);

    if (result.path.empty()) {
        std::cout << "Pathfinding Failed: Goal unreachable.\n";
    } else {
        std::cout << "Path Successfully Found! (Steps: " << result.path.size() - 1 << ")\n";
    }

    // ==========================================
    // 4. SENSOR DIAGNOSTICS TEST SUITE
    // ==========================================
    std::cout << "\n[4/4] Running Sensor Diagnostics...\n";
    std::cout << "------------------------------------------\n";

    // Initialize Sensors
    IMUSensor imu("IMU-01");
    CameraSensor navcam("CAM-01", 10, 0.001, 1.57); // 10 pixels for cleaner console output
    DistanceSensor lidar("LIDAR-01");
    SpectrometerSensor spec("SPEC-01");

    // Mount sensors to grid and set initial rover state
    navcam.map_world(&grid);
    lidar.map_world(&grid);
    
    // Simulate Rover state at Start Node (0, 0) pointing East (Yaw = 0.0)
    imu.set_state(0.05, 0.0, 0.0); // Slight pitch up
    navcam.update_pos(0.0, 0.0, 0.0);
    lidar.update_pos(0.0, 0.0, 0.0);
    spec.set_target_material(MaterialType::BASALT_ROCK);

    // --- TEST IMU ---
    SensorMeasurement imu_meas = imu.read_data();
    // Change data.accel[2] and data.gyro[2] to .z
    // Change data.accel[2] and data.gyro[2] to .z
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
            // Print as integer (0-255) instead of ASCII char
            std::cout << static_cast<int>(pixel) << " "; 
        }
        std::cout << "]\n";
    }

    // --- TEST Spectrometer ---
    SensorMeasurement spec_meas = spec.read_data();
    if (spec_meas.valid) {
        auto data = std::get<SpectrometerData>(spec_meas.data);
        std::cout << "[Spectrometer] Spectral Sweep Complete. Peak detected at: ";
        
        // Find wavelength with highest intensity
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