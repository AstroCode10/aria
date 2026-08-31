# ARIA
## Autonomous Reconnaissance and Intelligence Architecture

ARIA is a **C++20 autonomous Mars-rover simulation** that integrates navigation, sensing, sensor fusion, fault tolerance, power management, telemetry, and mission-level control.

Built as the capstone of a self-directed C++ → space robotics roadmap, ARIA explores how independent rover subsystems can operate together as one autonomous mission architecture.

## What ARIA Does

- Generates procedural terrain with elevation, hazards, and geological materials.
- Converts terrain into a physics-aware graph.
- Plans and replans routes using A*.
- Rejects terrain that exceeds rover slope limits.
- Simulates IMU, LiDAR, NavCam, and spectrometer sensors.
- Fuses noisy sensor measurements into an estimated rover state.
- Tracks subsystem power draw and battery state.
- Detects camera anomalies and conditionally triggers science measurements.
- Injects rockslides and meteor impacts.
- Rebuilds the graph after terrain changes.
- Logs telemetry, payloads, warnings, faults, and mission events.
- Coordinates the full simulation through `MissionControl`.

## Architecture

```text
                         MissionControl
                              |
          +-------------------+-------------------+
          |                   |                   |
     PathPlanner             Rover              Logger
          |                   |
        Graph          +------+------+
          |            |      |      |
         Grid        Sensors Buffers Battery
          ^                   |
          |              FusionWorker
     FaultInjector
```

`MissionControl` acts as the mission executive while each subsystem retains its own responsibility.

## Engineering Highlights

**Physics-aware navigation:** terrain traversal cost includes distance and elevation gradient:

```text
Cost = distance + W_slope * (|Δz| / distance)
```

Unsafe slope edges are removed before A* runs. `PathPlanner` consumes routes step-by-step and replans when the current path becomes invalid.

**Dynamic faults:** rockslides become hard hazards, while meteor impacts deform terrain into an excavation pit and ejecta rim. After a fault, ARIA rebuilds the graph and replans.

**Sensor suite:** ARIA simulates a 6-DOF IMU with Martian gravity, Time-of-Flight LiDAR with raymarching, a multi-ray NavCam, and a spectrometer with simulated mineral signatures.

**Autonomous science:** the spectrometer activates only when localized NavCam roughness exceeds a sliding-window variance threshold:

```text
threshold = median_variance * 5.42
```

**Sensor fusion:** `FusionWorker` combines noisy measurements using coordinate transforms, kinematic prediction, and Kalman-style correction.

**Power system:** battery energy is updated from net subsystem power:

```text
P_net = P_generated * efficiency - P_draw
ΔE = P_net * Δt
```

## Latest Integrated Mission

A full MissionControl-driven run on a generated **10×10 terrain** completed successfully:

```text
Start:               Node 0
Goal:                Node 99
Final position:      (9.0, 9.0)
Mission status:      SUCCESS
Simulation time:     1.2 s
Final timestamp:     1200 ms
Battery SoC:         99.98%
IMU buffer:          10 / 10
Spectrometer reads:  7
```

Dynamic terrain deformation and mid-mission replanning were validated separately during FaultInjector and PathPlanner testing.

## Build

ARIA uses **C++20** and **CMake**.

### Linux / WSL

```bash
sudo apt update
sudo apt install build-essential cmake gdb
mkdir -p build-linux && cd build-linux
cmake ..
cmake --build . -j
./ARIA
```

### Windows

```powershell
cmake -S . -B build
cmake --build build -j
.\build\ARIA.exe
```

Keep `build/` for Windows and `build-linux/` for Linux/WSL.

> Windows Smart App Control may block locally compiled unsigned executables. WSL/Linux provides a development alternative without disabling the security feature.

## Tech Stack

**C++20 · CMake · GCC / MinGW UCRT64 · STL · `std::optional` · `std::variant` · `std::priority_queue` · `std::mutex` · `std::mt19937` · `std::format`**

## Current Status

ARIA currently includes procedural terrain, physics-aware A* navigation, dynamic fault injection, simulated rover sensors, anomaly-triggered science measurements, thread-safe telemetry buffers, sensor fusion, battery modeling, structured logging, and a live Mission Control executive.

ARIA is a **software simulation**, not flight-certified rover software or a physical rover implementation.

Potential next steps include mission replay/visualization, larger terrain maps, configurable mission scenarios, stronger fusion validation, and hardware-in-the-loop testing.

## Development Log

The repository also includes a chronological development log documenting ARIA's engineering decisions, mathematical models, debugging process, failed approaches, and integration milestones.

---

**ARIA — Autonomous Reconnaissance and Intelligence Architecture**
