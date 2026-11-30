# Traffic Simulation

A high-performance traffic simulation system demonstrating concurrency patterns, pathfinding algorithms, and parallel computing. Built with C++17, SFML for visualization, and OpenMP for parallel processing.

## Features

- **Concurrent Traffic Management**: Thread-safe vehicle movement and traffic light state management using mutexes and condition variables
- **A\* Pathfinding**: Efficient shortest-path computation for vehicle routing through the city grid
- **OpenMP Parallelization**: Parallel processing for vehicle updates and traffic light cycling
- **Interactive GUI**: Real-time visualization with SFML showing vehicles, traffic lights, and road network

## Requirements

- C++17 or later
- CMake 3.10+
- [SFML](https://www.sfml-dev.org/) 2.5+
- OpenMP (GCC on Linux, MSVC on Windows)

### Installing Dependencies

**Ubuntu/Debian:**
```bash
sudo apt-get install cmake libsfml-dev libomp-dev
```

**Windows (vcpkg):**
```bash
# Install vcpkg first, then:
vcpkg install sfml:x64-windows
vcpkg integrate install
```

## Building

```bash
mkdir build && cd build
cmake ..
cmake --build .
```

The compiled executable will be placed in the `build` directory.

### Building on Windows

**Using vcpkg (recommended):**
```bash
mkdir build && cd build
cmake .. -DCMAKE_TOOLCHAIN_FILE=[vcpkg root]/scripts/buildsystems/vcpkg.cmake
cmake --build . --config Release
```

**Using Visual Studio:**
```bash
mkdir build && cd build
cmake .. -G "Visual Studio 17 2022"
cmake --build . --config Release
```

## Usage

```bash
./traffic_simulation [options]
```

The window size scales dynamically based on the `--cell-size` and `--grid` options, allowing you to adjust the simulation to your display.

### Command Line Options

| Option | Description | Default |
|--------|-------------|---------|
| `--no-gui` | Run simulation without GUI (headless mode) | `false` |
| `--vehicles <N>` | Number of vehicles in simulation | `10` |
| `--grid <N>` | Grid size (N x N intersections) | `5` |
| `--cell-size <N>` | Cell size in pixels | `60` |
| `--green <N>` | Green light duration (seconds) | `5` |
| `--yellow <N>` | Yellow light duration (seconds) | `2` |
| `--red <N>` | Red light duration (seconds) | `5` |

### Examples

Run with default settings:
```bash
./traffic_simulation
```

Run headless with 20 vehicles on a 7x7 grid:
```bash
./traffic_simulation --no-gui --vehicles 20 --grid 7
```

Custom traffic light timings:
```bash
./traffic_simulation --green 8 --yellow 3 --red 10
```

# Run with larger window (1.5x scale factor):
```bash
./traffic_simulation --cell-size 60
```

# Run with smaller window:
```bash
./traffic_simulation --cell-size 30
```

## Project Structure

```
Parallel-Traffic-Simulation/
├── CMakeLists.txt              # Build configuration (cross-platform)
├── tests/
│   ├── CMakeLists.txt
│   ├── test_main.cpp
│   ├── city_test.cpp
│   ├── common_types_test.cpp
│   ├── pathfinder_test.cpp
│   ├── traffic_test.cpp
│   ├── vehicle_test.cpp
│   └── test_framework.hpp
├── include/
│   ├── city/
│   │   ├── city.hpp
│   │   ├── intersection.hpp
│   │   └── street.hpp
│   ├── common/
│   │   ├── constants.hpp
│   │   ├── logger.hpp
│   │   ├── simulation_controller.hpp
│   │   └── types.hpp
│   ├── gui/
│   │   ├── control_panel.hpp
│   │   ├── renderer.hpp
│   │   └── simulation_window.hpp
│   ├── monitoring/
│   │   ├── metrics.hpp
│   │   └── metrics_collector.hpp
│   ├── traffic/
│   │   ├── semaphore.hpp
│   │   └── semaphore_controller.hpp
│   └── vehicle/
│       ├── pathfinder.hpp
│       ├── vehicle.hpp
│       └── vehicle_manager.hpp
└── src/
    ├── main.cpp
    ├── city/
    │   ├── city.cpp
    │   ├── intersection.cpp
    │   └── street.cpp
    ├── common/
    │   ├── logger.cpp
    │   ├── simulation_controller.cpp
    │   └── types.cpp
    ├── gui/
    │   ├── control_panel.cpp
    │   ├── renderer.cpp
    │   └── simulation_window.cpp
    ├── monitoring/
    │   ├── metrics.cpp
    │   └── metrics_collector.cpp
    ├── traffic/
    │   ├── semaphore.cpp
    │   └── semaphore_controller.cpp
    └── vehicle/
        ├── pathfinder.cpp
        ├── vehicle.cpp
        └── vehicle_manager.cpp
```

1. **CityGrid** manages the road network and intersections
2. **TrafficLight** objects coordinate vehicle flow at intersections using condition variables
3. **Vehicle** objects navigate using A* pathfinding
4. **Simulation** orchestrates the parallel execution with OpenMP

For a detailed architecture diagram, see [docs/scheme.drawio](docs/scheme.drawio).

## Contributing

1. Fork the repository
2. Create a feature branch (`git checkout -b feature/amazing-feature`)
3. Commit your changes (`git commit -m 'Add amazing feature'`)
4. Push to the branch (`git push origin feature/amazing-feature`)
5. Open a Pull Request

Please ensure code follows existing style and includes appropriate tests.

## Optimization and web dashboard

The project includes an adaptive signal controller and a FastAPI dashboard service in `backend/`. The signal controller calculates an approximate Webster cycle split from measured approach queues and supports max-pressure green extensions bounded by minimum and maximum green times. The web service exposes road closure and emergency dispatch controls, scenario selection, and fixed-time versus adaptive comparisons.

### Start the dashboard

Requirements: Python 3.10+, Node.js 18+, and npm.

```bash
python -m venv .venv
# Windows PowerShell: .venv\Scripts\Activate.ps1
# macOS/Linux: source .venv/bin/activate
pip install -r backend/requirements.txt
cd frontend
npm install
npm run build
cd ..
python -m uvicorn backend.app:app --host 127.0.0.1 --port 8000
```

Open `http://127.0.0.1:8000`. The FastAPI backend launches `build/Release/traffic_simulation.exe --engine-service` as a persistent C++ OpenMP subprocess and exchanges JSON Lines over stdin/stdout. Build the C++ executable before starting FastAPI. For frontend development, run `npm run dev` from `frontend/`; Vite proxies `/api` and `/ws` to the backend. The map uses OpenStreetMap raster tiles by default and needs internet access for the basemap. CARTO tiles are optional: set `VITE_CARTO_KEY` in `frontend/.env.local` and rebuild. CPU core percentages come from host `psutil`; per-worker vehicle counts and time come from the most recent C++ OpenMP step. They are empty before an engine step has run.

### API surface

- `GET /api/network`, `GET /api/status`, `GET /api/scenarios`
- `POST /api/simulation/start|pause|reset|config`
- `POST /api/scenarios/select`, `POST /api/scenarios/compare`
- `POST /api/incident/block_road`, `POST /api/incident/emergency`
- `WS /ws/simulation` streams C++ engine vehicle positions, signal state, road occupancy, OpenMP work counters, simulation metrics, and host CPU core percentages.

`data/manhattan_network.json` is the bundled GeoJSON road sample. The loader reuses shared coordinates, splits line crossings into intersections, preserves road names/lane counts/speed limits/one-way directions, and creates routes along road polylines. The bundled sample is hand-authored and is not a verified OSM extract; replace it with a properly attributed OSM-derived GeoJSON network for real-world coverage. The dashboard does not download OSM road geometry automatically.

Scenario selection, thread count, OpenMP scheduling policy, signal mode, reset, road closure, emergency dispatch, and fixed-time/pressure comparison are sent to the C++ process. The comparison endpoint runs two C++ simulations. Current vehicle-update throughput counts updates per wall-clock second, not completed trips per second. CPU core utilization is host-wide and is separate from per-worker workload counts.

### Run validation and benchmarks

```powershell
# From the repository root; tests are in their own CMake project.
cmake -S tests -B build_tests
cmake --build build_tests --config Release
.\build_tests\Release\run_tests.exe
.\build_tests\Release\traffic_benchmark.exe 1000
```

The benchmark writes `benchmark_results.csv` in its current working directory. It reports sequential versus OpenMP thread scaling, static/dynamic/guided/congestion-aware scheduling, scalar versus AVX2 IDM kernel timing with scalar-error validation, and spatial hash comparisons. Each reported scheduling time is a single timed run, so repeat runs and statistical summaries are needed before treating small differences as research conclusions. Results depend on the machine and workload; the adaptive scheduler's workload estimation adds pairwise work within each region and may outweigh scheduling gains.

## Run the project

### Windows: run the existing C++ application

From the repository root in PowerShell:

```powershell
.\build\Release\traffic_simulation.exe --vehicles 30 --grid 7
```

This opens the SFML city view. Close the window or press `Esc` to exit. If the binary is not present, build it first using the clean-build instructions below. You can check the supported options with:

```powershell
.\build\Release\traffic_simulation.exe --help
```

### Build the C++ application on Windows

Install CMake, Visual Studio C++ build tools, OpenMP support, and SFML 2.5+. With vcpkg installed and `VCPKG_ROOT` set:

```powershell
cmake -S . -B build -DCMAKE_TOOLCHAIN_FILE="$env:VCPKG_ROOT/scripts/buildsystems/vcpkg.cmake"
cmake --build build --config Release
.\build\Release\traffic_simulation.exe --vehicles 30 --grid 7
```

To run without the graphical window:

```powershell
.\build\Release\traffic_simulation.exe --no-gui --vehicles 30 --grid 7
```

Useful options include `--vehicles N`, `--grid N`, `--cell-size N`, `--green N`, `--yellow N`, `--red N`, `--routes FILE`, and `--benchmark`. The `--benchmark` option runs a routing comparison before the application starts; it is distinct from the full benchmark suite below.

### Run the C++ tests and benchmark suite

After configuring/building the tests in `build_tests`:

```powershell
cmake -S tests -B build_tests
cmake --build build_tests --config Release
.\build_tests\Release\run_tests.exe
.\build_tests\Release\traffic_benchmark.exe 2000
```

The test executable runs the unit and integration checks. The benchmark program compares scaling and scheduling configurations and writes `benchmark_results.csv` to its current working directory.

### Run the React dashboard and FastAPI service

Install Python 3.10+, Node.js 18+, and npm. From the repository root in PowerShell:

```powershell
py -m venv .venv
.\.venv\Scripts\Activate.ps1
py -m pip install -r backend/requirements.txt
cd frontend
npm install
npm run build
cd ..
py -m uvicorn backend.app:app --host 127.0.0.1 --port 8000
```

Then open `http://127.0.0.1:8000`. For frontend development with Vite hot reload, leave the API running in one terminal and run this in another:

```powershell
cd frontend
npm run dev
```

Open the Vite URL it prints (usually `http://localhost:5173`). The map tiles need an internet connection. `psutil` provides host CPU core usage; without it, the dashboard labels the fallback workload display.

## Explore the project

Start at the project root and follow the code by layer:

| Area | Where to look | What it does |
|---|---|---|
| Application entry and command-line options | `src/main.cpp` | Parses flags, initializes the city simulation, and selects GUI or headless execution. |
| City model and SFML view | `src/city/`, `src/gui/`, `include/city/`, `include/gui/` | Grid intersections, streets, lights, vehicle drawing, and interactive simulation controls. |
| Simulation lifecycle and legacy vehicle management | `src/common/simulation_controller.cpp`, `src/vehicle/` | Starts, pauses, steps, routes, and tracks the original city simulation. |
| Parallel engine and vehicle physics | `include/parallel/`, `src/parallel/`, `include/vehicles/`, `src/vehicles/` | Jacobi double buffers, OpenMP updates, adaptive spatial scheduling, SIMD physics, IDM, and MOBIL. |
| Road graph and sample network | `include/network/`, `src/network/`, `data/manhattan_network.json` | Directed road edges, geographic projection, GeoJSON loading, and congestion-aware A* routes. |
| Signal optimization and scenarios | `include/optimization/`, `src/optimization/` | Webster queue-demand splits, pressure-based green extension, emergency preemption, closures, and scenario comparisons. |
| Metrics and benchmark suite | `include/monitoring/`, `src/monitoring/`, `include/benchmark/`, `src/benchmark/` | Runtime measurements, benchmark runs, speedup/throughput reporting, and CSV export. |
| Web service | `backend/app.py` | REST controls and the `/ws/simulation` real-time state stream. |
| React dashboard | `frontend/src/`, `frontend/package.json` | Live map, signal/vehicle overlays, charts, host CPU display, incident controls, and scenario comparison. |
| Tests | `tests/` | Existing test framework plus city, routing, traffic, vehicle, parallel, network, optimization, and benchmark checks. |

### What to try in the SFML application

The main window shows the city grid, traffic lights, moving vehicles, and a toolbar. Use **Pause**, **Continue**, and **Next Step** in the toolbar, or press `Space` to pause/resume and `Esc` to quit. Try different vehicle counts and grid sizes from the command line to see how density changes the scene.

### What to try in the web dashboard

Use **Start/Pause** to control the stream and **Reset** to reinitialize demand. Switch between weekday, peak-hour, road-closure, emergency, and adaptive-signal scenarios. Close/reopen a road segment, dispatch an emergency vehicle, and compare fixed-time with adaptive/pressure signal timing. Click roads, signals, or vehicles on the map for their current details. The telemetry panel plots speed and waiting time, displays worker settings and host CPU core usage, and the comparison panel reports both control strategies.

### How the main technical features fit together

- The parallel engine reads one immutable vehicle-state buffer and writes the next buffer each tick, then swaps buffers. That Jacobi update pattern avoids shared writes while OpenMP workers update vehicles.
- The spatial hash narrows nearby-vehicle searches. The adaptive scheduler estimates work in spatial regions and distributes regions across worker partitions; the benchmark suite lets you compare policies and thread counts.
- IDM computes longitudinal acceleration and MOBIL evaluates lane changes. Vehicle profiles tune behavior for cars, buses, trucks, and emergency vehicles.
- The directed road graph stores intersections and road segments. A* routing can use live congestion costs, while the scenario layer can block edges and plan emergency routes.
- The signal controller measures approach queues, computes a Webster-style timing split, and can use pressure-based extensions with configured green-time bounds. The Python dashboard simulation also applies red/yellow stopping behavior at its signalized intersections.
- The dashboard currently visualizes a separate Python reference simulation. Its worker-count/scheduling selectors are configuration metadata; they do not change the C++ OpenMP engine. The C++ simulation and benchmark suite are run through their own executables.
