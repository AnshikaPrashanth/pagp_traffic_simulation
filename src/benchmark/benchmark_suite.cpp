#include "benchmark/benchmark_suite.hpp"
#include "parallel/simd_physics.hpp"
#include <chrono>
#include <fstream>
#include <iomanip>
#include <random>
#include <cmath>

#ifdef _OPENMP
#include <omp.h>
#endif

namespace traffic {

std::vector<VehicleSnapshot> BenchmarkSuite::generateTestVehicles(std::size_t count, bool clustered) {
    std::vector<VehicleSnapshot> vehicles;
    vehicles.reserve(count);

    std::mt19937 rng(42);
    std::uniform_real_distribution<double> dist_speed(5.0, 15.0);
    std::uniform_real_distribution<double> dist_x(0.0, 2000.0);
    std::uniform_real_distribution<double> dist_y(0.0, 2000.0);

    // Hotspot distribution: 65% in small cluster [800..1200]
    std::uniform_real_distribution<double> dist_hotspot_x(800.0, 1200.0);
    std::uniform_real_distribution<double> dist_hotspot_y(800.0, 1200.0);

    for (std::size_t i = 0; i < count; ++i) {
        VehicleSnapshot v;
        v.id = static_cast<int>(i);

        // Heterogeneous profile selection
        int type_choice = i % 10;
        if (type_choice == 0) v.profile = VehicleProfile::makeEmergency();
        else if (type_choice <= 2) v.profile = VehicleProfile::makeBus();
        else if (type_choice <= 4) v.profile = VehicleProfile::makeTruck();
        else v.profile = VehicleProfile::makeCar();

        double x = 0.0, y = 0.0;
        if (clustered && (i % 10 < 7)) {
            x = dist_hotspot_x(rng);
            y = dist_hotspot_y(rng);
        } else {
            x = dist_x(rng);
            y = dist_y(rng);
        }

        v.position = {x, y};
        v.speed = dist_speed(rng);
        v.heading = 0.0;
        v.road_id = static_cast<int>(y / 150.0);
        v.lane_id = static_cast<int>(i % 2);

        // Path towards opposite side of network
        v.waypoints = {Vec2d{x + 500.0, y}, Vec2d{x + 1000.0, y}};
        v.waypoint_index = 0;

        vehicles.push_back(v);
    }
    return vehicles;
}

void BenchmarkSuite::runThreadScalability(std::size_t vehicle_count, int steps) {
    std::cout << "\n[BENCHMARK] Running CPU Thread Scalability Battery (" << vehicle_count << " vehicles, " << steps << " steps)...\n";

    int max_threads = 1;
#ifdef _OPENMP
    max_threads = omp_get_max_threads();
#endif

    std::vector<int> thread_configs = {1, 2, 4};
    if (max_threads >= 8) thread_configs.push_back(8);
    if (max_threads >= 12) thread_configs.push_back(12);
    if (max_threads > 12 && max_threads != 12) thread_configs.push_back(max_threads);

    double baseline_time = 0.0;
    // Sequential execution is the reference for speedup and efficiency.
    {
        ParallelSimulationEngine engine(1);
        auto test_data = generateTestVehicles(vehicle_count, false);
        engine.initializeVehicles(test_data);
        engine.stepSequential(0.1);
        const auto start = std::chrono::high_resolution_clock::now();
        for (int s = 0; s < steps; ++s) engine.stepSequential(0.1);
        const auto end = std::chrono::high_resolution_clock::now();
        const double elapsed_ms = std::chrono::duration<double, std::milli>(end - start).count();
        BenchmarkEntry entry;
        entry.test_name = "Thread Scalability";
        entry.thread_count = 1;
        entry.policy = "SEQUENTIAL";
        entry.vehicle_count = vehicle_count;
        entry.time_ms = elapsed_ms;
        entry.speedup = 1.0;
        entry.efficiency = 1.0;
        entry.throughput_vps = elapsed_ms > 0 ? vehicle_count * steps * 1000.0 / elapsed_ms : 0.0;
        entry.load_imbalance = engine.getLatestTelemetry().load_imbalance;
        entry.notes = "Sequential reference";
        entries_.push_back(entry);
        baseline_time = elapsed_ms;
    }

    for (int threads : thread_configs) {
        ParallelSimulationEngine engine(threads);
        engine.setSchedulingPolicy(SchedulingPolicy::STATIC);
        auto test_data = generateTestVehicles(vehicle_count, false);
        engine.initializeVehicles(test_data);

        // Warmup
        engine.step(0.1);

        auto start = std::chrono::high_resolution_clock::now();
        for (int s = 0; s < steps; ++s) {
            engine.step(0.1);
        }
        auto end = std::chrono::high_resolution_clock::now();
        std::chrono::duration<double, std::milli> duration = end - start;
        double elapsed_ms = duration.count();

        double speedup = (elapsed_ms > 0.0) ? (baseline_time / elapsed_ms) : 1.0;
        double efficiency = speedup / threads;
        double vps = (vehicle_count * steps * 1000.0) / elapsed_ms;

        BenchmarkEntry entry;
        entry.test_name = "Thread Scalability";
        entry.thread_count = threads;
        entry.policy = "STATIC";
        entry.vehicle_count = vehicle_count;
        entry.time_ms = elapsed_ms;
        entry.speedup = speedup;
        entry.efficiency = efficiency;
        entry.throughput_vps = vps;
        entry.load_imbalance = engine.getLatestTelemetry().load_imbalance;
        entry.notes = (threads == 1) ? "OpenMP one-thread" : "OpenMP multithreaded";
        entries_.push_back(entry);
    }
}

void BenchmarkSuite::runSchedulingComparison(std::size_t vehicle_count, int steps) {
    std::cout << "\n[BENCHMARK] Running Scheduling Policy Comparison under Non-Uniform Congestion (" << vehicle_count << " vehicles)...\n";

    int test_threads = 4;
#ifdef _OPENMP
    test_threads = std::min(8, omp_get_max_threads());
#endif

    std::vector<std::pair<SchedulingPolicy, std::string>> policies = {
        {SchedulingPolicy::STATIC, "STATIC"},
        {SchedulingPolicy::DYNAMIC, "DYNAMIC"},
        {SchedulingPolicy::GUIDED, "GUIDED"},
        {SchedulingPolicy::ADAPTIVE, "CONGESTION_ADAPTIVE"}
    };

    double static_time = 0.0;

    for (const auto& [policy, name] : policies) {
        ParallelSimulationEngine engine(test_threads);
        engine.setSchedulingPolicy(policy);
        auto clustered_data = generateTestVehicles(vehicle_count, true);
        engine.initializeVehicles(clustered_data);

        // Warmup
        engine.step(0.1);

        auto start = std::chrono::high_resolution_clock::now();
        for (int s = 0; s < steps; ++s) {
            engine.step(0.1);
        }
        auto end = std::chrono::high_resolution_clock::now();
        std::chrono::duration<double, std::milli> duration = end - start;
        double elapsed_ms = duration.count();

        if (policy == SchedulingPolicy::STATIC) {
            static_time = elapsed_ms;
        }

        double speedup = (elapsed_ms > 0.0) ? (static_time / elapsed_ms) : 1.0;
        double vps = (vehicle_count * steps * 1000.0) / elapsed_ms;

        BenchmarkEntry entry;
        entry.test_name = "Scheduling Policy";
        entry.thread_count = test_threads;
        entry.policy = name;
        entry.vehicle_count = vehicle_count;
        entry.time_ms = elapsed_ms;
        entry.speedup = speedup;
        entry.efficiency = speedup / test_threads;
        entry.throughput_vps = vps;
        entry.load_imbalance = engine.getLatestTelemetry().load_imbalance;
        entry.notes = (policy == SchedulingPolicy::ADAPTIVE) ? "Workload-Partitioned" : "OpenMP Built-in";
        entries_.push_back(entry);
    }
}

void BenchmarkSuite::runSIMDBenchmark(std::size_t count, int repetitions) {
    std::cout << "\n[BENCHMARK] Running AVX2 Vectorized vs Scalar IDM Physics (" << count << " vehicles)...\n";

    std::vector<double> speeds(count, 12.0);
    std::vector<double> lead_speeds(count, 10.0);
    std::vector<double> gaps(count, 18.0);
    std::vector<int> has_leaders(count, 1);
    std::vector<double> accel_scalar(count, 0.0);
    std::vector<double> accel_simd(count, 0.0);

    IDMParameters params;

    // 1. Scalar Reference
    auto start_scalar = std::chrono::high_resolution_clock::now();
    for (int r = 0; r < repetitions; ++r) {
        SIMDPhysics::computeIDMBatchScalar(speeds.data(), lead_speeds.data(), gaps.data(),
                                           has_leaders.data(), accel_scalar.data(), count, params);
    }
    auto end_scalar = std::chrono::high_resolution_clock::now();
    std::chrono::duration<double, std::milli> dur_scalar = end_scalar - start_scalar;
    double scalar_ms = dur_scalar.count() / repetitions;

    // 2. SIMD (AVX2)
    auto start_simd = std::chrono::high_resolution_clock::now();
    for (int r = 0; r < repetitions; ++r) {
        SIMDPhysics::computeIDMBatch(speeds.data(), lead_speeds.data(), gaps.data(),
                                     has_leaders.data(), accel_simd.data(), count, params);
    }
    auto end_simd = std::chrono::high_resolution_clock::now();
    std::chrono::duration<double, std::milli> dur_simd = end_simd - start_simd;
    double simd_ms = dur_simd.count() / repetitions;

    double speedup = (simd_ms > 0.0) ? (scalar_ms / simd_ms) : 1.0;
    double max_abs_error = 0.0;
    for (std::size_t i = 0; i < count; ++i)
        max_abs_error = std::max(max_abs_error, std::abs(accel_scalar[i] - accel_simd[i]));

    BenchmarkEntry entry_scalar;
    entry_scalar.test_name = "SIMD Physics Kernel";
    entry_scalar.thread_count = 1;
    entry_scalar.policy = "SCALAR";
    entry_scalar.vehicle_count = count;
    entry_scalar.time_ms = scalar_ms;
    entry_scalar.speedup = 1.0;
    entry_scalar.efficiency = 1.0;
    entry_scalar.throughput_vps = (count * 1000.0) / scalar_ms;
    entry_scalar.notes = "Standard Scalar Loop";
    entries_.push_back(entry_scalar);

    BenchmarkEntry entry_simd;
    entry_simd.test_name = "SIMD Physics Kernel";
    entry_simd.thread_count = 1;
    entry_simd.policy = SIMDPhysics::isAVX2Supported() ? "AVX2_SIMD" : "SCALAR_FALLBACK";
    entry_simd.vehicle_count = count;
    entry_simd.time_ms = simd_ms;
    entry_simd.speedup = speedup;
    entry_simd.efficiency = speedup;
    entry_simd.throughput_vps = (count * 1000.0) / simd_ms;
    entry_simd.notes = std::string(SIMDPhysics::isAVX2Supported() ? "AVX2 256-bit;" : "AVX2 unavailable; scalar fallback;")
        + " max scalar error=" + std::to_string(max_abs_error)
        + (max_abs_error <= 1e-4 ? "; validation=PASS" : "; validation=FAIL");
    entries_.push_back(entry_simd);
}

void BenchmarkSuite::runSpatialHashBenchmark(const std::vector<std::size_t>& vehicle_counts) {
    std::cout << "\n[BENCHMARK] Running Spatial Hash Grid vs Naive O(N^2) Neighbor Detection...\n";

    for (std::size_t n : vehicle_counts) {
        std::vector<SpatialEntity> entities;
        entities.reserve(n);
        for (std::size_t i = 0; i < n; ++i) {
            SpatialEntity e;
            e.id = static_cast<int>(i);
            e.position = {static_cast<double>((i * 17) % 1500), static_cast<double>((i * 23) % 1500)};
            e.heading = 0.0;
            e.speed = 12.0;
            e.lane_id = static_cast<int>(i % 2);
            e.road_id = static_cast<int>(i % 10);
            entities.push_back(e);
        }

        SpatialHashGrid grid(35.0);
        grid.build(entities);

        // Query radius for 100 samples
        int sample_count = std::min(static_cast<int>(n), 100);

        // 1. Spatial Hash
        auto start_hash = std::chrono::high_resolution_clock::now();
        for (int i = 0; i < sample_count; ++i) {
            grid.queryRadius(entities[i].position, 50.0);
        }
        auto end_hash = std::chrono::high_resolution_clock::now();
        std::chrono::duration<double, std::micro> dur_hash = end_hash - start_hash;

        // 2. Naive All-Pairs
        auto start_naive = std::chrono::high_resolution_clock::now();
        for (int i = 0; i < sample_count; ++i) {
            grid.naiveRadiusSearch(entities, entities[i].position, 50.0);
        }
        auto end_naive = std::chrono::high_resolution_clock::now();
        std::chrono::duration<double, std::micro> dur_naive = end_naive - start_naive;

        double speedup = (dur_hash.count() > 0.0) ? (dur_naive.count() / dur_hash.count()) : 1.0;

        BenchmarkEntry entry;
        entry.test_name = "Spatial Indexing";
        entry.thread_count = 1;
        entry.policy = "SPATIAL_HASH";
        entry.vehicle_count = n;
        entry.time_ms = dur_hash.count() / 1000.0;
        entry.speedup = speedup;
        entry.efficiency = speedup;
        entry.throughput_vps = (sample_count * 1000000.0) / dur_hash.count();
        entry.notes = "Speedup vs Naive O(N^2)";
        entries_.push_back(entry);
    }
}

void BenchmarkSuite::runAll(std::size_t base_vehicle_count) {
    entries_.clear();
    runThreadScalability(base_vehicle_count, 15);
    runSchedulingComparison(base_vehicle_count + 500, 15);
    runSIMDBenchmark(40000, 5);
    runSpatialHashBenchmark({250, 1000, 2500});
    printResults();
}

void BenchmarkSuite::printResults() const {
    std::cout << "\n"
              << "====================================================================================================\n"
              << "                  CPU-PARALLEL TRAFFIC SIMULATION BENCHMARK REPORT                                  \n"
              << "====================================================================================================\n"
              << std::left << std::setw(22) << "Test Name"
              << std::setw(9) << "Threads"
              << std::setw(20) << "Policy / Mode"
              << std::setw(10) << "Vehicles"
              << std::setw(12) << "Time (ms)"
              << std::setw(10) << "Speedup"
              << std::setw(12) << "Efficiency"
              << std::setw(14) << "Throughput(vps)"
              << "Notes\n"
              << "----------------------------------------------------------------------------------------------------\n";

    for (const auto& e : entries_) {
        std::cout << std::left << std::setw(22) << e.test_name
                  << std::setw(9) << e.thread_count
                  << std::setw(20) << e.policy
                  << std::setw(10) << e.vehicle_count
                  << std::setw(12) << std::fixed << std::setprecision(2) << e.time_ms
                  << std::setw(10) << std::fixed << std::setprecision(2) << (std::to_string(e.speedup).substr(0, 4) + "x")
                  << std::setw(12) << std::fixed << std::setprecision(2) << e.efficiency
                  << std::setw(14) << std::fixed << std::setprecision(0) << e.throughput_vps
                  << e.notes << "\n";
    }
    std::cout << "====================================================================================================\n\n";
}

bool BenchmarkSuite::exportToCSV(const std::string& filepath) const {
    std::ofstream out(filepath);
    if (!out.is_open()) return false;

    out << "TestName,Threads,Policy,Vehicles,TimeMs,Speedup,Efficiency,ThroughputVPS,LoadImbalance,Notes\n";
    for (const auto& e : entries_) {
        out << e.test_name << ","
            << e.thread_count << ","
            << e.policy << ","
            << e.vehicle_count << ","
            << e.time_ms << ","
            << e.speedup << ","
            << e.efficiency << ","
            << e.throughput_vps << ","
            << e.load_imbalance << ","
            << e.notes << "\n";
    }
    return true;
}

} // namespace traffic
