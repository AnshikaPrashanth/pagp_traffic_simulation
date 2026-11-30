#pragma once

#include "parallel/parallel_engine.hpp"
#include "network/road_network.hpp"
#include <vector>
#include <string>
#include <iostream>

namespace traffic {

struct BenchmarkEntry {
    std::string test_name;
    int thread_count = 1;
    std::string policy;
    std::size_t vehicle_count = 0;
    double time_ms = 0.0;
    double speedup = 1.0;
    double efficiency = 1.0;
    double throughput_vps = 0.0;
    double load_imbalance = 0.0;
    std::string notes;
};

class BenchmarkSuite {
public:
    BenchmarkSuite() = default;

    /// Run full benchmark battery
    void runAll(std::size_t base_vehicle_count = 2000);

    /// Benchmark thread scalability (1, 2, 4, 8, 12 threads)
    void runThreadScalability(std::size_t vehicle_count = 2000, int steps = 15);

    /// Benchmark scheduling policies under non-uniform clustered congestion
    void runSchedulingComparison(std::size_t vehicle_count = 2500, int steps = 15);

    /// Benchmark AVX2 SIMD vectorization vs scalar execution
    void runSIMDBenchmark(std::size_t count = 50000, int repetitions = 5);

    /// Benchmark Spatial Hash Grid vs Naive O(N^2) neighbor queries
    void runSpatialHashBenchmark(const std::vector<std::size_t>& vehicle_counts = {250, 1000, 2500});

    /// Print formatted ASCII tables
    void printResults() const;

    /// Export benchmark logs to CSV for analysis and dashboard plotting
    bool exportToCSV(const std::string& filepath) const;

    const std::vector<BenchmarkEntry>& getEntries() const { return entries_; }

private:
    std::vector<VehicleSnapshot> generateTestVehicles(std::size_t count, bool clustered = false);
    std::vector<BenchmarkEntry> entries_;
};

} // namespace traffic
