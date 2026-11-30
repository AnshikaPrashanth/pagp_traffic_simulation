#include "benchmark/benchmark_suite.hpp"
#include <iostream>

int main(int argc, char* argv[]) {
    std::cout << "========================================================================\n";
    std::cout << "  CPU-Parallel Urban Traffic Simulation: Benchmark & Optimization Suite\n";
    std::cout << "========================================================================\n";

    std::size_t vehicles = 2000;
    if (argc > 1) {
        vehicles = static_cast<std::size_t>(std::atoi(argv[1]));
        if (vehicles < 100) vehicles = 100;
    }

    traffic::BenchmarkSuite suite;
    suite.runAll(vehicles);

    std::string csv_file = "benchmark_results.csv";
    if (suite.exportToCSV(csv_file)) {
        std::cout << "[SUCCESS] Benchmark metrics exported to " << csv_file << "\n";
    }

    return 0;
}
