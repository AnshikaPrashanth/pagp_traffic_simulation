#pragma once

#include "spatial/spatial_hash.hpp"
#include "vehicles/idm_mobil.hpp"
#include "parallel/adaptive_scheduler.hpp"
#include "parallel/simd_physics.hpp"
#include "optimization/adaptive_signal.hpp"
#include <vector>
#include <memory>
#include <chrono>
#include <atomic>
#include <string>

namespace traffic {

/**
 * @brief Scheduling policies for parallel CPU execution
 */
enum class SchedulingPolicy {
    STATIC = 0,
    DYNAMIC = 1,
    GUIDED = 2,
    ADAPTIVE = 3
};

/**
 * @brief Immutable snapshot representing a vehicle's state at a discrete time step t.
 * 
 * Used for Jacobi-style double buffering to guarantee data-race-free concurrent execution.
 */
struct VehicleSnapshot {
    int id = -1;
    VehicleProfile profile;
    Vec2d position;          // (x, y) coordinates in meters
    Vec2d target_position;   // destination point
    double speed = 0.0;      // m/s
    double acceleration = 0.0; // m/s^2
    double heading = 0.0;    // radians
    int road_id = 0;
    int lane_id = 0;
    int target_lane_id = 0;
    double road_distance = 0.0; // longitudinal coordinate along current road
    double road_length = 100.0;  // length of current road segment
    double road_speed_limit = 33.3;

    bool is_arrived = false;
    bool is_waiting = false;
    double wait_time = 0.0;
    double total_travel_time = 0.0;

    std::vector<Vec2d> waypoints;
    std::vector<int> waypoint_road_ids;
    std::vector<double> waypoint_speed_limits;
    std::size_t waypoint_index = 0;
};

/**
 * @brief Performance telemetry per simulation step
 */
struct StepTelemetry {
    double step_time_ms = 0.0;
    double spatial_build_time_ms = 0.0;
    double vehicle_update_time_ms = 0.0;
    std::size_t active_vehicles = 0;
    std::size_t arrived_vehicles = 0;
    double average_speed = 0.0;
    double average_wait_time = 0.0;
    double throughput_vps = 0.0; // Vehicle updates per second
    int thread_count = 1;
    SchedulingPolicy policy = SchedulingPolicy::STATIC;
    std::vector<std::size_t> worker_work_counts;
    std::vector<double> worker_time_ms;
    double work_count_imbalance = 0.0;
    double load_imbalance = 0.0;
};

/**
 * @brief CPU-Parallel Simulation Engine using OpenMP and Jacobi double buffering.
 */
class ParallelSimulationEngine {
public:
    explicit ParallelSimulationEngine(int num_threads = 0);
    ~ParallelSimulationEngine() = default;

    /// Set CPU worker thread count (0 = auto-detect hardware concurrency)
    void setThreadCount(int threads);
    int getThreadCount() const { return num_threads_; }

    /// Set OpenMP scheduling policy
    void setSchedulingPolicy(SchedulingPolicy policy) { policy_ = policy; }
    SchedulingPolicy getSchedulingPolicy() const { return policy_; }

    /// Set chunk size for dynamic/guided scheduling
    void setChunkSize(int chunk_size) { chunk_size_ = chunk_size > 0 ? chunk_size : 32; }
    int getChunkSize() const { return chunk_size_; }

    /// Enable or disable SIMD AVX2 acceleration
    void setSIMDEnabled(bool enabled) { simd_enabled_ = enabled; }
    bool isSIMDEnabled() const { return simd_enabled_; }
    void setSignalManager(const AdaptiveSignalManager* manager) { signal_manager_ = manager; }

    /// Access adaptive scheduler
    CongestionAwareScheduler& getAdaptiveScheduler() { return adaptive_scheduler_; }
    const CongestionAwareScheduler& getAdaptiveScheduler() const { return adaptive_scheduler_; }
    double getLoadImbalance() const { return adaptive_scheduler_.getLoadImbalance(); }

    /// Initialize vehicle population in double buffers
    void initializeVehicles(const std::vector<VehicleSnapshot>& initial_vehicles);
    void appendVehicles(const std::vector<VehicleSnapshot>& vehicles);

    /// Advance simulation by one discrete time step dt (e.g. 0.1s or 0.2s)
    StepTelemetry step(double dt = 0.1);

    /// Read-only access to current state buffer (safe for GUI or serialization)
    const std::vector<VehicleSnapshot>& getCurrentBuffer() const { return *read_buffer_; }

    /// Get current spatial hash grid
    const SpatialHashGrid& getSpatialGrid() const { return spatial_grid_; }

    /// Total simulation elapsed time (simulated seconds)
    double getSimulatedTime() const { return simulated_time_; }

    /// Total step count completed
    std::size_t getStepCount() const { return step_count_; }

    /// Latest step telemetry
    const StepTelemetry& getLatestTelemetry() const { return latest_telemetry_; }

    /// Check if all vehicles have reached their destinations
    bool isAllArrived() const;

    /// Sequential baseline step execution (for benchmarking and speedup validation)
    StepTelemetry stepSequential(double dt = 0.1);

private:
    void rebuildSpatialGrid();
    void updateSingleVehicle(const VehicleSnapshot& ego, VehicleSnapshot& next_ego, double dt);

    int num_threads_;
    SchedulingPolicy policy_ = SchedulingPolicy::STATIC;
    int chunk_size_ = 32;
    bool simd_enabled_ = true;
    CongestionAwareScheduler adaptive_scheduler_;

    // Double buffers: ping-pong
    std::vector<VehicleSnapshot> buffer_a_;
    std::vector<VehicleSnapshot> buffer_b_;
    std::vector<VehicleSnapshot>* read_buffer_ = &buffer_a_;
    std::vector<VehicleSnapshot>* write_buffer_ = &buffer_b_;

    SpatialHashGrid spatial_grid_;
    double simulated_time_ = 0.0;
    std::size_t step_count_ = 0;
    StepTelemetry latest_telemetry_;
    const AdaptiveSignalManager* signal_manager_ = nullptr;
};

} // namespace traffic
