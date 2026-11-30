#pragma once

#include "spatial/spatial_hash.hpp"
#include <vector>
#include <cstdint>
#include <algorithm>
#include <numeric>

namespace traffic {

/**
 * @brief Spatial region/domain in the simulation grid
 */
struct SpatialRegion {
    int id = 0;
    int grid_x = 0;
    int grid_y = 0;
    Vec2d min_bounds;
    Vec2d max_bounds;

    int vehicle_count = 0;
    int interaction_count = 0;
    int signal_count = 0;
    double estimated_workload = 0.0;
    std::vector<int> vehicle_indices; // Indices into simulation state buffer

    bool contains(const Vec2d& p) const {
        return p.x >= min_bounds.x && p.x < max_bounds.x &&
               p.y >= min_bounds.y && p.y < max_bounds.y;
    }
};

/**
 * @brief Thread workload partition
 */
struct ThreadPartition {
    int thread_id = 0;
    double total_workload = 0.0;
    std::vector<int> region_ids;
    std::vector<int> vehicle_indices;
};

/**
 * @brief Congestion-Aware Adaptive Spatial Partitioning and Scheduler
 * 
 * Novel research implementation dynamically distributing simulation workload
 * based on regional vehicle density and interaction complexity.
 */
class CongestionAwareScheduler {
public:
    CongestionAwareScheduler(int grid_subdivisions = 4, int num_threads = 4);
    ~CongestionAwareScheduler() = default;

    void setSubdivisions(int subdivisions);
    int getSubdivisions() const { return subdivisions_; }

    void setThreadCount(int num_threads);
    int getThreadCount() const { return num_threads_; }

    /// Setup spatial decomposition bounds
    void configureBounds(const Vec2d& min_bounds, const Vec2d& max_bounds);

    /// Compute workload per region from current vehicle entities
    void evaluateWorkload(const std::vector<SpatialEntity>& entities, double interaction_radius = 35.0);

    /// Distribute regions among worker threads using Longest Processing Time (LPT) bin packing
    void partitionWorkload();

    /// Get thread partitions
    const std::vector<ThreadPartition>& getPartitions() const { return partitions_; }
    const std::vector<SpatialRegion>& getRegions() const { return regions_; }

    /// Imbalance metric: (Max_load - Mean_load) / Mean_load
    double getLoadImbalance() const { return latest_imbalance_; }

    /// Static uniform partition (for benchmark comparison against adaptive)
    void partitionStaticUniform();

private:
    int subdivisions_ = 4;
    int num_threads_ = 4;
    Vec2d min_bounds_{0.0, 0.0};
    Vec2d max_bounds_{1000.0, 1000.0};
    double region_w_ = 250.0;
    double region_h_ = 250.0;

    std::vector<SpatialRegion> regions_;
    std::vector<ThreadPartition> partitions_;
    double latest_imbalance_ = 0.0;
};

} // namespace traffic
