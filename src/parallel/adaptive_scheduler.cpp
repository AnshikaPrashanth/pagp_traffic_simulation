#include "parallel/adaptive_scheduler.hpp"
#include <cmath>
#include <queue>

namespace traffic {

CongestionAwareScheduler::CongestionAwareScheduler(int subdivisions, int num_threads)
    : subdivisions_(std::max(1, subdivisions)),
      num_threads_(std::max(1, num_threads)) {
    configureBounds({0.0, 0.0}, {1000.0, 1000.0});
}

void CongestionAwareScheduler::setSubdivisions(int subdivisions) {
    subdivisions_ = std::max(1, subdivisions);
    configureBounds(min_bounds_, max_bounds_);
}

void CongestionAwareScheduler::setThreadCount(int num_threads) {
    num_threads_ = std::max(1, num_threads);
}

void CongestionAwareScheduler::configureBounds(const Vec2d& min_bounds, const Vec2d& max_bounds) {
    min_bounds_ = min_bounds;
    max_bounds_ = max_bounds;

    double total_w = std::max(10.0, max_bounds_.x - min_bounds_.x);
    double total_h = std::max(10.0, max_bounds_.y - min_bounds_.y);
    region_w_ = total_w / subdivisions_;
    region_h_ = total_h / subdivisions_;

    regions_.clear();
    regions_.reserve(subdivisions_ * subdivisions_);

    int id = 0;
    for (int y = 0; y < subdivisions_; ++y) {
        for (int x = 0; x < subdivisions_; ++x) {
            SpatialRegion r;
            r.id = id++;
            r.grid_x = x;
            r.grid_y = y;
            r.min_bounds = {min_bounds_.x + x * region_w_, min_bounds_.y + y * region_h_};
            r.max_bounds = {min_bounds_.x + (x + 1) * region_w_, min_bounds_.y + (y + 1) * region_h_};
            regions_.push_back(r);
        }
    }
}

void CongestionAwareScheduler::evaluateWorkload(const std::vector<SpatialEntity>& entities, double interaction_radius) {
    // Reset regions
    for (auto& r : regions_) {
        r.vehicle_count = 0;
        r.interaction_count = 0;
        r.estimated_workload = 0.0;
        r.vehicle_indices.clear();
    }

    if (regions_.empty() || region_w_ <= 0.0 || region_h_ <= 0.0) return;

    // 1. Assign entities to regions
    for (std::size_t i = 0; i < entities.size(); ++i) {
        const auto& e = entities[i];
        int gx = static_cast<int>((e.position.x - min_bounds_.x) / region_w_);
        int gy = static_cast<int>((e.position.y - min_bounds_.y) / region_h_);

        gx = std::clamp(gx, 0, subdivisions_ - 1);
        gy = std::clamp(gy, 0, subdivisions_ - 1);

        int rid = gy * subdivisions_ + gx;
        regions_[rid].vehicle_count++;
        regions_[rid].vehicle_indices.push_back(static_cast<int>(i));
    }

    // 2. Count local vehicle interactions (density and close headway)
    double r2 = interaction_radius * interaction_radius;
    for (auto& r : regions_) {
        int interactions = 0;
        const auto& idxs = r.vehicle_indices;
        for (std::size_t a = 0; a < idxs.size(); ++a) {
            for (std::size_t b = a + 1; b < idxs.size(); ++b) {
                if (entities[idxs[a]].position.distanceSquaredTo(entities[idxs[b]].position) <= r2) {
                    interactions++;
                }
            }
        }
        r.interaction_count = interactions;

        // Dynamic workload model: W = alpha * N_veh + beta * N_interactions
        // Interaction complexity accounts for IDM proximity and MOBIL calculations
        r.estimated_workload = 1.0 * r.vehicle_count + 2.5 * r.interaction_count;
    }
}

void CongestionAwareScheduler::partitionWorkload() {
    partitions_.clear();
    partitions_.resize(num_threads_);
    for (int p = 0; p < num_threads_; ++p) {
        partitions_[p].thread_id = p;
        partitions_[p].total_workload = 0.0;
    }

    if (regions_.empty()) return;

    // Sort regions descending by workload (Longest Processing Time first)
    std::vector<int> sorted_region_ids(regions_.size());
    std::iota(sorted_region_ids.begin(), sorted_region_ids.end(), 0);
    std::sort(sorted_region_ids.begin(), sorted_region_ids.end(), [&](int a, int b) {
        return regions_[a].estimated_workload > regions_[b].estimated_workload;
    });

    // Min-heap to assign next heaviest region to least loaded worker
    struct ThreadLoad {
        int thread_id;
        double load;
        bool operator>(const ThreadLoad& o) const { return load > o.load; }
    };

    std::priority_queue<ThreadLoad, std::vector<ThreadLoad>, std::greater<ThreadLoad>> min_heap;
    for (int p = 0; p < num_threads_; ++p) {
        min_heap.push({p, 0.0});
    }

    for (int rid : sorted_region_ids) {
        auto top = min_heap.top();
        min_heap.pop();

        int p = top.thread_id;
        partitions_[p].region_ids.push_back(rid);
        partitions_[p].total_workload += regions_[rid].estimated_workload;
        partitions_[p].vehicle_indices.insert(
            partitions_[p].vehicle_indices.end(),
            regions_[rid].vehicle_indices.begin(),
            regions_[rid].vehicle_indices.end()
        );

        top.load = partitions_[p].total_workload;
        min_heap.push(top);
    }

    // Calculate load imbalance metric
    double max_load = 0.0;
    double sum_load = 0.0;
    for (const auto& part : partitions_) {
        max_load = std::max(max_load, part.total_workload);
        sum_load += part.total_workload;
    }
    double mean_load = sum_load / std::max(1, num_threads_);
    latest_imbalance_ = (mean_load > 1e-4) ? ((max_load - mean_load) / mean_load) : 0.0;
}

void CongestionAwareScheduler::partitionStaticUniform() {
    partitions_.clear();
    partitions_.resize(num_threads_);
    for (int p = 0; p < num_threads_; ++p) {
        partitions_[p].thread_id = p;
        partitions_[p].total_workload = 0.0;
    }

    if (regions_.empty()) return;

    // Uniformly assign regions in index order: thread p gets regions [p * M/P ... (p+1) * M/P - 1]
    int regions_per_thread = (static_cast<int>(regions_.size()) + num_threads_ - 1) / num_threads_;

    for (std::size_t r = 0; r < regions_.size(); ++r) {
        int p = std::min(num_threads_ - 1, static_cast<int>(r / regions_per_thread));
        partitions_[p].region_ids.push_back(static_cast<int>(r));
        partitions_[p].total_workload += regions_[r].estimated_workload;
        partitions_[p].vehicle_indices.insert(
            partitions_[p].vehicle_indices.end(),
            regions_[r].vehicle_indices.begin(),
            regions_[r].vehicle_indices.end()
        );
    }

    double max_load = 0.0;
    double sum_load = 0.0;
    for (const auto& part : partitions_) {
        max_load = std::max(max_load, part.total_workload);
        sum_load += part.total_workload;
    }
    double mean_load = sum_load / std::max(1, num_threads_);
    latest_imbalance_ = (mean_load > 1e-4) ? ((max_load - mean_load) / mean_load) : 0.0;
}

} // namespace traffic
