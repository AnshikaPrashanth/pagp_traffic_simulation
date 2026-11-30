#include "spatial/spatial_hash.hpp"
#include <limits>

namespace traffic {

SpatialHashGrid::SpatialHashGrid(double cell_size)
    : cell_size_(cell_size > 1.0 ? cell_size : 20.0),
      inv_cell_size_(1.0 / cell_size_),
      total_entities_(0) {}

void SpatialHashGrid::setCellSize(double cell_size) {
    if (cell_size > 1.0) {
        cell_size_ = cell_size;
        inv_cell_size_ = 1.0 / cell_size_;
    }
}

void SpatialHashGrid::clear() {
    buckets_.clear();
    total_entities_ = 0;
}

void SpatialHashGrid::reserve(std::size_t entity_count) {
    buckets_.reserve(entity_count / 4 + 16);
}

void SpatialHashGrid::insert(const SpatialEntity& entity) {
    auto [cx, cy] = toCell(entity.position);
    int64_t key = cellKey(cx, cy);
    buckets_[key].push_back(entity);
    total_entities_++;
}

void SpatialHashGrid::build(const std::vector<SpatialEntity>& entities) {
    clear();
    reserve(entities.size());
    for (const auto& e : entities) {
        insert(e);
    }
}

std::vector<SpatialEntity> SpatialHashGrid::queryRadius(const Vec2d& center, double radius) const {
    std::vector<SpatialEntity> results;
    if (radius <= 0.0) return results;

    double r2 = radius * radius;
    int min_cx = static_cast<int>(std::floor((center.x - radius) * inv_cell_size_));
    int max_cx = static_cast<int>(std::floor((center.x + radius) * inv_cell_size_));
    int min_cy = static_cast<int>(std::floor((center.y - radius) * inv_cell_size_));
    int max_cy = static_cast<int>(std::floor((center.y + radius) * inv_cell_size_));

    for (int cy = min_cy; cy <= max_cy; ++cy) {
        for (int cx = min_cx; cx <= max_cx; ++cx) {
            int64_t key = cellKey(cx, cy);
            auto it = buckets_.find(key);
            if (it != buckets_.end()) {
                for (const auto& entity : it->second) {
                    if (center.distanceSquaredTo(entity.position) <= r2) {
                        results.push_back(entity);
                    }
                }
            }
        }
    }
    return results;
}

bool SpatialHashGrid::findLeader(const SpatialEntity& ego, double max_lookahead, SpatialEntity& out_leader) const {
    double best_dist = max_lookahead;
    bool found = false;

    // Search radius is max_lookahead
    auto candidates = queryRadius(ego.position, max_lookahead);

    // Direction vector of ego vehicle
    Vec2d forward{std::cos(ego.heading), std::sin(ego.heading)};

    for (const auto& other : candidates) {
        if (other.id == ego.id) continue;
        if (other.road_id != ego.road_id || other.lane_id != ego.lane_id) continue;

        Vec2d diff = other.position - ego.position;
        double along = diff.x * forward.x + diff.y * forward.y;
        double lateral = std::abs(-diff.x * forward.y + diff.y * forward.x);
        (void)lateral;

        // Leader must be ahead (along > 0)
        if (along > 0.0 && along < best_dist) {
            best_dist = along;
            out_leader = other;
            found = true;
        }
    }
    return found;
}

bool SpatialHashGrid::findFollower(const SpatialEntity& ego, double max_lookbehind, SpatialEntity& out_follower) const {
    double best_dist = max_lookbehind;
    bool found = false;

    auto candidates = queryRadius(ego.position, max_lookbehind);
    Vec2d forward{std::cos(ego.heading), std::sin(ego.heading)};

    for (const auto& other : candidates) {
        if (other.id == ego.id) continue;
        if (other.road_id != ego.road_id || other.lane_id != ego.lane_id) continue;

        Vec2d diff = ego.position - other.position;
        double behind = diff.x * forward.x + diff.y * forward.y;

        if (behind > 0.0 && behind < best_dist) {
            best_dist = behind;
            out_follower = other;
            found = true;
        }
    }
    return found;
}

void SpatialHashGrid::findSurroundingInLane(const SpatialEntity& ego, int target_lane,
                                            double lookahead, double lookbehind,
                                            bool& out_has_leader, SpatialEntity& out_leader,
                                            bool& out_has_follower, SpatialEntity& out_follower) const {
    out_has_leader = false;
    out_has_follower = false;
    double best_ahead = lookahead;
    double best_behind = lookbehind;

    double max_r = std::max(lookahead, lookbehind);
    auto candidates = queryRadius(ego.position, max_r);
    Vec2d forward{std::cos(ego.heading), std::sin(ego.heading)};

    for (const auto& other : candidates) {
        if (other.id == ego.id) continue;
        if (other.road_id != ego.road_id || other.lane_id != target_lane) continue;

        Vec2d diff = other.position - ego.position;
        double along = diff.x * forward.x + diff.y * forward.y;

        if (along > 0.0 && along < best_ahead) {
            best_ahead = along;
            out_leader = other;
            out_has_leader = true;
        } else if (along <= 0.0 && (-along) < best_behind) {
            best_behind = -along;
            out_follower = other;
            out_has_follower = true;
        }
    }
}

std::vector<SpatialEntity> SpatialHashGrid::naiveRadiusSearch(
    const std::vector<SpatialEntity>& all_entities,
    const Vec2d& center, double radius) const {
    std::vector<SpatialEntity> results;
    double r2 = radius * radius;
    for (const auto& e : all_entities) {
        if (center.distanceSquaredTo(e.position) <= r2) {
            results.push_back(e);
        }
    }
    return results;
}

} // namespace traffic
