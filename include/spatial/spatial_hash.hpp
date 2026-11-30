#pragma once

#include <vector>
#include <cmath>
#include <cstdint>
#include <algorithm>
#include <unordered_map>

namespace traffic {

/**
 * @brief Represents a 2D bounding box or point in continuous simulation space (meters)
 */
struct Vec2d {
    double x = 0.0;
    double y = 0.0;

    Vec2d() = default;
    Vec2d(double px, double py) : x(px), y(py) {}

    Vec2d operator+(const Vec2d& o) const { return {x + o.x, y + o.y}; }
    Vec2d operator-(const Vec2d& o) const { return {x - o.x, y - o.y}; }
    Vec2d operator*(double s) const { return {x * s, y * s}; }

    double distanceTo(const Vec2d& o) const {
        double dx = x - o.x;
        double dy = y - o.y;
        return std::sqrt(dx * dx + dy * dy);
    }

    double distanceSquaredTo(const Vec2d& o) const {
        double dx = x - o.x;
        double dy = y - o.y;
        return dx * dx + dy * dy;
    }

    double length() const {
        return std::sqrt(x * x + y * y);
    }
};

/**
 * @brief Lightweight entity handle for spatial queries
 */
struct SpatialEntity {
    int id = -1;
    Vec2d position;
    double heading = 0.0; // Radians (0 = East, PI/2 = North)
    int lane_id = 0;
    int road_id = 0;
    double speed = 0.0;
    double length = 4.5;
    bool is_emergency = false;
};

/**
 * @brief 2D Spatial Hash Grid for O(1) neighbor lookups in large-scale simulation.
 * 
 * Replaces naive O(N^2) all-pairs checks with constant-time cell binning.
 */
class SpatialHashGrid {
public:
    explicit SpatialHashGrid(double cell_size = 20.0);
    ~SpatialHashGrid() = default;

    void setCellSize(double cell_size);
    double getCellSize() const { return cell_size_; }

    /// Clear all buckets
    void clear();

    /// Reserve bucket capacity
    void reserve(std::size_t entity_count);

    /// Insert an entity into the grid
    void insert(const SpatialEntity& entity);

    /// Bulk build from a contiguous vector of entities
    void build(const std::vector<SpatialEntity>& entities);

    /// Query all entities within a Euclidean radius (meters)
    std::vector<SpatialEntity> queryRadius(const Vec2d& center, double radius) const;

    /// Find the immediate vehicle ahead in the same road and lane
    bool findLeader(const SpatialEntity& ego, double max_lookahead, SpatialEntity& out_leader) const;

    /// Find the immediate vehicle behind in the same road and lane
    bool findFollower(const SpatialEntity& ego, double max_lookbehind, SpatialEntity& out_follower) const;

    /// Find leader and follower in an adjacent lane (used for MOBIL lane changing)
    void findSurroundingInLane(const SpatialEntity& ego, int target_lane, double lookahead, double lookbehind,
                               bool& out_has_leader, SpatialEntity& out_leader,
                               bool& out_has_follower, SpatialEntity& out_follower) const;

    /// Performance statistics
    std::size_t getBucketCount() const { return buckets_.size(); }
    std::size_t getEntityCount() const { return total_entities_; }

    /// Compare with naive O(N) linear search for benchmark verification
    std::vector<SpatialEntity> naiveRadiusSearch(const std::vector<SpatialEntity>& all_entities,
                                                 const Vec2d& center, double radius) const;

private:
    double cell_size_;
    double inv_cell_size_;
    std::size_t total_entities_ = 0;

    // Hash key from 2D cell coordinates
    static int64_t cellKey(int cx, int cy) {
        return (static_cast<int64_t>(cx) << 32) ^ (static_cast<int64_t>(cy) & 0xFFFFFFFFLL);
    }

    std::pair<int, int> toCell(const Vec2d& p) const {
        return {static_cast<int>(std::floor(p.x * inv_cell_size_)),
                static_cast<int>(std::floor(p.y * inv_cell_size_))};
    }

    std::unordered_map<int64_t, std::vector<SpatialEntity>> buckets_;
};

} // namespace traffic
