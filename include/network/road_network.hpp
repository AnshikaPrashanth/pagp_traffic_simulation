#pragma once

#include "spatial/spatial_hash.hpp"
#include <string>
#include <vector>
#include <unordered_map>
#include <memory>
#include <cmath>
#include <limits>
#include <functional>

namespace traffic {

/**
 * @brief Geographic coordinates (WGS84)
 */
struct GeoCoord {
    double lat = 0.0; // Latitude in degrees
    double lon = 0.0; // Longitude in degrees

    GeoCoord() = default;
    GeoCoord(double latitude, double longitude) : lat(latitude), lon(longitude) {}
};

/**
 * @brief Converts between WGS84 GPS coordinates and local Cartesian metric coordinates
 */
class GeoProjection {
public:
    explicit GeoProjection(double ref_lat = 0.0, double ref_lon = 0.0);

    void setReference(double ref_lat, double ref_lon);
    GeoCoord getReference() const { return {ref_lat_, ref_lon_}; }

    /// Convert Lat/Lon to local Cartesian meters (x = East, y = North)
    Vec2d toLocalMeters(double lat, double lon) const;

    /// Convert local Cartesian meters back to Lat/Lon
    GeoCoord toGeoCoord(double x, double y) const;

private:
    double ref_lat_ = 0.0;
    double ref_lon_ = 0.0;
    double cos_ref_lat_ = 1.0;
    static constexpr double EARTH_RADIUS = 6371000.0; // meters
    static constexpr double DEG_TO_RAD = 3.14159265358979323846 / 180.0;
    static constexpr double RAD_TO_DEG = 180.0 / 3.14159265358979323846;
};

/**
 * @brief Node representing an intersection or junction in the road graph
 */
struct RoadNode {
    int64_t id = 0;
    GeoCoord geo;
    Vec2d local_pos; // Cartesian position in meters
    std::vector<int64_t> outgoing_edges;
    std::vector<int64_t> incoming_edges;
    bool is_signalized = false;
};

/**
 * @brief Directed edge representing a road segment with lanes and speed limits
 */
struct RoadEdge {
    int64_t id = 0;
    int64_t from_node = 0;
    int64_t to_node = 0;
    std::string name;
    double length = 0.0;           // Meters
    double speed_limit = 13.89;    // m/s (~50 km/h)
    int lanes = 1;                 // Number of lanes
    bool is_oneway = true;
    std::vector<Vec2d> polyline;   // Polyline geometry coordinates

    // Live operational metrics
    int current_vehicle_count = 0;
    double average_speed = 13.89;
    bool is_blocked = false;       // Used for accident / road closure scenarios

    /// Live dynamic travel time (seconds) factoring in congestion and closures
    double getLiveCost() const {
        if (is_blocked) {
            return std::numeric_limits<double>::infinity();
        }
        double eff_speed = std::max(1.0, average_speed);
        double base_time = length / eff_speed;
        // Congestion penalty exponential ramp
        double density_ratio = static_cast<double>(current_vehicle_count) / std::max(1.0, (lanes * (length / 7.5)));
        double penalty = 1.0 + 2.5 * std::pow(std::min(2.0, density_ratio), 2.0);
        return base_time * penalty;
    }
};

/**
 * @brief Directed multigraph representing real-world urban road networks
 */
class RoadNetwork {
public:
    RoadNetwork();
    ~RoadNetwork() = default;

    /// Clear network
    void clear();

    /// Geographic projection accessor
    GeoProjection& getProjection() { return projection_; }
    const GeoProjection& getProjection() const { return projection_; }

    /// Add node to network
    void addNode(int64_t id, double lat, double lon, bool is_signalized = false);
    void addNodeWithLocal(int64_t id, double x, double y, bool is_signalized = false);

    /// Add directed edge to network
    void addEdge(int64_t id, int64_t from_node, int64_t to_node,
                 const std::string& name, double speed_limit, int lanes,
                 bool is_oneway, const std::vector<Vec2d>& polyline = {});

    /// Node and edge queries
    const RoadNode* getNode(int64_t id) const;
    const RoadEdge* getEdge(int64_t id) const;
    RoadEdge* getEdgeMutable(int64_t id);

    const std::unordered_map<int64_t, RoadNode>& getAllNodes() const { return nodes_; }
    const std::unordered_map<int64_t, RoadEdge>& getAllEdges() const { return edges_; }

    /// Find nearest node to a Cartesian position (meters)
    int64_t findNearestNode(const Vec2d& pos, double max_dist = 500.0) const;

    /// Calculate bounds
    void getBounds(Vec2d& min_out, Vec2d& max_out) const;

    /// A* routing: shortest path (distance) or fastest path (live congestion)
    std::vector<int64_t> findPathAStar(int64_t start_node, int64_t goal_node, bool use_live_congestion = true) const;

    /// Convert route (list of edge IDs) into ordered waypoints for vehicle navigation
    std::vector<Vec2d> getRouteWaypoints(const std::vector<int64_t>& edge_path) const;

    /// Load road network from standard GeoJSON FeatureCollection
    bool loadFromGeoJSON(const std::string& json_content);

    /// Generate synthetic real-world city grid with curved arterials and multiple lanes
    void generateUrbanCorridor(int grid_x = 6, int grid_y = 6, double block_size = 150.0);

private:
    GeoProjection projection_;
    std::unordered_map<int64_t, RoadNode> nodes_;
    std::unordered_map<int64_t, RoadEdge> edges_;
    Vec2d min_bounds_{0.0, 0.0};
    Vec2d max_bounds_{0.0, 0.0};
    double max_speed_limit_ = 25.0; // m/s
};

} // namespace traffic
