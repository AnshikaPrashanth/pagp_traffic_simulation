#include "network/road_network.hpp"
#include <queue>
#include <algorithm>
#include <sstream>
#include <cmath>
#include <map>

namespace traffic {

// ---------------- GeoProjection ----------------

GeoProjection::GeoProjection(double ref_lat, double ref_lon) {
    setReference(ref_lat, ref_lon);
}

void GeoProjection::setReference(double ref_lat, double ref_lon) {
    ref_lat_ = ref_lat;
    ref_lon_ = ref_lon;
    cos_ref_lat_ = std::cos(ref_lat * DEG_TO_RAD);
}

Vec2d GeoProjection::toLocalMeters(double lat, double lon) const {
    double d_lat = (lat - ref_lat_) * DEG_TO_RAD;
    double d_lon = (lon - ref_lon_) * DEG_TO_RAD;

    double y = d_lat * EARTH_RADIUS;
    double x = d_lon * EARTH_RADIUS * cos_ref_lat_;
    return {x, y};
}

GeoCoord GeoProjection::toGeoCoord(double x, double y) const {
    double d_lat = y / EARTH_RADIUS;
    double d_lon = x / (EARTH_RADIUS * cos_ref_lat_);

    double lat = ref_lat_ + (d_lat * RAD_TO_DEG);
    double lon = ref_lon_ + (d_lon * RAD_TO_DEG);
    return {lat, lon};
}

// ---------------- RoadNetwork ----------------

RoadNetwork::RoadNetwork() {
    clear();
}

void RoadNetwork::clear() {
    nodes_.clear();
    edges_.clear();
    min_bounds_ = {0.0, 0.0};
    max_bounds_ = {0.0, 0.0};
}

void RoadNetwork::addNode(int64_t id, double lat, double lon, bool is_signalized) {
    if (nodes_.empty()) {
        projection_.setReference(lat, lon);
    }
    Vec2d local = projection_.toLocalMeters(lat, lon);

    RoadNode node;
    node.id = id;
    node.geo = {lat, lon};
    node.local_pos = local;
    node.is_signalized = is_signalized;
    nodes_[id] = node;

    // Update bounds
    if (nodes_.size() == 1) {
        min_bounds_ = local;
        max_bounds_ = local;
    } else {
        min_bounds_.x = std::min(min_bounds_.x, local.x);
        min_bounds_.y = std::min(min_bounds_.y, local.y);
        max_bounds_.x = std::max(max_bounds_.x, local.x);
        max_bounds_.y = std::max(max_bounds_.y, local.y);
    }
}

void RoadNetwork::addNodeWithLocal(int64_t id, double x, double y, bool is_signalized) {
    GeoCoord geo = projection_.toGeoCoord(x, y);

    RoadNode node;
    node.id = id;
    node.geo = geo;
    node.local_pos = {x, y};
    node.is_signalized = is_signalized;
    nodes_[id] = node;

    if (nodes_.size() == 1) {
        min_bounds_ = {x, y};
        max_bounds_ = {x, y};
    } else {
        min_bounds_.x = std::min(min_bounds_.x, x);
        min_bounds_.y = std::min(min_bounds_.y, y);
        max_bounds_.x = std::max(max_bounds_.x, x);
        max_bounds_.y = std::max(max_bounds_.y, y);
    }
}

void RoadNetwork::addEdge(int64_t id, int64_t from_node, int64_t to_node,
                          const std::string& name, double speed_limit, int lanes,
                          bool is_oneway, const std::vector<Vec2d>& polyline) {
    if (nodes_.find(from_node) == nodes_.end() || nodes_.find(to_node) == nodes_.end()) {
        return; // Nodes must exist
    }

    RoadEdge edge;
    edge.id = id;
    edge.from_node = from_node;
    edge.to_node = to_node;
    edge.name = name;
    edge.speed_limit = std::max(3.0, speed_limit);
    edge.lanes = std::max(1, lanes);
    edge.is_oneway = is_oneway;

    const auto& p_from = nodes_[from_node].local_pos;
    const auto& p_to = nodes_[to_node].local_pos;

    if (polyline.empty()) {
        edge.polyline = {p_from, p_to};
        edge.length = p_from.distanceTo(p_to);
    } else {
        edge.polyline = polyline;
        double total_len = 0.0;
        for (std::size_t i = 1; i < polyline.size(); ++i) {
            total_len += polyline[i - 1].distanceTo(polyline[i]);
        }
        edge.length = total_len;
    }

    edges_[id] = edge;
    nodes_[from_node].outgoing_edges.push_back(id);
    nodes_[to_node].incoming_edges.push_back(id);

    max_speed_limit_ = std::max(max_speed_limit_, edge.speed_limit);

    // If two-way, create reverse edge with negative ID
    if (!is_oneway) {
        int64_t rev_id = -id;
        RoadEdge rev_edge = edge;
        rev_edge.id = rev_id;
        rev_edge.from_node = to_node;
        rev_edge.to_node = from_node;
        rev_edge.polyline.assign(edge.polyline.rbegin(), edge.polyline.rend());

        edges_[rev_id] = rev_edge;
        nodes_[to_node].outgoing_edges.push_back(rev_id);
        nodes_[from_node].incoming_edges.push_back(rev_id);
    }
}

const RoadNode* RoadNetwork::getNode(int64_t id) const {
    auto it = nodes_.find(id);
    return (it != nodes_.end()) ? &it->second : nullptr;
}

const RoadEdge* RoadNetwork::getEdge(int64_t id) const {
    auto it = edges_.find(id);
    return (it != edges_.end()) ? &it->second : nullptr;
}

RoadEdge* RoadNetwork::getEdgeMutable(int64_t id) {
    auto it = edges_.find(id);
    return (it != edges_.end()) ? &it->second : nullptr;
}

int64_t RoadNetwork::findNearestNode(const Vec2d& pos, double max_dist) const {
    int64_t best_id = -1;
    double best_dist2 = max_dist * max_dist;

    for (const auto& [id, node] : nodes_) {
        double d2 = pos.distanceSquaredTo(node.local_pos);
        if (d2 < best_dist2) {
            best_dist2 = d2;
            best_id = id;
        }
    }
    return best_id;
}

void RoadNetwork::getBounds(Vec2d& min_out, Vec2d& max_out) const {
    min_out = min_bounds_;
    max_out = max_bounds_;
}

std::vector<int64_t> RoadNetwork::findPathAStar(int64_t start_node, int64_t goal_node, bool use_live_congestion) const {
    std::vector<int64_t> path_edges;
    if (start_node == goal_node) return path_edges;

    const auto* start_ptr = getNode(start_node);
    const auto* goal_ptr = getNode(goal_node);
    if (!start_ptr || !goal_ptr) return path_edges;

    const Vec2d goal_pos = goal_ptr->local_pos;

    struct PriorityItem {
        int64_t node_id;
        double f_score;
        bool operator>(const PriorityItem& o) const { return f_score > o.f_score; }
    };

    std::priority_queue<PriorityItem, std::vector<PriorityItem>, std::greater<PriorityItem>> open_set;
    std::unordered_map<int64_t, double> g_scores;
    std::unordered_map<int64_t, std::pair<int64_t, int64_t>> came_from; // node_id -> {prev_node_id, via_edge_id}

    auto heuristic = [&](int64_t nid) -> double {
        const auto* n = getNode(nid);
        if (!n) return 0.0;
        return n->local_pos.distanceTo(goal_pos) / max_speed_limit_;
    };

    g_scores[start_node] = 0.0;
    open_set.push({start_node, heuristic(start_node)});

    bool found = false;

    while (!open_set.empty()) {
        auto current = open_set.top();
        open_set.pop();

        int64_t curr_id = current.node_id;
        if (curr_id == goal_node) {
            found = true;
            break;
        }

        const auto* curr_node = getNode(curr_id);
        if (!curr_node) continue;

        double current_g = g_scores[curr_id];

        for (int64_t edge_id : curr_node->outgoing_edges) {
            const auto* edge = getEdge(edge_id);
            if (!edge || edge->is_blocked) continue;

            int64_t neighbor_id = edge->to_node;
            double edge_cost = use_live_congestion ? edge->getLiveCost() : (edge->length / edge->speed_limit);
            double tentative_g = current_g + edge_cost;

            auto g_it = g_scores.find(neighbor_id);
            if (g_it == g_scores.end() || tentative_g < g_it->second) {
                g_scores[neighbor_id] = tentative_g;
                came_from[neighbor_id] = {curr_id, edge_id};
                double f = tentative_g + heuristic(neighbor_id);
                open_set.push({neighbor_id, f});
            }
        }
    }

    if (found) {
        int64_t curr = goal_node;
        while (curr != start_node) {
            auto it = came_from.find(curr);
            if (it == came_from.end()) break;
            path_edges.push_back(it->second.second);
            curr = it->second.first;
        }
        std::reverse(path_edges.begin(), path_edges.end());
    }

    return path_edges;
}

std::vector<Vec2d> RoadNetwork::getRouteWaypoints(const std::vector<int64_t>& edge_path) const {
    std::vector<Vec2d> waypoints;
    for (int64_t edge_id : edge_path) {
        const auto* edge = getEdge(edge_id);
        if (!edge) continue;
        for (std::size_t i = (waypoints.empty() ? 0 : 1); i < edge->polyline.size(); ++i) {
            waypoints.push_back(edge->polyline[i]);
        }
    }
    return waypoints;
}

bool RoadNetwork::loadFromGeoJSON(const std::string& json_content) {
    struct Road { std::string name; int lanes = 2; double speed = 13.89; bool oneway = false; bool reverse = false; std::vector<GeoCoord> points; };
    std::vector<Road> roads;
    auto property = [](const std::string& feature, const std::string& key) {
        const auto key_at = feature.find("\"" + key + "\"");
        if (key_at == std::string::npos) return std::string{};
        const auto colon = feature.find(':', key_at);
        if (colon == std::string::npos) return std::string{};
        const auto start = feature.find_first_not_of(" \t\r\n", colon + 1);
        if (start == std::string::npos) return std::string{};
        if (feature[start] == '"') {
            const auto end = feature.find('"', start + 1);
            return end == std::string::npos ? std::string{} : feature.substr(start + 1, end - start - 1);
        }
        const auto end = feature.find_first_of(",}\r\n", start);
        return feature.substr(start, end == std::string::npos ? end : end - start);
    };

    std::size_t pos = 0;
    while ((pos = json_content.find("\"coordinates\"", pos)) != std::string::npos) {
        const std::size_t open = json_content.find('[', pos);
        if (open == std::string::npos) break;
        int depth = 0;
        std::size_t close = std::string::npos;
        for (std::size_t i = open; i < json_content.size(); ++i) {
            if (json_content[i] == '[') ++depth;
            else if (json_content[i] == ']' && --depth == 0) { close = i; break; }
        }
        if (close == std::string::npos) break;
        const auto properties_start = json_content.rfind("\"properties\"", pos);
        const auto geometry_type_start = json_content.rfind("\"type\"", pos);
        const std::string properties = properties_start == std::string::npos ? std::string{} : json_content.substr(properties_start, pos - properties_start);
        const std::string geometry_type = geometry_type_start == std::string::npos ? std::string{} : json_content.substr(geometry_type_start, pos - geometry_type_start);
        if (geometry_type.find("LineString") != std::string::npos) {
            Road road;
            road.name = property(properties, "name");
            if (road.name.empty()) road.name = "Unnamed road";
            try { road.lanes = std::max(1, std::stoi(property(properties, "lanes"))); } catch (...) {}
            const auto speed_limit = property(properties, "speed_limit");
            const auto maxspeed = property(properties, "maxspeed");
            try {
                if (!speed_limit.empty()) road.speed = std::max(3.0, std::stod(speed_limit));
                else if (!maxspeed.empty()) {
                    road.speed = std::stod(maxspeed) * (maxspeed.find("mph") != std::string::npos ? 0.44704 : 1.0 / 3.6);
                    road.speed = std::max(3.0, road.speed);
                }
            } catch (...) {}
            const auto oneway = property(properties, "oneway");
            road.oneway = oneway == "true" || oneway == "yes" || oneway == "1" || oneway == "-1";
            road.reverse = oneway == "-1";
            std::size_t pair_at = open + 1;
            while ((pair_at = json_content.find('[', pair_at)) != std::string::npos && pair_at < close) {
                const auto pair_end = json_content.find(']', pair_at);
                if (pair_end == std::string::npos || pair_end > close) break;
                std::stringstream pair(json_content.substr(pair_at + 1, pair_end - pair_at - 1));
                double lon = 0.0, lat = 0.0;
                char comma = 0;
                if (pair >> lon >> comma >> lat) road.points.push_back({lat, lon});
                pair_at = pair_end + 1;
            }
            if (road.points.size() >= 2) roads.push_back(std::move(road));
        }
        pos = close + 1;
    }
    if (roads.empty()) return false;

    clear();
    projection_.setReference(roads.front().points.front().lat, roads.front().points.front().lon);
    std::vector<std::vector<Vec2d>> local_roads;
    for (const auto& road : roads) {
        auto& points = local_roads.emplace_back();
        for (const auto& geo : road.points) points.push_back(projection_.toLocalMeters(geo.lat, geo.lon));
        if (road.reverse) std::reverse(points.begin(), points.end());
    }
    std::vector<std::vector<std::vector<double>>> cuts(local_roads.size());
    for (std::size_t r = 0; r < local_roads.size(); ++r)
        cuts[r].resize(local_roads[r].size() - 1, std::vector<double>{0.0, 1.0});
    const auto cross = [](const Vec2d& a, const Vec2d& b) { return a.x * b.y - a.y * b.x; };
    for (std::size_t r1 = 0; r1 < local_roads.size(); ++r1) {
        for (std::size_t s1 = 0; s1 + 1 < local_roads[r1].size(); ++s1) {
            const Vec2d p = local_roads[r1][s1];
            const Vec2d direction1 = local_roads[r1][s1 + 1] - p;
            for (std::size_t r2 = r1; r2 < local_roads.size(); ++r2) {
                const std::size_t first_segment = r1 == r2 ? s1 + 1 : 0;
                for (std::size_t s2 = first_segment; s2 + 1 < local_roads[r2].size(); ++s2) {
                    const Vec2d q = local_roads[r2][s2];
                    const Vec2d direction2 = local_roads[r2][s2 + 1] - q;
                    const double denominator = cross(direction1, direction2);
                    if (std::abs(denominator) < 1e-8) continue;
                    const Vec2d offset = q - p;
                    const double t = cross(offset, direction2) / denominator;
                    const double u = cross(offset, direction1) / denominator;
                    if (t >= 0.0 && t <= 1.0 && u >= 0.0 && u <= 1.0) {
                        cuts[r1][s1].push_back(t);
                        cuts[r2][s2].push_back(u);
                    }
                }
            }
        }
    }

    using NodeKey = std::pair<long long, long long>;
    struct NetworkSegment { Vec2d from; Vec2d to; const Road* road; int64_t from_id; int64_t to_id; };
    std::map<NodeKey, int64_t> node_ids;
    std::map<NodeKey, Vec2d> node_positions;
    std::vector<NetworkSegment> segments;
    int64_t next_node = 1;
    auto nodeFor = [&](const Vec2d& point) {
        const NodeKey key{std::llround(point.x), std::llround(point.y)};
        auto found = node_ids.find(key);
        if (found != node_ids.end()) return found->second;
        const int64_t id = next_node++;
        node_ids[key] = id;
        node_positions[key] = point;
        return id;
    };
    for (std::size_t r = 0; r < local_roads.size(); ++r) {
        for (std::size_t s = 0; s + 1 < local_roads[r].size(); ++s) {
            auto& split_points = cuts[r][s];
            std::sort(split_points.begin(), split_points.end());
            split_points.erase(std::unique(split_points.begin(), split_points.end(),
                [](double a, double b) { return std::abs(a - b) < 1e-8; }), split_points.end());
            const Vec2d delta = local_roads[r][s + 1] - local_roads[r][s];
            for (std::size_t i = 0; i + 1 < split_points.size(); ++i) {
                const Vec2d a = local_roads[r][s] + delta * split_points[i];
                const Vec2d b = local_roads[r][s] + delta * split_points[i + 1];
                if (a.distanceTo(b) < 1.0) continue;
                segments.push_back({a, b, &roads[r], nodeFor(a), nodeFor(b)});
            }
        }
    }
    std::map<int64_t, int> degree;
    for (const auto& segment : segments) { ++degree[segment.from_id]; ++degree[segment.to_id]; }
    for (const auto& [key, id] : node_ids) {
        const Vec2d position = node_positions[key];
        addNodeWithLocal(id, position.x, position.y, degree[id] >= 3);
    }
    int64_t edge_id = 1;
    for (const auto& segment : segments)
        addEdge(edge_id++, segment.from_id, segment.to_id, segment.road->name,
                segment.road->speed, segment.road->lanes, segment.road->oneway, {segment.from, segment.to});
    return !nodes_.empty() && !edges_.empty();
}

void RoadNetwork::generateUrbanCorridor(int grid_x, int grid_y, double block_size) {
    clear();
    // Reference center around real-world city coordinate (e.g. 40.7580 N, -73.9855 W - Times Square)
    projection_.setReference(40.7580, -73.9855);

    int64_t node_id = 1;
    std::unordered_map<std::string, int64_t> grid_node_map;

    // Create intersections
    for (int y = 0; y < grid_y; ++y) {
        for (int x = 0; x < grid_x; ++x) {
            double px = x * block_size;
            double py = y * block_size;
            bool is_signalized = ((x + y) % 2 == 0); // Alternate signalized junctions
            addNodeWithLocal(node_id, px, py, is_signalized);
            grid_node_map[std::to_string(x) + "_" + std::to_string(y)] = node_id;
            node_id++;
        }
    }

    int64_t edge_id = 1;

    // Horizontal roads (Avenues - 4 lanes, 60 km/h)
    for (int y = 0; y < grid_y; ++y) {
        for (int x = 0; x < grid_x - 1; ++x) {
            int64_t n_from = grid_node_map[std::to_string(x) + "_" + std::to_string(y)];
            int64_t n_to = grid_node_map[std::to_string(x + 1) + "_" + std::to_string(y)];
            std::string name = "Avenue " + std::to_string(y + 1);
            addEdge(edge_id++, n_from, n_to, name, 16.67, 2, false); // 2 lanes each way
        }
    }

    // Vertical roads (Cross Streets - 2 lanes, 45 km/h, one-way alternating)
    for (int x = 0; x < grid_x; ++x) {
        bool northbound = (x % 2 == 0);
        for (int y = 0; y < grid_y - 1; ++y) {
            int64_t n1 = grid_node_map[std::to_string(x) + "_" + std::to_string(y)];
            int64_t n2 = grid_node_map[std::to_string(x) + "_" + std::to_string(y + 1)];
            std::string name = "Street " + std::to_string(x + 1);
            if (northbound) {
                addEdge(edge_id++, n1, n2, name, 12.5, 2, true); // One-way North
            } else {
                addEdge(edge_id++, n2, n1, name, 12.5, 2, true); // One-way South
            }
        }
    }
}

} // namespace traffic
