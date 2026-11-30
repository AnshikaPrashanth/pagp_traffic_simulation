#include "optimization/scenario_manager.hpp"
#include <random>
#include <iostream>
#include <utility>

namespace traffic {

ScenarioManager::ScenarioManager() {
    network_ = std::make_shared<RoadNetwork>();
    network_->generateUrbanCorridor(6, 6, 180.0);
    initializeNetwork(network_);
}

void ScenarioManager::initializeNetwork(std::shared_ptr<RoadNetwork> network) {
    network_ = network;
    signal_manager_.clear();

    // Register all signalized nodes
    for (const auto& [id, node] : network_->getAllNodes()) {
        if (node.is_signalized) {
            signal_manager_.addSignal(id, node.local_pos);
        }
    }
}

void ScenarioManager::setScenario(ScenarioType type) {
    current_scenario_ = type;
    dispatched_emergencies_.clear();

    // Reset edge blockages
    for (auto& [id, edge] : network_->getAllEdges()) {
        auto* mutable_edge = network_->getEdgeMutable(id);
        if (mutable_edge) mutable_edge->is_blocked = false;
    }

    if (type == ScenarioType::ACCIDENT_ROAD_CLOSURE) {
        // Block central artery (Edge 1 and 2)
        blockRoadSegment(1, true);
        blockRoadSegment(2, true);
    } else if (type == ScenarioType::ADAPTIVE_SIGNAL_STUDY) {
        signal_manager_.setMode(SignalControlMode::ACTUATED_ADAPTIVE);
    }
}

std::string ScenarioManager::getScenarioName(ScenarioType type) const {
    switch (type) {
        case ScenarioType::PEAK_HOUR_INRUSH: return "Peak-Hour Rush (High Density)";
        case ScenarioType::ACCIDENT_ROAD_CLOSURE: return "Accident & Arterial Road Closure";
        case ScenarioType::EMERGENCY_PREEMPTION: return "Emergency Vehicle Signal Preemption";
        case ScenarioType::ADAPTIVE_SIGNAL_STUDY: return "Adaptive vs Fixed-Time Traffic Signals";
        case ScenarioType::INFRASTRUCTURE_MODIFICATION: return "Infrastructure & Lane Expansion";
        case ScenarioType::BASELINE_NORMAL:
        default: return "Normal Baseline Weekday";
    }
}

void ScenarioManager::blockRoadSegment(int64_t edge_id, bool blocked) {
    auto* edge = network_->getEdgeMutable(edge_id);
    if (edge) {
        edge->is_blocked = blocked;
    }
}

void ScenarioManager::spawnEmergencyVehicle(const Vec2d& start, const Vec2d& destination) {
    const int64_t start_node = network_->findNearestNode(start);
    const int64_t destination_node = network_->findNearestNode(destination);
    if (start_node == 0 || destination_node == 0 || start_node == destination_node) return;

    const auto edge_path = network_->findPathAStar(start_node, destination_node, true);
    if (edge_path.empty()) return;

    std::vector<Vec2d> waypoints;
    std::vector<int> waypoint_road_ids;
    std::vector<double> waypoint_speed_limits;
    for (std::size_t i = 0; i < edge_path.size(); ++i) {
        const auto* edge = network_->getEdge(edge_path[i]);
        if (!edge) continue;
        const std::size_t first = waypoints.empty() ? 0 : 1;
        for (std::size_t j = first; j < edge->polyline.size(); ++j) {
            waypoints.push_back(edge->polyline[j]);
            waypoint_road_ids.push_back(static_cast<int>(edge->id));
            waypoint_speed_limits.push_back(edge->speed_limit);
        }
    }
    if (waypoints.empty()) return;

    VehicleSnapshot vehicle;
    vehicle.id = -1 - static_cast<int>(dispatched_emergencies_.size());
    vehicle.profile = VehicleProfile::makeEmergency();
    vehicle.position = waypoints.front();
    vehicle.target_position = destination;
    vehicle.speed = 0.0;
    vehicle.waypoints = waypoints;
    vehicle.waypoint_road_ids = waypoint_road_ids;
    vehicle.waypoint_speed_limits = waypoint_speed_limits;
    vehicle.waypoint_index = 0;
    vehicle.road_id = waypoint_road_ids.front();
    vehicle.road_speed_limit = waypoint_speed_limits.front();
    dispatched_emergencies_.push_back(std::move(vehicle));
}

std::vector<VehicleSnapshot> ScenarioManager::generateScenarioVehicles(int count) const {
    std::vector<VehicleSnapshot> list;
    list.reserve(count);

    const auto& nodes = network_->getAllNodes();
    if (nodes.size() < 2) return list;

    std::vector<int64_t> node_ids;
    for (const auto& [id, n] : nodes) node_ids.push_back(id);

    std::mt19937 rng(1337);
    std::uniform_int_distribution<std::size_t> dist_node(0, node_ids.size() - 1);

    const std::size_t attempt_limit = static_cast<std::size_t>(std::max(1, count)) * 30;
    for (std::size_t attempt = 0; list.size() < static_cast<std::size_t>(count) && attempt < attempt_limit; ++attempt) {
        int64_t start_node = node_ids[dist_node(rng)];
        int64_t dest_node = node_ids[dist_node(rng)];
        while (dest_node == start_node) {
            dest_node = node_ids[dist_node(rng)];
        }

        auto path_edges = network_->findPathAStar(start_node, dest_node, true);
        if (path_edges.empty()) continue;

        std::vector<Vec2d> waypoints;
        std::vector<int> waypoint_road_ids;
        std::vector<double> waypoint_speed_limits;
        for (std::size_t edge_index = 0; edge_index < path_edges.size(); ++edge_index) {
            const auto* edge = network_->getEdge(path_edges[edge_index]);
            if (!edge) continue;
            const std::size_t first = waypoints.empty() ? 0 : 1;
            for (std::size_t point_index = first; point_index < edge->polyline.size(); ++point_index) {
                waypoints.push_back(edge->polyline[point_index]);
                waypoint_road_ids.push_back(static_cast<int>(edge->id));
                waypoint_speed_limits.push_back(edge->speed_limit);
            }
        }
        if (waypoints.empty()) continue;

        VehicleSnapshot v;
        const int vehicle_index = static_cast<int>(list.size());
        v.id = vehicle_index;
        const int t = vehicle_index % 10;
        if (current_scenario_ == ScenarioType::EMERGENCY_PREEMPTION && vehicle_index == 0) {
            v.profile = VehicleProfile::makeEmergency();
        } else if (t <= 1) v.profile = VehicleProfile::makeBus();
        else if (t <= 2) v.profile = VehicleProfile::makeTruck();
        else v.profile = VehicleProfile::makeCar();

        v.position = waypoints[0];
        v.speed = v.profile.idm.desired_speed * 0.7;
        v.waypoints = waypoints;
        v.waypoint_road_ids = waypoint_road_ids;
        v.waypoint_speed_limits = waypoint_speed_limits;
        v.waypoint_index = 0;
        v.road_id = waypoint_road_ids.front();
        v.road_speed_limit = waypoint_speed_limits.front();

        list.push_back(v);
    }
    for (const auto& dispatched : dispatched_emergencies_) {
        VehicleSnapshot vehicle = dispatched;
        vehicle.id = static_cast<int>(list.size());
        list.push_back(std::move(vehicle));
    }
    return list;
}

std::pair<ScenarioReport, ScenarioReport> ScenarioManager::runComparativeStudy(
    ScenarioType scenario, int vehicle_count, int simulation_steps, double dt) {

    // 1. Run Baseline Condition
    setScenario(scenario);
    signal_manager_.setMode(SignalControlMode::FIXED_TIME);

    ParallelSimulationEngine engine_base(4);
    auto base_vehicles = generateScenarioVehicles(vehicle_count);
    engine_base.initializeVehicles(base_vehicles);

    for (int s = 0; s < simulation_steps; ++s) {
        signal_manager_.step(dt);
        engine_base.step(dt);
    }

    ScenarioReport rep_base;
    rep_base.scenario_name = getScenarioName(scenario) + " (Baseline / Fixed-Time)";
    rep_base.simulated_duration_s = simulation_steps * dt;
    rep_base.total_vehicles = base_vehicles.size();

    double total_speed = 0.0, total_wait = 0.0, total_travel = 0.0;
    std::size_t completed = 0;
    for (const auto& v : engine_base.getCurrentBuffer()) {
        total_speed += v.speed;
        total_wait += v.wait_time;
        total_travel += v.total_travel_time;
        if (v.is_arrived) completed++;
    }
    std::size_t active = rep_base.total_vehicles;
    rep_base.completed_trips = completed;
    rep_base.average_speed_mps = active > 0 ? (total_speed / active) : 0.0;
    rep_base.average_waiting_time_s = active > 0 ? (total_wait / active) : 0.0;
    rep_base.average_travel_time_s = active > 0 ? (total_travel / active) : 0.0;
    rep_base.max_queue_length = signal_manager_.getTotalQueuedVehicles();

    // 2. Run Optimized Condition
    signal_manager_.setMode(SignalControlMode::ACTUATED_ADAPTIVE);

    ParallelSimulationEngine engine_opt(4);
    auto opt_vehicles = generateScenarioVehicles(vehicle_count);
    engine_opt.initializeVehicles(opt_vehicles);

    for (int s = 0; s < simulation_steps; ++s) {
        signal_manager_.step(dt);
        engine_opt.step(dt);
    }

    ScenarioReport rep_opt;
    rep_opt.scenario_name = getScenarioName(scenario) + " (Optimized / Adaptive)";
    rep_opt.simulated_duration_s = simulation_steps * dt;
    rep_opt.total_vehicles = opt_vehicles.size();

    total_speed = 0.0; total_wait = 0.0; total_travel = 0.0; completed = 0;
    for (const auto& v : engine_opt.getCurrentBuffer()) {
        total_speed += v.speed;
        total_wait += v.wait_time;
        total_travel += v.total_travel_time;
        if (v.is_arrived) completed++;
    }
    rep_opt.completed_trips = completed;
    rep_opt.average_speed_mps = active > 0 ? (total_speed / active) : 0.0;
    rep_opt.average_waiting_time_s = active > 0 ? (total_wait / active) : 0.0;
    rep_opt.average_travel_time_s = active > 0 ? (total_travel / active) : 0.0;
    rep_opt.max_queue_length = signal_manager_.getTotalQueuedVehicles();

    // Calculate percentage improvements
    if (rep_base.average_waiting_time_s > 0.0) {
        rep_opt.waiting_time_reduction_pct = ((rep_base.average_waiting_time_s - rep_opt.average_waiting_time_s) / rep_base.average_waiting_time_s) * 100.0;
    }
    if (rep_base.completed_trips > 0) {
        rep_opt.throughput_gain_pct = ((static_cast<double>(rep_opt.completed_trips) - rep_base.completed_trips) / rep_base.completed_trips) * 100.0;
    }

    return {rep_base, rep_opt};
}

} // namespace traffic
