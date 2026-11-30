#include "parallel/engine_service.hpp"

#include "optimization/scenario_manager.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <thread>
#include <unordered_map>

namespace traffic {
namespace {

std::string stringField(const std::string& line, const std::string& key, const std::string& fallback = {}) {
    const auto key_pos = line.find("\"" + key + "\"");
    if (key_pos == std::string::npos) return fallback;
    const auto colon = line.find(':', key_pos);
    const auto first = line.find('"', colon + 1);
    const auto last = first == std::string::npos ? first : line.find('"', first + 1);
    return first == std::string::npos || last == std::string::npos ? fallback : line.substr(first + 1, last - first - 1);
}

double numberField(const std::string& line, const std::string& key, double fallback) {
    const auto key_pos = line.find("\"" + key + "\"");
    if (key_pos == std::string::npos) return fallback;
    const auto colon = line.find(':', key_pos);
    try { return std::stod(line.substr(colon + 1)); } catch (...) { return fallback; }
}

bool boolField(const std::string& line, const std::string& key, bool fallback = false) {
    const auto key_pos = line.find("\"" + key + "\"");
    if (key_pos == std::string::npos) return fallback;
    const auto colon = line.find(':', key_pos);
    const auto value = line.substr(colon + 1);
    if (value.find("true") < value.find_first_of(",}")) return true;
    if (value.find("false") < value.find_first_of(",}")) return false;
    return fallback;
}

std::string escaped(const std::string& input) {
    std::string out;
    out.reserve(input.size() + 4);
    for (char c : input) {
        if (c == '"' || c == '\\') out.push_back('\\');
        if (c == '\n' || c == '\r') out.push_back(' ');
        else out.push_back(c);
    }
    return out;
}

const char* phaseName(SignalPhase phase) {
    switch (phase) {
        case SignalPhase::NORTH_SOUTH_GREEN: return "NS_GREEN";
        case SignalPhase::NORTH_SOUTH_YELLOW: return "NS_YELLOW";
        case SignalPhase::EAST_WEST_GREEN: return "EW_GREEN";
        case SignalPhase::EAST_WEST_YELLOW: return "EW_YELLOW";
        default: return "ALL_RED";
    }
}

ScenarioType scenarioType(const std::string& name) {
    if (name == "PEAK_HOUR") return ScenarioType::PEAK_HOUR_INRUSH;
    if (name == "ACCIDENT") return ScenarioType::ACCIDENT_ROAD_CLOSURE;
    if (name == "EMERGENCY") return ScenarioType::EMERGENCY_PREEMPTION;
    if (name == "ADAPTIVE_SIGNALS") return ScenarioType::ADAPTIVE_SIGNAL_STUDY;
    return ScenarioType::BASELINE_NORMAL;
}

SignalControlMode signalMode(const std::string& name) {
    if (name == "FIXED_TIME") return SignalControlMode::FIXED_TIME;
    if (name == "MAX_PRESSURE") return SignalControlMode::MAX_PRESSURE;
    return SignalControlMode::ACTUATED_ADAPTIVE;
}

SchedulingPolicy schedulePolicy(const std::string& name) {
    if (name == "DYNAMIC") return SchedulingPolicy::DYNAMIC;
    if (name == "GUIDED") return SchedulingPolicy::GUIDED;
    if (name == "CONGESTION_ADAPTIVE") return SchedulingPolicy::ADAPTIVE;
    return SchedulingPolicy::STATIC;
}

const char* policyName(SchedulingPolicy policy) {
    switch (policy) {
        case SchedulingPolicy::DYNAMIC: return "DYNAMIC";
        case SchedulingPolicy::GUIDED: return "GUIDED";
        case SchedulingPolicy::ADAPTIVE: return "CONGESTION_ADAPTIVE";
        default: return "STATIC";
    }
}

const char* signalModeName(SignalControlMode mode) {
    if (mode == SignalControlMode::FIXED_TIME) return "FIXED_TIME";
    if (mode == SignalControlMode::MAX_PRESSURE) return "MAX_PRESSURE";
    return "ACTUATED_ADAPTIVE";
}

} // namespace

int runJsonLinesEngineService(int argc, char** argv) {
    int vehicles = 1200;
    int threads = 0;
    std::string network_path;
    for (int i = 2; i + 1 < argc; ++i) {
        if (std::string(argv[i]) == "--vehicles") vehicles = std::max(1, std::atoi(argv[++i]));
        else if (std::string(argv[i]) == "--threads") threads = std::max(1, std::atoi(argv[++i]));
        else if (std::string(argv[i]) == "--network") network_path = argv[++i];
    }

    ScenarioManager scenarios;
    if (!network_path.empty()) {
        std::ifstream network_file(network_path);
        std::ostringstream network_json;
        network_json << network_file.rdbuf();
        auto network = std::make_shared<RoadNetwork>();
        if (!network_file || !network->loadFromGeoJSON(network_json.str())) {
            std::cerr << "Unable to load road network GeoJSON: " << network_path << std::endl;
            return 2;
        }
        scenarios.initializeNetwork(network);
    }
    scenarios.setScenario(ScenarioType::BASELINE_NORMAL);
    AdaptiveSignalManager& signals = scenarios.getSignalManager();
    ParallelSimulationEngine engine(threads);
    engine.setSignalManager(&signals);
    engine.setSchedulingPolicy(SchedulingPolicy::ADAPTIVE);
    engine.initializeVehicles(scenarios.generateScenarioVehicles(vehicles));
    StepTelemetry telemetry;
    telemetry.thread_count = engine.getThreadCount();
    telemetry.policy = engine.getSchedulingPolicy();
    bool has_step_telemetry = false;

    auto emitFrame = [&]() {
        const auto& network = scenarios.getNetwork();
        const auto& state = engine.getCurrentBuffer();
        std::unordered_map<int, int> road_counts;
        double speed_sum = 0.0, wait_sum = 0.0;
        std::size_t active = 0;
        for (const auto& vehicle : state) {
            if (!vehicle.is_arrived) {
                ++active;
                speed_sum += vehicle.speed;
                wait_sum += vehicle.wait_time;
                ++road_counts[vehicle.road_id];
            }
        }

        std::ostringstream out;
        out << std::setprecision(8)
            << "{\"step\":" << engine.getStepCount()
            << ",\"simulated_time\":" << engine.getSimulatedTime()
            << ",\"is_running\":true"
            << ",\"threads\":" << (has_step_telemetry ? telemetry.thread_count : 0)
            << ",\"configured_threads\":" << engine.getThreadCount()
            << ",\"actual_worker_threads\":" << (has_step_telemetry ? telemetry.thread_count : 0)
            << ",\"policy\":\"" << policyName(engine.getSchedulingPolicy()) << "\""
            << ",\"signal_mode\":\"" << signalModeName(signals.getMode()) << "\""
            << ",\"vehicle_count\":" << state.size()
            << ",\"active_vehicles\":" << active
            << ",\"completed_trips\":" << telemetry.arrived_vehicles
            << ",\"vehicle_updates_per_second\":" << telemetry.throughput_vps
            << ",\"step_time_ms\":" << telemetry.step_time_ms
            << ",\"avg_speed\":" << (active ? speed_sum / active : 0.0)
            << ",\"avg_wait\":" << (active ? wait_sum / active : 0.0)
            << ",\"load_imbalance\":" << telemetry.load_imbalance
            << ",\"work_count_imbalance\":" << telemetry.work_count_imbalance
            << ",\"worker_work_counts\":[";
        for (std::size_t i = 0; i < telemetry.worker_work_counts.size(); ++i) {
            if (i) out << ',';
            out << telemetry.worker_work_counts[i];
        }
        out << "],\"worker_time_ms\":[";
        for (std::size_t i = 0; i < telemetry.worker_time_ms.size(); ++i) {
            if (i) out << ',';
            out << telemetry.worker_time_ms[i];
        }
        out << "],\"vehicles\":[";
        for (std::size_t i = 0; i < state.size(); ++i) {
            if (i) out << ',';
            const auto& vehicle = state[i];
            const auto geo = network.getProjection().toGeoCoord(vehicle.position.x, vehicle.position.y);
            const char* type = vehicle.profile.type == VehicleType::BUS ? "BUS" :
                               vehicle.profile.type == VehicleType::TRUCK ? "TRUCK" :
                               vehicle.profile.is_emergency ? "EMERGENCY" : "CAR";
            out << "{\"id\":" << vehicle.id << ",\"type\":\"" << type
                << "\",\"lat\":" << geo.lat << ",\"lon\":" << geo.lon
                << ",\"x\":" << vehicle.position.x << ",\"y\":" << vehicle.position.y
                << ",\"speed\":" << vehicle.speed << ",\"heading\":" << vehicle.heading
                << ",\"lane_id\":" << vehicle.lane_id << ",\"road_id\":" << vehicle.road_id
                << ",\"is_waiting\":" << (vehicle.is_waiting ? "true" : "false") << '}';
        }
        out << "],\"nodes\":[";
        std::size_t node_index = 0;
        for (const auto& [id, node] : network.getAllNodes()) {
            if (node_index++) out << ',';
            out << "{\"id\":" << id << ",\"x\":" << node.local_pos.x << ",\"y\":" << node.local_pos.y
                << ",\"lat\":" << node.geo.lat << ",\"lon\":" << node.geo.lon
                << ",\"is_signal\":" << (node.is_signalized ? "true" : "false") << '}';
        }
        out << "],\"signals\":[";
        std::size_t signal_index = 0;
        for (const auto& [id, signal] : signals.getAllSignals()) {
            const RoadNode* node = network.getNode(id);
            if (!node) continue;
            const auto geo = node->geo;
            if (signal_index++) out << ',';
            out << "{\"node_id\":" << id << ",\"lat\":" << geo.lat << ",\"lon\":" << geo.lon
                << ",\"phase\":\"" << phaseName(signal.current_phase) << "\",\"time_in_phase\":" << signal.time_in_phase
                << ",\"queue_ns\":" << signal.queue_ns << ",\"queue_ew\":" << signal.queue_ew
                << ",\"webster_green_ns\":" << signal.webster_green_ns
                << ",\"webster_green_ew\":" << signal.webster_green_ew << '}';
        }
        out << "],\"edges\":[";
        std::size_t edge_index = 0;
        for (const auto& [id, edge] : network.getAllEdges()) {
            if (edge_index++) out << ',';
            out << "{\"id\":" << id << ",\"name\":\"" << escaped(edge.name)
                << "\",\"from_node\":" << edge.from_node << ",\"to_node\":" << edge.to_node
                << ",\"lanes\":" << edge.lanes << ",\"speed_limit\":" << edge.speed_limit
                << ",\"is_blocked\":" << (edge.is_blocked ? "true" : "false")
                << ",\"vehicle_count\":" << road_counts[static_cast<int>(id)]
                << ",\"occupancy_pct\":" << std::min(100.0, 100.0 * road_counts[static_cast<int>(id)] /
                    std::max(1.0, edge.lanes * edge.length / 7.5)) << ",\"coords\":[";
            for (std::size_t p = 0; p < edge.polyline.size(); ++p) {
                if (p) out << ',';
                const auto geo = network.getProjection().toGeoCoord(edge.polyline[p].x, edge.polyline[p].y);
                out << '[' << geo.lat << ',' << geo.lon << ']';
            }
            out << "]}";
        }
        out << "]}";
        std::cout << out.str() << std::endl;
    };

    auto compareScenario = [&](const std::string& requested_scenario, int steps) {
        const ScenarioType selected = scenarioType(requested_scenario);
        const int compare_vehicles = static_cast<int>(engine.getCurrentBuffer().size());
        auto run_mode = [&](SignalControlMode mode) {
            ScenarioManager comparison;
            auto copy_network = std::make_shared<RoadNetwork>(scenarios.getNetwork());
            comparison.initializeNetwork(copy_network);
            comparison.setScenario(selected);
            AdaptiveSignalManager& comparison_signals = comparison.getSignalManager();
            comparison_signals.setMode(mode);
            ParallelSimulationEngine comparison_engine(engine.getThreadCount());
            comparison_engine.setSchedulingPolicy(engine.getSchedulingPolicy());
            comparison_engine.setSignalManager(&comparison_signals);
            comparison_engine.initializeVehicles(comparison.generateScenarioVehicles(compare_vehicles));
            StepTelemetry last;
            for (int step_index = 0; step_index < steps; ++step_index) {
                std::vector<SpatialEntity> entities;
                for (const auto& vehicle : comparison_engine.getCurrentBuffer()) {
                    if (vehicle.is_arrived) continue;
                    SpatialEntity entity;
                    entity.id = vehicle.id; entity.position = vehicle.position; entity.heading = vehicle.heading;
                    entity.lane_id = vehicle.lane_id; entity.road_id = vehicle.road_id; entity.speed = vehicle.speed;
                    entity.length = vehicle.profile.length;
                    entity.is_emergency = vehicle.profile.is_emergency && vehicle.profile.siren_active;
                    entities.push_back(entity);
                }
                comparison_signals.updateQueues(entities);
                comparison_signals.step(0.1);
                last = comparison_engine.step(0.1);
            }
            return last;
        };
        const StepTelemetry fixed = run_mode(SignalControlMode::FIXED_TIME);
        const StepTelemetry optimized = run_mode(SignalControlMode::MAX_PRESSURE);
        std::ostringstream result;
        result << std::setprecision(8) << "{\"scenario\":\"" << requested_scenario << "\",\"steps\":" << steps
               << ",\"results\":[{\"name\":\"Fixed-time\",\"vehicles\":" << fixed.active_vehicles + fixed.arrived_vehicles
               << ",\"completed_trips\":" << fixed.arrived_vehicles << ",\"average_speed_mps\":" << fixed.average_speed
               << ",\"average_wait_s\":" << fixed.average_wait_time << "},{\"name\":\"Adaptive / pressure\",\"vehicles\":"
               << optimized.active_vehicles + optimized.arrived_vehicles << ",\"completed_trips\":" << optimized.arrived_vehicles
               << ",\"average_speed_mps\":" << optimized.average_speed << ",\"average_wait_s\":" << optimized.average_wait_time << "}]}";
        std::cout << result.str() << std::endl;
    };

    std::string line;
    while (std::getline(std::cin, line)) {
        const std::string command = stringField(line, "command");
        if (command == "quit") break;
        if (command == "compare") {
            compareScenario(stringField(line, "scenario", "BASELINE"),
                std::clamp(static_cast<int>(numberField(line, "steps", 100)), 1, 1000));
            continue;
        }
        if (command == "step") {
            std::vector<SpatialEntity> entities;
            const auto& state = engine.getCurrentBuffer();
            entities.reserve(state.size());
            for (const auto& vehicle : state) {
                if (vehicle.is_arrived) continue;
                SpatialEntity entity;
                entity.id = vehicle.id; entity.position = vehicle.position; entity.heading = vehicle.heading;
                entity.lane_id = vehicle.lane_id; entity.road_id = vehicle.road_id; entity.speed = vehicle.speed;
                entity.length = vehicle.profile.length;
                entity.is_emergency = vehicle.profile.is_emergency && vehicle.profile.siren_active;
                entities.push_back(entity);
            }
            const double dt = std::clamp(numberField(line, "dt", 0.1), 0.001, 1.0);
            signals.updateQueues(entities);
            signals.step(dt);
            telemetry = engine.step(dt);
            has_step_telemetry = true;
        } else if (command == "configure") {
            engine.setThreadCount(static_cast<int>(numberField(line, "threads", engine.getThreadCount())));
            engine.setSchedulingPolicy(schedulePolicy(stringField(line, "policy", "CONGESTION_ADAPTIVE")));
            signals.setMode(signalMode(stringField(line, "signal_mode", "ACTUATED_ADAPTIVE")));
        } else if (command == "scenario") {
            scenarios.setScenario(scenarioType(stringField(line, "scenario", "BASELINE")));
            const int requested = static_cast<int>(numberField(line, "vehicles", vehicles));
            vehicles = std::clamp(requested, 1, 10000);
            engine.initializeVehicles(scenarios.generateScenarioVehicles(vehicles));
            telemetry = StepTelemetry{};
            has_step_telemetry = false;
        } else if (command == "reset") {
            scenarios.setScenario(scenarioType(stringField(line, "scenario", "BASELINE")));
            vehicles = std::clamp(static_cast<int>(numberField(line, "vehicles", vehicles)), 1, 10000);
            engine.initializeVehicles(scenarios.generateScenarioVehicles(vehicles));
            telemetry = StepTelemetry{};
            has_step_telemetry = false;
        } else if (command == "block_road") {
            const int edge_id = static_cast<int>(numberField(line, "edge_id", -1));
            scenarios.blockRoadSegment(edge_id, boolField(line, "blocked"));
            engine.initializeVehicles(scenarios.generateScenarioVehicles(static_cast<int>(engine.getCurrentBuffer().size())));
            telemetry = StepTelemetry{};
            has_step_telemetry = false;
        } else if (command == "dispatch_emergency") {
            Vec2d start{numberField(line, "start_x", 0.0), numberField(line, "start_y", 0.0)};
            Vec2d destination{numberField(line, "dest_x", 900.0), numberField(line, "dest_y", 900.0)};
            scenarios.spawnEmergencyVehicle(start, destination);
            const auto& dispatched = scenarios.getDispatchedEmergencyVehicles();
            if (!dispatched.empty()) engine.appendVehicles({dispatched.back()});
        }
        emitFrame();
    }
    return 0;
}

} // namespace traffic
