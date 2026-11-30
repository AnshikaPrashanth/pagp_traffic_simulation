#pragma once

#include "network/road_network.hpp"
#include "parallel/parallel_engine.hpp"
#include "optimization/adaptive_signal.hpp"
#include <string>
#include <vector>
#include <memory>

namespace traffic {

enum class ScenarioType {
    BASELINE_NORMAL = 0,
    PEAK_HOUR_INRUSH = 1,
    ACCIDENT_ROAD_CLOSURE = 2,
    EMERGENCY_PREEMPTION = 3,
    ADAPTIVE_SIGNAL_STUDY = 4,
    INFRASTRUCTURE_MODIFICATION = 5
};

struct ScenarioReport {
    std::string scenario_name;
    double simulated_duration_s = 0.0;
    std::size_t total_vehicles = 0;
    std::size_t completed_trips = 0;
    double average_travel_time_s = 0.0;
    double average_waiting_time_s = 0.0;
    double average_speed_mps = 0.0;
    double max_queue_length = 0.0;

    // Optimization comparisons
    double waiting_time_reduction_pct = 0.0;
    double throughput_gain_pct = 0.0;
    std::string notes;
};

class ScenarioManager {
public:
    ScenarioManager();
    ~ScenarioManager() = default;

    /// Setup simulation with designated real-world road network
    void initializeNetwork(std::shared_ptr<RoadNetwork> network);

    /// Configure active scenario
    void setScenario(ScenarioType type);
    ScenarioType getCurrentScenario() const { return current_scenario_; }
    std::string getScenarioName(ScenarioType type) const;

    /// Apply incident / road block
    void blockRoadSegment(int64_t edge_id, bool blocked = true);

    /// Spawn emergency vehicle agent with priority
    void spawnEmergencyVehicle(const Vec2d& start, const Vec2d& destination);
    const std::vector<VehicleSnapshot>& getDispatchedEmergencyVehicles() const { return dispatched_emergencies_; }

    /// Run full comparative study between baseline and optimized management
    std::pair<ScenarioReport, ScenarioReport> runComparativeStudy(
        ScenarioType scenario,
        int vehicle_count = 1500,
        int simulation_steps = 100,
        double dt = 0.1
    );

    /// Generate vehicles according to current scenario demand profile
    std::vector<VehicleSnapshot> generateScenarioVehicles(int count) const;

    RoadNetwork& getNetwork() { return *network_; }
    const RoadNetwork& getNetwork() const { return *network_; }

    AdaptiveSignalManager& getSignalManager() { return signal_manager_; }
    const AdaptiveSignalManager& getSignalManager() const { return signal_manager_; }

private:
    ScenarioType current_scenario_ = ScenarioType::BASELINE_NORMAL;
    std::shared_ptr<RoadNetwork> network_;
    AdaptiveSignalManager signal_manager_;
    std::vector<VehicleSnapshot> dispatched_emergencies_;
};

} // namespace traffic
