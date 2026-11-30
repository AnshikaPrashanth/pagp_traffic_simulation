#pragma once

#include "spatial/spatial_hash.hpp"
#include <vector>
#include <unordered_map>
#include <string>
#include <algorithm>

namespace traffic {

enum class SignalPhase {
    NORTH_SOUTH_GREEN = 0,
    NORTH_SOUTH_YELLOW = 1,
    EAST_WEST_GREEN = 2,
    EAST_WEST_YELLOW = 3,
    ALL_RED = 4
};

enum class SignalControlMode {
    FIXED_TIME = 0,
    ACTUATED_ADAPTIVE = 1,
    MAX_PRESSURE = 2,
    EMERGENCY_PRIORITY = 3
};

struct IntersectionSignal {
    int64_t node_id = 0;
    Vec2d position;
    SignalPhase current_phase = SignalPhase::NORTH_SOUTH_GREEN;
    SignalControlMode mode = SignalControlMode::ACTUATED_ADAPTIVE;

    double time_in_phase = 0.0;
    double min_green = 6.0;       // Minimum green time (seconds)
    double max_green = 45.0;      // Maximum green time (seconds)
    double yellow_duration = 3.0; // Yellow interval (seconds)
    double fixed_green = 15.0;    // Fixed-time baseline green
    double webster_green_ns = 20.0;
    double webster_green_ew = 20.0;
    double pressure_extension = 4.0;

    int queue_ns = 0;             // Queue count on North-South approaches
    int queue_ew = 0;             // Queue count on East-West approaches
    bool emergency_approaching_ns = false;
    bool emergency_approaching_ew = false;

    void update(double dt);
    bool isGreenForDirection(double heading) const;
};

class AdaptiveSignalManager {
public:
    AdaptiveSignalManager() = default;

    void clear();
    void addSignal(int64_t node_id, const Vec2d& position);
    void setMode(SignalControlMode mode);
    SignalControlMode getMode() const { return mode_; }

    /// Update queue measurements from current vehicle positions
    void updateQueues(const std::vector<SpatialEntity>& entities, double detection_radius = 65.0);

    /// Webster cycle split from observed approach demand (queue counts are the demand proxy).
    void updateWebsterTimings(double lost_time_per_phase = 3.0);

    /// Step signal timings
    void step(double dt);

    /// Query signal state at intersection
    const IntersectionSignal* getSignal(int64_t node_id) const;
    IntersectionSignal* getSignalMutable(int64_t node_id);

    const std::unordered_map<int64_t, IntersectionSignal>& getAllSignals() const { return signals_; }

    /// Aggregate metrics for decision support
    int getTotalQueuedVehicles() const;
    double getAverageQueuePerIntersection() const;

private:
    SignalControlMode mode_ = SignalControlMode::ACTUATED_ADAPTIVE;
    std::unordered_map<int64_t, IntersectionSignal> signals_;
};

} // namespace traffic
