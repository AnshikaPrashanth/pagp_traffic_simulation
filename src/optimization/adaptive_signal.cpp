#include "optimization/adaptive_signal.hpp"
#include <cmath>

namespace traffic {

void IntersectionSignal::update(double dt) {
    time_in_phase += dt;

    // Emergency Preemption Override
    if (emergency_approaching_ns && current_phase != SignalPhase::NORTH_SOUTH_GREEN) {
        current_phase = SignalPhase::NORTH_SOUTH_GREEN;
        time_in_phase = 0.0;
        return;
    }
    if (emergency_approaching_ew && current_phase != SignalPhase::EAST_WEST_GREEN) {
        current_phase = SignalPhase::EAST_WEST_GREEN;
        time_in_phase = 0.0;
        return;
    }

    if (mode == SignalControlMode::FIXED_TIME) {
        if (current_phase == SignalPhase::NORTH_SOUTH_GREEN && time_in_phase >= fixed_green) {
            current_phase = SignalPhase::NORTH_SOUTH_YELLOW;
            time_in_phase = 0.0;
        } else if (current_phase == SignalPhase::NORTH_SOUTH_YELLOW && time_in_phase >= yellow_duration) {
            current_phase = SignalPhase::EAST_WEST_GREEN;
            time_in_phase = 0.0;
        } else if (current_phase == SignalPhase::EAST_WEST_GREEN && time_in_phase >= fixed_green) {
            current_phase = SignalPhase::EAST_WEST_YELLOW;
            time_in_phase = 0.0;
        } else if (current_phase == SignalPhase::EAST_WEST_YELLOW && time_in_phase >= yellow_duration) {
            current_phase = SignalPhase::NORTH_SOUTH_GREEN;
            time_in_phase = 0.0;
        }
    } else { // Webster actuated split, with pressure-based green extension.
        if (current_phase == SignalPhase::NORTH_SOUTH_GREEN) {
            const double allocated = std::clamp(webster_green_ns, min_green, max_green);
            const double pressure_ns = static_cast<double>(queue_ns);
            const double pressure_ew = static_cast<double>(queue_ew);
            const bool time_expired = time_in_phase >= max_green ||
                (time_in_phase >= allocated &&
                 (mode != SignalControlMode::MAX_PRESSURE || pressure_ns <= pressure_ew));
            const bool demand_switch = time_in_phase >= min_green && pressure_ew > pressure_ns + 2;
            if (time_expired || demand_switch) {
                current_phase = SignalPhase::NORTH_SOUTH_YELLOW;
                time_in_phase = 0.0;
            }
        } else if (current_phase == SignalPhase::NORTH_SOUTH_YELLOW) {
            if (time_in_phase >= yellow_duration) {
                current_phase = SignalPhase::EAST_WEST_GREEN;
                time_in_phase = 0.0;
            }
        } else if (current_phase == SignalPhase::EAST_WEST_GREEN) {
            const double allocated = std::clamp(webster_green_ew, min_green, max_green);
            const double pressure_ew = static_cast<double>(queue_ew);
            const double pressure_ns = static_cast<double>(queue_ns);
            const bool time_expired = time_in_phase >= max_green ||
                (time_in_phase >= allocated &&
                 (mode != SignalControlMode::MAX_PRESSURE || pressure_ew <= pressure_ns));
            bool demand_switch = (time_in_phase >= min_green) && (queue_ns > queue_ew + 2);
            if (time_expired || demand_switch) {
                current_phase = SignalPhase::EAST_WEST_YELLOW;
                time_in_phase = 0.0;
            }
        } else if (current_phase == SignalPhase::EAST_WEST_YELLOW) {
            if (time_in_phase >= yellow_duration) {
                current_phase = SignalPhase::NORTH_SOUTH_GREEN;
                time_in_phase = 0.0;
            }
        }
    }
}

bool IntersectionSignal::isGreenForDirection(double heading) const {
    // Heading in radians: 0 = East, PI/2 = North, PI = West, -PI/2 = South
    double cos_h = std::cos(heading);
    double sin_h = std::sin(heading);

    bool is_north_south = std::abs(sin_h) > std::abs(cos_h);

    if (is_north_south) {
        return current_phase == SignalPhase::NORTH_SOUTH_GREEN;
    } else {
        return current_phase == SignalPhase::EAST_WEST_GREEN;
    }
}

void AdaptiveSignalManager::clear() {
    signals_.clear();
}

void AdaptiveSignalManager::addSignal(int64_t node_id, const Vec2d& position) {
    IntersectionSignal sig;
    sig.node_id = node_id;
    sig.position = position;
    sig.mode = mode_;
    signals_[node_id] = sig;
}

void AdaptiveSignalManager::setMode(SignalControlMode mode) {
    mode_ = mode;
    for (auto& [id, sig] : signals_) {
        sig.mode = mode;
    }
}

void AdaptiveSignalManager::updateQueues(const std::vector<SpatialEntity>& entities, double detection_radius) {
    double r2 = detection_radius * detection_radius;

    for (auto& [id, sig] : signals_) {
        sig.queue_ns = 0;
        sig.queue_ew = 0;
        sig.emergency_approaching_ns = false;
        sig.emergency_approaching_ew = false;

        for (const auto& e : entities) {
            double d2 = e.position.distanceSquaredTo(sig.position);
            if (d2 <= r2) {
                double cos_h = std::cos(e.heading);
                double sin_h = std::sin(e.heading);
                bool is_ns = std::abs(sin_h) > std::abs(cos_h);

                // Queue condition: stopped or slow (< 2.5 m/s)
                if (e.speed < 2.5) {
                    if (is_ns) sig.queue_ns++;
                    else sig.queue_ew++;
                }

                // Emergency detection: ambulance/fire vehicle with siren
                if (e.is_emergency && e.speed > 0.5) {
                    if (is_ns) sig.emergency_approaching_ns = true;
                    else sig.emergency_approaching_ew = true;
                }
            }
        }
    }
    updateWebsterTimings();
}

void AdaptiveSignalManager::updateWebsterTimings(double lost_time_per_phase) {
    for (auto& [id, sig] : signals_) {
        (void)id;
        const double ns = static_cast<double>(std::max(0, sig.queue_ns));
        const double ew = static_cast<double>(std::max(0, sig.queue_ew));
        const double demand = ns + ew;
        if (demand <= 0.0) {
            sig.webster_green_ns = sig.webster_green_ew = sig.fixed_green;
            continue;
        }
        // Webster's optimum cycle, using normalized queue demand as the critical-flow ratio proxy.
        const double y = std::clamp(demand / 40.0, 0.05, 0.90);
        const double lost = std::max(0.0, lost_time_per_phase) * 2.0;
        const double cycle = std::clamp((1.5 * lost + 5.0) / (1.0 - y), 30.0, 120.0);
        const double effective_green = std::max(2.0, cycle - lost);
        const double ns_share = ns / demand;
        sig.webster_green_ns = std::clamp(effective_green * ns_share, sig.min_green, sig.max_green);
        sig.webster_green_ew = std::clamp(effective_green * (1.0 - ns_share), sig.min_green, sig.max_green);
    }
}

void AdaptiveSignalManager::step(double dt) {
    for (auto& [id, sig] : signals_) {
        sig.update(dt);
    }
}

const IntersectionSignal* AdaptiveSignalManager::getSignal(int64_t node_id) const {
    auto it = signals_.find(node_id);
    return (it != signals_.end()) ? &it->second : nullptr;
}

IntersectionSignal* AdaptiveSignalManager::getSignalMutable(int64_t node_id) {
    auto it = signals_.find(node_id);
    return (it != signals_.end()) ? &it->second : nullptr;
}

int AdaptiveSignalManager::getTotalQueuedVehicles() const {
    int total = 0;
    for (const auto& [id, sig] : signals_) {
        total += sig.queue_ns + sig.queue_ew;
    }
    return total;
}

double AdaptiveSignalManager::getAverageQueuePerIntersection() const {
    if (signals_.empty()) return 0.0;
    return static_cast<double>(getTotalQueuedVehicles()) / signals_.size();
}

} // namespace traffic
