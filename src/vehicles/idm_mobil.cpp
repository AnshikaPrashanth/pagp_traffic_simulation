#include "vehicles/idm_mobil.hpp"
#include <cmath>
#include <algorithm>

namespace traffic {

VehicleProfile VehicleProfile::makeCar() {
    VehicleProfile p;
    p.type = VehicleType::CAR;
    p.name = "Passenger Car";
    p.length = 4.5;
    p.width = 1.8;
    p.max_speed = 33.3; // 120 km/h
    p.idm.desired_speed = 13.89; // 50 km/h
    p.idm.time_headway = 1.4;
    p.idm.min_distance = 2.0;
    p.idm.max_acceleration = 2.2;
    p.idm.comfortable_decel = 2.0;
    p.idm.acceleration_exponent = 4.0;
    p.mobil.politeness = 0.3;
    p.mobil.safe_deceleration = 4.0;
    p.mobil.accel_threshold = 0.2;
    p.mobil.right_lane_bias = 0.1;
    p.is_emergency = false;
    p.siren_active = false;
    return p;
}

VehicleProfile VehicleProfile::makeBus() {
    VehicleProfile p;
    p.type = VehicleType::BUS;
    p.name = "City Bus";
    p.length = 12.0;
    p.width = 2.5;
    p.max_speed = 22.2; // 80 km/h
    p.idm.desired_speed = 11.11; // 40 km/h
    p.idm.time_headway = 2.0;
    p.idm.min_distance = 3.5;
    p.idm.max_acceleration = 1.2;
    p.idm.comfortable_decel = 1.5;
    p.idm.acceleration_exponent = 4.0;
    p.mobil.politeness = 0.6;
    p.mobil.safe_deceleration = 3.0;
    p.mobil.accel_threshold = 0.4;
    p.mobil.right_lane_bias = 0.3;
    p.is_emergency = false;
    p.siren_active = false;
    return p;
}

VehicleProfile VehicleProfile::makeTruck() {
    VehicleProfile p;
    p.type = VehicleType::TRUCK;
    p.name = "Freight Truck";
    p.length = 15.0;
    p.width = 2.5;
    p.max_speed = 25.0; // 90 km/h
    p.idm.desired_speed = 10.0; // 36 km/h
    p.idm.time_headway = 2.2;
    p.idm.min_distance = 4.0;
    p.idm.max_acceleration = 1.0;
    p.idm.comfortable_decel = 1.2;
    p.idm.acceleration_exponent = 4.0;
    p.mobil.politeness = 0.7;
    p.mobil.safe_deceleration = 2.5;
    p.mobil.accel_threshold = 0.5;
    p.mobil.right_lane_bias = 0.4;
    p.is_emergency = false;
    p.siren_active = false;
    return p;
}

VehicleProfile VehicleProfile::makeEmergency() {
    VehicleProfile p;
    p.type = VehicleType::EMERGENCY;
    p.name = "Emergency Vehicle (Ambulance/Fire)";
    p.length = 6.5;
    p.width = 2.2;
    p.max_speed = 41.7; // 150 km/h
    p.idm.desired_speed = 22.22; // 80 km/h in city
    p.idm.time_headway = 1.0;
    p.idm.min_distance = 2.0;
    p.idm.max_acceleration = 3.5;
    p.idm.comfortable_decel = 3.5;
    p.idm.acceleration_exponent = 4.0;
    p.mobil.politeness = 0.0; // Aggressive priority lane change
    p.mobil.safe_deceleration = 5.0;
    p.mobil.accel_threshold = 0.1;
    p.mobil.right_lane_bias = -0.2; // Prefers left/fast lane
    p.is_emergency = true;
    p.siren_active = true;
    return p;
}

VehicleProfile VehicleProfile::fromType(VehicleType t) {
    switch (t) {
        case VehicleType::BUS: return makeBus();
        case VehicleType::TRUCK: return makeTruck();
        case VehicleType::EMERGENCY: return makeEmergency();
        case VehicleType::CAR:
        default: return makeCar();
    }
}

double MicroscopicPhysics::computeIDM(double v, double v_lead, double gap,
                                      bool has_leader, const IDMParameters& params) {
    // Current speed cannot be negative
    v = std::max(0.0, v);

    // Free flow acceleration term: a * [ 1 - (v / v0)^delta ]
    double free_term = 0.0;
    if (params.desired_speed > 1e-4) {
        double ratio = v / params.desired_speed;
        free_term = 1.0 - std::pow(ratio, params.acceleration_exponent);
    } else {
        free_term = 1.0;
    }

    // Interaction term: - a * (s* / s)^2
    double interaction_term = 0.0;
    if (has_leader) {
        double delta_v = v - v_lead;
        double s_star = params.min_distance + v * params.time_headway;
        
        double dyn_term = (v * delta_v) / (2.0 * std::sqrt(std::max(0.1, params.max_acceleration * params.comfortable_decel)));
        if (dyn_term > 0.0) {
            s_star += dyn_term;
        }

        // Avoid division by zero or negative bumper-to-bumper distance
        double safe_gap = std::max(0.1, gap);
        double s_ratio = s_star / safe_gap;
        interaction_term = -(s_ratio * s_ratio);
    }

    double accel = params.max_acceleration * (free_term + interaction_term);

    // Enforce realistic physical boundaries: maximum acceleration and emergency braking
    accel = std::clamp(accel, -params.max_braking, params.max_acceleration);

    return accel;
}

bool MicroscopicPhysics::evaluateMOBIL(const VehicleProfile& ego_profile,
                                       double ego_accel_current,
                                       double ego_accel_target,
                                       double new_follower_accel_after,
                                       double new_follower_accel_before,
                                       double old_follower_accel_after,
                                       double old_follower_accel_before,
                                       bool is_right_change) {
    const auto& params = ego_profile.mobil;

    // Safety Criterion: The new follower must not brake harder than b_safe
    if (new_follower_accel_after < -params.safe_deceleration) {
        return false;
    }

    // Incentive Criterion:
    // Advantage to ego vehicle
    double ego_advantage = ego_accel_target - ego_accel_current;

    // Disadvantage / advantage to surrounding followers weighted by politeness factor p
    double follower_change = (new_follower_accel_after - new_follower_accel_before) +
                             (old_follower_accel_after - old_follower_accel_before);

    double total_incentive = ego_advantage + params.politeness * follower_change;

    // Add lane bias if applicable
    double threshold = params.accel_threshold;
    if (is_right_change) {
        threshold -= params.right_lane_bias;
    } else {
        threshold += params.right_lane_bias;
    }

    return total_incentive > threshold;
}

} // namespace traffic
