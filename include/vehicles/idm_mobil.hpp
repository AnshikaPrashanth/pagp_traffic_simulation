#pragma once

#include "spatial/spatial_hash.hpp"
#include <string>
#include <algorithm>
#include <cmath>

namespace traffic {

/**
 * @brief Heterogeneous vehicle types supported in simulation
 */
enum class VehicleType {
    CAR = 0,
    BUS = 1,
    TRUCK = 2,
    EMERGENCY = 3
};

/**
 * @brief Parameters for Intelligent Driver Model (IDM)
 */
struct IDMParameters {
    double desired_speed = 13.89;    // v0: ~50 km/h (m/s)
    double time_headway = 1.5;       // T: seconds
    double min_distance = 2.0;       // s0: meters
    double max_acceleration = 2.0;   // a: m/s^2
    double comfortable_decel = 2.0;  // b: m/s^2
    double acceleration_exponent = 4.0; // delta
    double max_braking = 8.0;        // Emergency braking cap (m/s^2)
};

/**
 * @brief Parameters for MOBIL Lane-Changing Model
 */
struct MOBILParameters {
    double politeness = 0.3;          // p: factor in [0, 1]
    double safe_deceleration = 4.0;   // b_safe: max brake allowed for new follower (m/s^2)
    double accel_threshold = 0.2;     // delta_a_th: threshold to trigger lane change (m/s^2)
    double right_lane_bias = 0.1;     // Bias to keep right on multi-lane roads
};

/**
 * @brief Physical characteristics per vehicle category
 */
struct VehicleProfile {
    VehicleType type = VehicleType::CAR;
    std::string name = "Car";
    double length = 4.5;   // meters
    double width = 1.8;    // meters
    double max_speed = 33.3; // m/s (~120 km/h)
    IDMParameters idm;
    MOBILParameters mobil;
    bool is_emergency = false;
    bool siren_active = false;

    static VehicleProfile makeCar();
    static VehicleProfile makeBus();
    static VehicleProfile makeTruck();
    static VehicleProfile makeEmergency();
    static VehicleProfile fromType(VehicleType t);
};

/**
 * @brief Microscopic traffic physics calculator using IDM and MOBIL models
 */
class MicroscopicPhysics {
public:
    /**
     * @brief Computes IDM longitudinal acceleration
     * 
     * a_idm = a * [ 1 - (v/v0)^delta - (s*(v, delta_v) / s_gap)^2 ]
     * s*(v, delta_v) = s0 + max(0, v*T + (v * delta_v) / (2 * sqrt(a*b)))
     * 
     * @param v Current vehicle speed (m/s)
     * @param v_lead Speed of vehicle ahead (m/s) (ignored if no leader)
     * @param gap Bumper-to-bumper distance to leader (m) (ignored if no leader)
     * @param has_leader Whether a leading vehicle exists
     * @param params IDM parameter set
     * @return Longitudinal acceleration in m/s^2
     */
    static double computeIDM(double v, double v_lead, double gap,
                             bool has_leader, const IDMParameters& params);

    /**
     * @brief Evaluates whether a lane change should be performed under MOBIL
     * 
     * Safety Criterion:
     *   a_new_follower >= -b_safe
     * 
     * Incentive Criterion:
     *   (a_ego_target - a_ego_current) + p * [ (a_new_follower_target - a_new_follower_orig) +
     *                                          (a_old_follower_target - a_old_follower_orig) ] > threshold
     * 
     * @param ego_profile Ego vehicle profile
     * @param ego_accel_current Current acceleration of ego vehicle in current lane
     * @param ego_accel_target Expected acceleration of ego vehicle in candidate lane
     * @param new_follower_accel_after Expected acceleration of new follower after lane change
     * @param new_follower_accel_before Current acceleration of new follower
     * @param old_follower_accel_after Expected acceleration of old follower after ego leaves
     * @param old_follower_accel_before Current acceleration of old follower
     * @param is_right_change True if changing to the right lane, false if to the left
     * @return true if lane change is safe and beneficial
     */
    static bool evaluateMOBIL(const VehicleProfile& ego_profile,
                             double ego_accel_current,
                             double ego_accel_target,
                             double new_follower_accel_after,
                             double new_follower_accel_before,
                             double old_follower_accel_after,
                             double old_follower_accel_before,
                             bool is_right_change);
};

} // namespace traffic
