#include "parallel/parallel_engine.hpp"

#ifdef _OPENMP
#include <omp.h>
#endif

#include <chrono>
#include <iostream>
#include <numeric>

namespace traffic {

ParallelSimulationEngine::ParallelSimulationEngine(int num_threads)
    : spatial_grid_(30.0) {
#ifdef _OPENMP
    if (num_threads <= 0) {
        num_threads_ = omp_get_max_threads();
    } else {
        num_threads_ = num_threads;
    }
#else
    num_threads_ = 1;
#endif
}

void ParallelSimulationEngine::setThreadCount(int threads) {
#ifdef _OPENMP
    if (threads <= 0) {
        num_threads_ = omp_get_max_threads();
    } else {
        num_threads_ = threads;
    }
#else
    num_threads_ = 1;
    (void)threads;
#endif
    adaptive_scheduler_.setThreadCount(num_threads_);
}

void ParallelSimulationEngine::initializeVehicles(const std::vector<VehicleSnapshot>& initial_vehicles) {
    buffer_a_ = initial_vehicles;
    buffer_b_ = initial_vehicles;
    read_buffer_ = &buffer_a_;
    write_buffer_ = &buffer_b_;
    simulated_time_ = 0.0;
    step_count_ = 0;

    // Calculate bounds for adaptive scheduler
    if (!initial_vehicles.empty()) {
        Vec2d min_p = initial_vehicles[0].position;
        Vec2d max_p = initial_vehicles[0].position;
        for (const auto& v : initial_vehicles) {
            min_p.x = std::min(min_p.x, v.position.x);
            min_p.y = std::min(min_p.y, v.position.y);
            max_p.x = std::max(max_p.x, v.position.x);
            max_p.y = std::max(max_p.y, v.position.y);
        }
        min_p.x -= 50.0;
        min_p.y -= 50.0;
        max_p.x += 50.0;
        max_p.y += 50.0;
        adaptive_scheduler_.configureBounds(min_p, max_p);
    }
    adaptive_scheduler_.setThreadCount(num_threads_);

    rebuildSpatialGrid();
}

void ParallelSimulationEngine::appendVehicles(const std::vector<VehicleSnapshot>& vehicles) {
    buffer_a_.insert(buffer_a_.end(), vehicles.begin(), vehicles.end());
    buffer_b_.insert(buffer_b_.end(), vehicles.begin(), vehicles.end());
    read_buffer_ = &buffer_a_;
    write_buffer_ = &buffer_b_;
    rebuildSpatialGrid();
}

void ParallelSimulationEngine::rebuildSpatialGrid() {
    std::vector<SpatialEntity> entities;
    entities.reserve(read_buffer_->size());

    for (const auto& v : *read_buffer_) {
        if (!v.is_arrived) {
            SpatialEntity e;
            e.id = v.id;
            e.position = v.position;
            e.heading = v.heading;
            e.lane_id = v.lane_id;
            e.road_id = v.road_id;
            e.speed = v.speed;
            e.length = v.profile.length;
            e.is_emergency = v.profile.is_emergency && v.profile.siren_active;
            entities.push_back(e);
        }
    }
    spatial_grid_.build(entities);
}

void ParallelSimulationEngine::updateSingleVehicle(const VehicleSnapshot& ego, VehicleSnapshot& next_ego, double dt) {
    next_ego = ego; // Copy static attributes (id, profile, waypoints, etc.)

    if (ego.is_arrived) {
        return;
    }

    next_ego.total_travel_time += dt;

    // 1. Leader identification via Spatial Hash Grid
    SpatialEntity ego_entity;
    ego_entity.id = ego.id;
    ego_entity.position = ego.position;
    ego_entity.heading = ego.heading;
    ego_entity.lane_id = ego.lane_id;
    ego_entity.road_id = ego.road_id;
    ego_entity.speed = ego.speed;
    ego_entity.length = ego.profile.length;

    SpatialEntity leader;
    bool has_leader = spatial_grid_.findLeader(ego_entity, 120.0, leader);

    double gap = 1000.0;
    double lead_speed = ego.speed;
    if (has_leader) {
        gap = std::max(0.1, ego.position.distanceTo(leader.position) - (leader.length + ego.profile.length) * 0.5);
        lead_speed = leader.speed;
    }

    // 2. Longitudinal dynamics via IDM
    IDMParameters road_parameters = ego.profile.idm;
    road_parameters.desired_speed = std::min(road_parameters.desired_speed, ego.road_speed_limit);

    // A red/yellow signal is a stationary virtual leader at its stop line.
    if (signal_manager_) {
        for (const auto& [node_id, signal] : signal_manager_->getAllSignals()) {
            (void)node_id;
            const Vec2d to_signal = signal.position - ego.position;
            const double distance = to_signal.length();
            if (distance <= ego.profile.length || distance > 25.0) continue;
            const double forward = to_signal.x * std::cos(ego.heading) + to_signal.y * std::sin(ego.heading);
            const double lateral = std::abs(to_signal.x * std::sin(ego.heading) - to_signal.y * std::cos(ego.heading));
            if (forward <= 0.0 || lateral > 8.0 || signal.isGreenForDirection(ego.heading)) continue;
            const double stop_gap = std::max(0.1, distance - ego.profile.length * 0.5);
            if (!has_leader || stop_gap < gap) {
                has_leader = true;
                gap = stop_gap;
                lead_speed = 0.0;
            }
        }
    }

    double accel = MicroscopicPhysics::computeIDM(ego.speed, lead_speed, gap, has_leader, road_parameters);
    next_ego.acceleration = accel;

    // 3. Lateral dynamics & Lane changing via MOBIL (for multi-lane roads)
    // Check if target lane exists
    int current_lane = ego.lane_id;
    int candidate_lane = -1;
    bool is_right = false;

    // Try alternate lane
    if (current_lane == 0) {
        candidate_lane = 1;
        is_right = false;
    } else if (current_lane == 1) {
        candidate_lane = 0;
        is_right = true;
    }

    if (candidate_lane >= 0) {
        bool has_target_lead = false;
        SpatialEntity target_lead;
        bool has_target_foll = false;
        SpatialEntity target_foll;

        spatial_grid_.findSurroundingInLane(ego_entity, candidate_lane, 100.0, 50.0,
                                            has_target_lead, target_lead,
                                            has_target_foll, target_foll);

        double gap_target = has_target_lead ? std::max(0.1, ego.position.distanceTo(target_lead.position) - target_lead.length) : 1000.0;
        double speed_target_lead = has_target_lead ? target_lead.speed : ego.profile.idm.desired_speed;
        double accel_target = MicroscopicPhysics::computeIDM(ego.speed, speed_target_lead, gap_target, has_target_lead, road_parameters);

        double new_foll_after = 0.0;
        double new_foll_before = 0.0;
        if (has_target_foll) {
            double gap_foll_before = 100.0;
            new_foll_before = MicroscopicPhysics::computeIDM(target_foll.speed, target_lead.speed, gap_foll_before, has_target_lead, road_parameters);
            double gap_foll_after = std::max(0.1, target_foll.position.distanceTo(ego.position) - ego.profile.length);
            new_foll_after = MicroscopicPhysics::computeIDM(target_foll.speed, ego.speed, gap_foll_after, true, road_parameters);
        }

        bool lane_change = MicroscopicPhysics::evaluateMOBIL(ego.profile, accel, accel_target,
                                                             new_foll_after, new_foll_before,
                                                             0.0, 0.0, is_right);
        if (lane_change) {
            next_ego.lane_id = candidate_lane;
            accel = accel_target;
            next_ego.acceleration = accel_target;
        }
    }

    // 4. Update speed
    double next_speed = std::clamp(ego.speed + accel * dt, 0.0, std::min(ego.profile.max_speed, ego.road_speed_limit));
    // Keep the integration step from crossing a physical leader or a red-light stop line.
    if (has_leader && dt > 0.0)
        next_speed = std::min(next_speed, std::max(0.0, gap - 0.25) / dt);
    next_ego.speed = next_speed;

    if (next_speed < 0.2) {
        next_ego.is_waiting = true;
        next_ego.wait_time += dt;
    } else {
        next_ego.is_waiting = false;
    }

    // 5. Update spatial position along waypoints
    if (!ego.waypoints.empty() && ego.waypoint_index < ego.waypoints.size()) {
        Vec2d target = ego.waypoints[ego.waypoint_index];
        Vec2d to_target = target - ego.position;
        double dist_to_target = to_target.length();

        if (dist_to_target < 2.0) {
            // Reached waypoint
            next_ego.waypoint_index++;
            if (next_ego.waypoint_index >= ego.waypoints.size()) {
                next_ego.is_arrived = true;
                next_ego.position = target;
                next_ego.speed = 0.0;
                return;
            }
            target = ego.waypoints[next_ego.waypoint_index];
            if (next_ego.waypoint_index < ego.waypoint_road_ids.size())
                next_ego.road_id = ego.waypoint_road_ids[next_ego.waypoint_index];
            if (next_ego.waypoint_index < ego.waypoint_speed_limits.size())
                next_ego.road_speed_limit = ego.waypoint_speed_limits[next_ego.waypoint_index];
            to_target = target - ego.position;
            dist_to_target = to_target.length();
        }

        if (dist_to_target > 1e-4) {
            double heading = std::atan2(to_target.y, to_target.x);
            next_ego.heading = heading;

            double step_dist = next_speed * dt;
            if (step_dist >= dist_to_target) {
                next_ego.position = target;
            } else {
                next_ego.position.x += (to_target.x / dist_to_target) * step_dist;
                next_ego.position.y += (to_target.y / dist_to_target) * step_dist;
            }
        }
    } else {
        // Linear movement along current heading if no waypoints
        next_ego.position.x += next_speed * std::cos(ego.heading) * dt;
        next_ego.position.y += next_speed * std::sin(ego.heading) * dt;
    }
}

StepTelemetry ParallelSimulationEngine::step(double dt) {
    auto t_start = std::chrono::high_resolution_clock::now();

    // 1. Spatial Hash Grid construction
    auto t_spatial_start = std::chrono::high_resolution_clock::now();
    rebuildSpatialGrid();
    auto t_spatial_end = std::chrono::high_resolution_clock::now();

    // 2. Concurrent vehicle updates using Jacobi double-buffering
    const auto& curr = *read_buffer_;
    auto& next = *write_buffer_;
    const int n = static_cast<int>(curr.size());

    auto t_update_start = std::chrono::high_resolution_clock::now();

#ifdef _OPENMP
    std::vector<std::size_t> worker_work_counts(static_cast<std::size_t>(std::max(1, num_threads_)), 0);
    std::vector<double> worker_time_ms(static_cast<std::size_t>(std::max(1, num_threads_)), 0.0);
    int actual_threads = 1;
    if (policy_ == SchedulingPolicy::ADAPTIVE) {
        std::vector<SpatialEntity> entities;
        entities.reserve(curr.size());
        for (const auto& v : curr) {
            SpatialEntity e;
            e.id = v.id;
            e.position = v.position;
            e.heading = v.heading;
            e.lane_id = v.lane_id;
            e.road_id = v.road_id;
            e.speed = v.speed;
            e.length = v.profile.length;
            e.is_emergency = v.profile.is_emergency && v.profile.siren_active;
            entities.push_back(e);
        }
        adaptive_scheduler_.evaluateWorkload(entities);
        adaptive_scheduler_.partitionWorkload();

        const auto& partitions = adaptive_scheduler_.getPartitions();
        const int num_parts = static_cast<int>(partitions.size());

        #pragma omp parallel num_threads(num_threads_)
        {
            const int tid = omp_get_thread_num();
            if (tid == 0) actual_threads = omp_get_num_threads();
            const auto worker_start = std::chrono::steady_clock::now();
            #pragma omp for schedule(static) nowait
            for (int p = 0; p < num_parts; ++p) {
                for (int idx : partitions[p].vehicle_indices) {
                    updateSingleVehicle(curr[idx], next[idx], dt);
                    ++worker_work_counts[static_cast<std::size_t>(tid)];
                }
            }
            worker_time_ms[static_cast<std::size_t>(tid)] = std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - worker_start).count();
        }
    } else {
        #pragma omp parallel num_threads(num_threads_)
        {
            const int tid = omp_get_thread_num();
            if (tid == 0) actual_threads = omp_get_num_threads();
            const auto worker_start = std::chrono::steady_clock::now();
            if (policy_ == SchedulingPolicy::DYNAMIC) {
                #pragma omp for schedule(dynamic, chunk_size_) nowait
                for (int i = 0; i < n; ++i) { updateSingleVehicle(curr[i], next[i], dt); ++worker_work_counts[static_cast<std::size_t>(tid)]; }
            } else if (policy_ == SchedulingPolicy::GUIDED) {
                #pragma omp for schedule(guided, chunk_size_) nowait
                for (int i = 0; i < n; ++i) { updateSingleVehicle(curr[i], next[i], dt); ++worker_work_counts[static_cast<std::size_t>(tid)]; }
            } else {
                #pragma omp for schedule(static) nowait
                for (int i = 0; i < n; ++i) { updateSingleVehicle(curr[i], next[i], dt); ++worker_work_counts[static_cast<std::size_t>(tid)]; }
            }
            worker_time_ms[static_cast<std::size_t>(tid)] = std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - worker_start).count();
        }
    }
#else
    std::vector<std::size_t> worker_work_counts(1, 0);
    std::vector<double> worker_time_ms(1, 0.0);
    const auto worker_start = std::chrono::steady_clock::now();
    for (int i = 0; i < n; ++i) {
        updateSingleVehicle(curr[i], next[i], dt);
        ++worker_work_counts[0];
    }
    worker_time_ms[0] = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - worker_start).count();
    const int actual_threads = 1;
#endif

    worker_work_counts.resize(static_cast<std::size_t>(std::max(1, actual_threads)));
    worker_time_ms.resize(static_cast<std::size_t>(std::max(1, actual_threads)));

    auto t_update_end = std::chrono::high_resolution_clock::now();

    // 3. Swap buffers (Jacobi pointer flip)
    std::swap(read_buffer_, write_buffer_);

    // 4. Update simulation state
    simulated_time_ += dt;
    step_count_++;

    auto t_end = std::chrono::high_resolution_clock::now();

    // 5. Gather Telemetry
    std::chrono::duration<double, std::milli> total_duration = t_end - t_start;
    std::chrono::duration<double, std::milli> spatial_duration = t_spatial_end - t_spatial_start;
    std::chrono::duration<double, std::milli> update_duration = t_update_end - t_update_start;

    std::size_t active = 0;
    std::size_t arrived = 0;
    double speed_sum = 0.0;
    double wait_sum = 0.0;

    for (const auto& v : *read_buffer_) {
        if (v.is_arrived) {
            arrived++;
        } else {
            active++;
            speed_sum += v.speed;
            wait_sum += v.wait_time;
        }
    }

    latest_telemetry_.step_time_ms = total_duration.count();
    latest_telemetry_.spatial_build_time_ms = spatial_duration.count();
    latest_telemetry_.vehicle_update_time_ms = update_duration.count();
    latest_telemetry_.active_vehicles = active;
    latest_telemetry_.arrived_vehicles = arrived;
    latest_telemetry_.average_speed = active > 0 ? (speed_sum / active) : 0.0;
    latest_telemetry_.average_wait_time = active > 0 ? (wait_sum / active) : 0.0;
    latest_telemetry_.throughput_vps = total_duration.count() > 0.0 ? (n * 1000.0 / total_duration.count()) : 0.0;
    latest_telemetry_.thread_count = actual_threads;
    latest_telemetry_.policy = policy_;
    latest_telemetry_.worker_work_counts = worker_work_counts;
    latest_telemetry_.worker_time_ms = worker_time_ms;
    const double mean_work = worker_work_counts.empty() ? 0.0 : static_cast<double>(n) / worker_work_counts.size();
    const auto max_work = worker_work_counts.empty() ? 0 : *std::max_element(worker_work_counts.begin(), worker_work_counts.end());
    latest_telemetry_.work_count_imbalance = mean_work > 0.0 ? (static_cast<double>(max_work) - mean_work) / mean_work : 0.0;
    const double mean_worker_time = worker_time_ms.empty() ? 0.0 :
        std::accumulate(worker_time_ms.begin(), worker_time_ms.end(), 0.0) / worker_time_ms.size();
    const double max_worker_time = worker_time_ms.empty() ? 0.0 : *std::max_element(worker_time_ms.begin(), worker_time_ms.end());
    latest_telemetry_.load_imbalance = mean_worker_time > 0.0 ? (max_worker_time - mean_worker_time) / mean_worker_time : 0.0;

    return latest_telemetry_;
}

StepTelemetry ParallelSimulationEngine::stepSequential(double dt) {
    auto t_start = std::chrono::high_resolution_clock::now();

    rebuildSpatialGrid();

    const auto& curr = *read_buffer_;
    auto& next = *write_buffer_;
    const int n = static_cast<int>(curr.size());

    auto t_update_start = std::chrono::high_resolution_clock::now();
    for (int i = 0; i < n; ++i) {
        updateSingleVehicle(curr[i], next[i], dt);
    }
    auto t_update_end = std::chrono::high_resolution_clock::now();

    std::swap(read_buffer_, write_buffer_);
    simulated_time_ += dt;
    step_count_++;

    auto t_end = std::chrono::high_resolution_clock::now();
    std::chrono::duration<double, std::milli> total_duration = t_end - t_start;
    std::chrono::duration<double, std::milli> update_duration = t_update_end - t_update_start;

    StepTelemetry telem = latest_telemetry_;
    telem.step_time_ms = total_duration.count();
    telem.vehicle_update_time_ms = update_duration.count();
    telem.thread_count = 1;
    telem.worker_work_counts = {static_cast<std::size_t>(n)};
    telem.worker_time_ms = {update_duration.count()};
    telem.load_imbalance = 0.0;
    telem.work_count_imbalance = 0.0;
    telem.throughput_vps = total_duration.count() > 0.0 ? (n * 1000.0 / total_duration.count()) : 0.0;
    std::size_t active = 0, arrived = 0;
    double speed_sum = 0.0, wait_sum = 0.0;
    for (const auto& vehicle : *read_buffer_) {
        if (vehicle.is_arrived) ++arrived;
        else { ++active; speed_sum += vehicle.speed; wait_sum += vehicle.wait_time; }
    }
    telem.active_vehicles = active;
    telem.arrived_vehicles = arrived;
    telem.average_speed = active ? speed_sum / active : 0.0;
    telem.average_wait_time = active ? wait_sum / active : 0.0;
    latest_telemetry_ = telem;
    return telem;
}

bool ParallelSimulationEngine::isAllArrived() const {
    for (const auto& v : *read_buffer_) {
        if (!v.is_arrived) return false;
    }
    return true;
}

} // namespace traffic
