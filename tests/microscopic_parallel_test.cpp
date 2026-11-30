#include "test_framework.hpp"
#include "spatial/spatial_hash.hpp"
#include "vehicles/idm_mobil.hpp"
#include "parallel/parallel_engine.hpp"
#include <cmath>
#include <iostream>

using namespace traffic;

TEST(SpatialHashBasicInsertionAndQuery) {
    SpatialHashGrid grid(25.0);
    EXPECT_EQ(grid.getEntityCount(), 0);

    SpatialEntity e1{1, Vec2d{10.0, 10.0}, 0.0, 0, 1, 10.0, 4.5};
    SpatialEntity e2{2, Vec2d{20.0, 10.0}, 0.0, 0, 1, 10.0, 4.5};
    SpatialEntity e3{3, Vec2d{200.0, 200.0}, 0.0, 0, 1, 10.0, 4.5};

    grid.insert(e1);
    grid.insert(e2);
    grid.insert(e3);

    EXPECT_EQ(grid.getEntityCount(), 3);

    auto near_e1 = grid.queryRadius(e1.position, 15.0);
    // Should find e1 and e2, but not e3
    EXPECT_EQ(near_e1.size(), 2);

    auto near_e3 = grid.queryRadius(e3.position, 10.0);
    EXPECT_EQ(near_e3.size(), 1);
    EXPECT_EQ(near_e3[0].id, 3);
}

TEST(SpatialHashNaiveEquivalence) {
    SpatialHashGrid grid(20.0);
    std::vector<SpatialEntity> entities;

    for (int i = 0; i < 50; ++i) {
        SpatialEntity e{i, Vec2d{i * 5.0, (i % 5) * 4.0}, 0.0, 0, 1, 12.0, 4.5};
        entities.push_back(e);
        grid.insert(e);
    }

    Vec2d center{50.0, 10.0};
    double radius = 25.0;

    auto from_hash = grid.queryRadius(center, radius);
    auto from_naive = grid.naiveRadiusSearch(entities, center, radius);

    EXPECT_EQ(from_hash.size(), from_naive.size());
}

TEST(SpatialHashFindLeaderAndFollower) {
    SpatialHashGrid grid(30.0);

    SpatialEntity follower{1, Vec2d{0.0, 0.0}, 0.0, 0, 1, 15.0, 4.5};
    SpatialEntity ego{2, Vec2d{30.0, 0.0}, 0.0, 0, 1, 12.0, 4.5};
    SpatialEntity leader{3, Vec2d{65.0, 0.0}, 0.0, 0, 1, 10.0, 4.5};

    grid.insert(follower);
    grid.insert(ego);
    grid.insert(leader);

    SpatialEntity found_leader;
    bool has_lead = grid.findLeader(ego, 100.0, found_leader);
    EXPECT_TRUE(has_lead);
    EXPECT_EQ(found_leader.id, 3);

    SpatialEntity found_follower;
    bool has_foll = grid.findFollower(ego, 100.0, found_follower);
    EXPECT_TRUE(has_foll);
    EXPECT_EQ(found_follower.id, 1);
}

TEST(IDMFreeFlowAcceleration) {
    IDMParameters params;
    params.desired_speed = 15.0; // 15 m/s
    params.max_acceleration = 2.0;
    params.acceleration_exponent = 4.0;

    // At standstill (v = 0), acceleration should equal max_acceleration
    double a_start = MicroscopicPhysics::computeIDM(0.0, 0.0, 100.0, false, params);
    EXPECT_EQ(std::round(a_start * 10.0) / 10.0, 2.0);

    // At desired speed (v = v0), acceleration should be ~0.0
    double a_v0 = MicroscopicPhysics::computeIDM(15.0, 0.0, 100.0, false, params);
    EXPECT_LT(std::abs(a_v0), 0.01);

    // Over speed (v > v0), acceleration should be negative
    double a_over = MicroscopicPhysics::computeIDM(20.0, 0.0, 100.0, false, params);
    EXPECT_LT(a_over, 0.0);
}

TEST(IDMCarFollowingBraking) {
    IDMParameters params;
    params.desired_speed = 15.0;
    params.min_distance = 2.0;
    params.time_headway = 1.5;
    params.max_acceleration = 2.0;
    params.comfortable_decel = 2.0;

    // Approaching stopped leader at close distance (gap = 5m, v = 15m/s)
    double a_brake = MicroscopicPhysics::computeIDM(15.0, 0.0, 5.0, true, params);
    EXPECT_LT(a_brake, -2.0); // Strong braking required

    // When follower is travelling at same speed as leader at large distance
    double a_cruise = MicroscopicPhysics::computeIDM(10.0, 10.0, 50.0, true, params);
    EXPECT_GT(a_cruise, 0.0); // Can accelerate comfortably towards desired 15 m/s
}

TEST(MOBILLaneChangingDecisions) {
    auto car = VehicleProfile::makeCar();

    // 1. Unsafe lane change: new follower would have to brake beyond b_safe
    // ego accel = 1.0 -> 1.5, but new follower accel = -5.5 (worse than -b_safe=-4.0)
    bool unsafe = MicroscopicPhysics::evaluateMOBIL(car, 1.0, 1.5, -5.5, 0.0, 0.0, 0.0, true);
    EXPECT_FALSE(unsafe);

    // 2. Safe & beneficial lane change
    // Ego gains 1.2 m/s^2, new follower slightly brakes (-0.5 vs 0.0), old follower improves
    bool beneficial = MicroscopicPhysics::evaluateMOBIL(car, 0.2, 1.8, -0.2, 0.0, 0.5, 0.0, true);
    EXPECT_TRUE(beneficial);
}

TEST(HeterogeneousVehicleProfiles) {
    auto car = VehicleProfile::makeCar();
    auto bus = VehicleProfile::makeBus();
    auto truck = VehicleProfile::makeTruck();
    auto emergency = VehicleProfile::makeEmergency();

    EXPECT_EQ(car.type, VehicleType::CAR);
    EXPECT_EQ(bus.type, VehicleType::BUS);
    EXPECT_EQ(truck.type, VehicleType::TRUCK);
    EXPECT_EQ(emergency.type, VehicleType::EMERGENCY);

    // Emergency vehicle should have higher max speed and lower politeness than truck
    EXPECT_GT(emergency.max_speed, truck.max_speed);
    EXPECT_LT(emergency.mobil.politeness, truck.mobil.politeness);
    EXPECT_TRUE(emergency.is_emergency);
    EXPECT_FALSE(car.is_emergency);
}

TEST(ParallelEngineJacobiDoubleBuffering) {
    ParallelSimulationEngine engine(2);

    std::vector<VehicleSnapshot> vehicles;
    // Spawn 10 vehicles in a line
    for (int i = 0; i < 10; ++i) {
        VehicleSnapshot v;
        v.id = i;
        v.profile = VehicleProfile::makeCar();
        v.position = Vec2d{i * 15.0, 0.0};
        v.speed = 10.0;
        v.heading = 0.0;
        v.road_id = 1;
        v.lane_id = 0;
        v.waypoints = {Vec2d{300.0, 0.0}};
        vehicles.push_back(v);
    }

    engine.initializeVehicles(vehicles);
    EXPECT_EQ(engine.getCurrentBuffer().size(), 10);

    // Run 5 simulation steps
    for (int s = 0; s < 5; ++s) {
        auto telem = engine.step(0.1);
        EXPECT_GT(telem.throughput_vps, 0.0);
    }

    const auto& after = engine.getCurrentBuffer();
    // Vehicles should have moved forward (x > initial_x)
    for (int i = 0; i < 10; ++i) {
        EXPECT_GT(after[i].position.x, i * 15.0);
        EXPECT_GT(after[i].total_travel_time, 0.0);
    }
}
