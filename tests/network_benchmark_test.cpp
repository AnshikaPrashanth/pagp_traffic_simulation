#include "test_framework.hpp"
#include "network/road_network.hpp"
#include "parallel/simd_physics.hpp"
#include "parallel/adaptive_scheduler.hpp"
#include "benchmark/benchmark_suite.hpp"
#include "optimization/adaptive_signal.hpp"
#include "optimization/scenario_manager.hpp"
#include <cmath>
#include <fstream>
#include <sstream>

using namespace traffic;

TEST(GeoProjectionAccuracy) {
    // Reference: Times Square (40.7580, -73.9855)
    GeoProjection proj(40.7580, -73.9855);

    // 1 km East
    Vec2d p_east = proj.toLocalMeters(40.7580, -73.9736);
    EXPECT_GT(p_east.x, 900.0);
    EXPECT_LT(p_east.x, 1100.0);
    EXPECT_LT(std::abs(p_east.y), 10.0);

    // Round-trip conversion
    GeoCoord roundtrip = proj.toGeoCoord(p_east.x, p_east.y);
    EXPECT_LT(std::abs(roundtrip.lat - 40.7580), 1e-4);
    EXPECT_LT(std::abs(roundtrip.lon - (-73.9736)), 1e-4);
}

TEST(RoadNetworkConstructionAndAStar) {
    RoadNetwork net;

    // Create a 3x3 grid network
    // 1 - 2 - 3
    // |   |   |
    // 4 - 5 - 6
    // |   |   |
    // 7 - 8 - 9
    for (int y = 0; y < 3; ++y) {
        for (int x = 0; x < 3; ++x) {
            int64_t id = y * 3 + x + 1;
            net.addNodeWithLocal(id, x * 100.0, y * 100.0, false);
        }
    }

    int64_t edge_id = 1;
    // Horizontal edges
    for (int y = 0; y < 3; ++y) {
        for (int x = 0; x < 2; ++x) {
            int64_t u = y * 3 + x + 1;
            int64_t v = y * 3 + x + 2;
            net.addEdge(edge_id++, u, v, "H-Road", 15.0, 2, false);
        }
    }
    // Vertical edges
    for (int x = 0; x < 3; ++x) {
        for (int y = 0; y < 2; ++y) {
            int64_t u = y * 3 + x + 1;
            int64_t v = (y + 1) * 3 + x + 1;
            net.addEdge(edge_id++, u, v, "V-Road", 15.0, 2, false);
        }
    }

    EXPECT_EQ(net.getAllNodes().size(), 9);

    // Find path from node 1 (0,0) to node 9 (200,200)
    auto path = net.findPathAStar(1, 9, false);
    EXPECT_FALSE(path.empty());
    // Manhattan path: 4 edge steps
    EXPECT_EQ(path.size(), 4);

    // Test live congestion avoidance
    // Block the edge on node 1->2
    auto* edge_1_2 = net.getEdgeMutable(1);
    if (edge_1_2) {
        edge_1_2->is_blocked = true;
    }
    auto path_reroute = net.findPathAStar(1, 9, true);
    EXPECT_FALSE(path_reroute.empty());
    // Should now go 1->4 (south) first instead of 1->2
    EXPECT_NE(path_reroute[0], 1);
}

TEST(RoadNetworkGeoJSONLoading) {
    std::string sample_geojson = R"({
      "type": "FeatureCollection",
      "features": [
        {
          "type": "Feature",
          "properties": { "name": "Main Blvd" },
          "geometry": {
            "type": "LineString",
            "coordinates": [
              [-73.9855, 40.7580],
              [-73.9800, 40.7585],
              [-73.9750, 40.7590]
            ]
          }
        }
      ]
    })";

    RoadNetwork net;
    bool loaded = net.loadFromGeoJSON(sample_geojson);
    EXPECT_TRUE(loaded);
    EXPECT_EQ(net.getAllNodes().size(), 3);
    // 2 two-way road segments = 4 directed edges
    EXPECT_EQ(net.getAllEdges().size(), 4);
}

TEST(SIMDCorrectnessAgainstScalar) {
    const std::size_t N = 64;
    std::vector<double> speeds(N);
    std::vector<double> lead_speeds(N);
    std::vector<double> gaps(N);
    std::vector<int> has_leaders(N);
    std::vector<double> accel_scalar(N);
    std::vector<double> accel_simd(N);

    IDMParameters params;

    for (std::size_t i = 0; i < N; ++i) {
        speeds[i] = 5.0 + (i % 15);
        lead_speeds[i] = 4.0 + ((i + 2) % 15);
        gaps[i] = 3.0 + (i % 25);
        has_leaders[i] = (i % 5 != 0) ? 1 : 0;
    }

    SIMDPhysics::computeIDMBatchScalar(speeds.data(), lead_speeds.data(), gaps.data(),
                                       has_leaders.data(), accel_scalar.data(), N, params);

    SIMDPhysics::computeIDMBatch(speeds.data(), lead_speeds.data(), gaps.data(),
                                 has_leaders.data(), accel_simd.data(), N, params);

    for (std::size_t i = 0; i < N; ++i) {
        double diff = std::abs(accel_scalar[i] - accel_simd[i]);
        EXPECT_LT(diff, 1e-4);
    }
}

TEST(CongestionAwareSchedulerImbalanceReduction) {
    CongestionAwareScheduler scheduler(4, 4);
    scheduler.configureBounds({0.0, 0.0}, {1000.0, 1000.0});

    // Create a clustered hotspot in region (1, 1): coordinates [250..500, 250..500]
    std::vector<SpatialEntity> entities;
    for (int i = 0; i < 200; ++i) {
        SpatialEntity e;
        e.id = i;
        if (i < 150) { // 75% in hotspot
            e.position = {300.0 + (i % 10) * 15.0, 300.0 + (i / 10) * 10.0};
        } else { // 25% scattered
            e.position = {static_cast<double>((i * 37) % 1000), static_cast<double>((i * 47) % 1000)};
        }
        entities.push_back(e);
    }

    scheduler.evaluateWorkload(entities);

    // 1. Static uniform assignment
    scheduler.partitionStaticUniform();
    double static_imbalance = scheduler.getLoadImbalance();

    // 2. Congestion-Aware Adaptive assignment
    scheduler.partitionWorkload();
    double adaptive_imbalance = scheduler.getLoadImbalance();

    // Adaptive scheduling must significantly reduce load imbalance factor
    EXPECT_LT(adaptive_imbalance, static_imbalance);
    EXPECT_GT(static_imbalance, 0.5); // Static has severe imbalance under hotspot
}

TEST(BenchmarkSuiteExecutionAndExport) {
    BenchmarkSuite suite;
    suite.runSIMDBenchmark(5000, 2);
    suite.runSpatialHashBenchmark({100, 300});
    EXPECT_GT(suite.getEntries().size(), 0);

    bool exported = suite.exportToCSV("test_benchmark_export.csv");
    EXPECT_TRUE(exported);
}

TEST(AdaptiveSignalActuatedSwitching) {
    AdaptiveSignalManager mgr;
    mgr.addSignal(1, {100.0, 100.0});
    auto* sig = mgr.getSignalMutable(1);
    ASSERT_TRUE(sig != nullptr);

    EXPECT_EQ(sig->current_phase, SignalPhase::NORTH_SOUTH_GREEN);

    // Fixed time mode: does not switch after 5 seconds if fixed_green is 15s
    sig->mode = SignalControlMode::FIXED_TIME;
    sig->update(5.0);
    EXPECT_EQ(sig->current_phase, SignalPhase::NORTH_SOUTH_GREEN);

    // Switch to Actuated Adaptive mode: cross queue of 8 vehicles triggers switch past min_green
    sig->mode = SignalControlMode::ACTUATED_ADAPTIVE;
    sig->time_in_phase = 7.0; // past min_green (6.0s)
    sig->queue_ns = 1;
    sig->queue_ew = 8;
    sig->update(0.1);
    EXPECT_EQ(sig->current_phase, SignalPhase::NORTH_SOUTH_YELLOW);
}

TEST(WebsterSignalSplitFollowsApproachDemand) {
    AdaptiveSignalManager manager;
    manager.addSignal(7, {0.0, 0.0});
    auto* signal = manager.getSignalMutable(7);
    ASSERT_TRUE(signal != nullptr);
    signal->queue_ns = 12;
    signal->queue_ew = 3;
    manager.updateWebsterTimings();
    EXPECT_GT(signal->webster_green_ns, signal->webster_green_ew);
    EXPECT_GT(signal->webster_green_ew, 0.0);
}

TEST(MaxPressureExtendsGreenToConfiguredCap) {
    IntersectionSignal signal;
    signal.mode = SignalControlMode::MAX_PRESSURE;
    signal.queue_ns = 12;
    signal.queue_ew = 2;
    signal.webster_green_ns = 6.0;
    signal.update(8.0);
    EXPECT_EQ(signal.current_phase, SignalPhase::NORTH_SOUTH_GREEN);
    signal.update(38.0);
    EXPECT_EQ(signal.current_phase, SignalPhase::NORTH_SOUTH_YELLOW);
}

TEST(EmergencyDetectionUsesSirenFlag) {
    AdaptiveSignalManager manager;
    manager.addSignal(1, {0.0, 0.0});
    SpatialEntity bus;
    bus.position = {2.0, 0.0};
    bus.speed = 8.0;
    bus.length = 12.0;
    manager.updateQueues({bus});
    EXPECT_FALSE(manager.getSignal(1)->emergency_approaching_ew);
    bus.is_emergency = true;
    manager.updateQueues({bus});
    EXPECT_TRUE(manager.getSignal(1)->emergency_approaching_ew);
}

TEST(ScenarioManagerDispatchesRoutedEmergencyVehicle) {
    ScenarioManager manager;
    manager.spawnEmergencyVehicle({0.0, 0.0}, {900.0, 900.0});
    EXPECT_EQ(manager.getDispatchedEmergencyVehicles().size(), 1u);
    EXPECT_TRUE(manager.getDispatchedEmergencyVehicles()[0].profile.is_emergency);
    const auto vehicles = manager.generateScenarioVehicles(3);
    EXPECT_EQ(vehicles.size(), 4u);
    EXPECT_TRUE(vehicles.back().profile.siren_active);
}

TEST(ScenarioManagerComparativeStudy) {
    ScenarioManager mgr;
    auto [rep_base, rep_opt] = mgr.runComparativeStudy(ScenarioType::ADAPTIVE_SIGNAL_STUDY, 200, 20, 0.1);

    EXPECT_GT(rep_base.total_vehicles, 0);
    EXPECT_GT(rep_opt.total_vehicles, 0);
    EXPECT_EQ(rep_base.simulated_duration_s, 2.0);
}

