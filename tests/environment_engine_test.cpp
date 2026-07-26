#include "test_helpers.hpp"

#include <prometheus/sim/engine.hpp>
#include <prometheus/sim/environment.hpp>

#include <gtest/gtest.h>

#include <cmath>

namespace {

prometheus::protocol::ActuatorCommand command(const prometheus::sim::Scenario& scenario, double throttle,
                                               double gimbal_x = 0.0, double gimbal_y = 0.0,
                                               prometheus::sim::TimeNs time_ns = 0) {
    auto value = prometheus::sim::configured_command(scenario, 0, time_ns);
    for (auto& engine : value.engines) {
        engine.ignite = throttle > 0.0;
        engine.throttle = throttle;
        engine.gimbal_x_rad = gimbal_x;
        engine.gimbal_y_rad = gimbal_y;
    }
    return value;
}

}

TEST(Environment, ComputesAtmosphereWindAndDeterministicGusts) {
    auto scenario = prometheus::test::scenario();
    scenario.steady_wind = {1.0, 2.0, 3.0};
    scenario.gust_amplitude = {2.0, 1.0, 0.5};
    scenario.gust_frequency = {0.5, 0.75, 1.0};
    prometheus::sim::Environment first(scenario);
    prometheus::sim::Environment second(scenario);
    EXPECT_DOUBLE_EQ(first.sample(0, 0.0).density, scenario.air_density);
    EXPECT_NEAR(first.sample(0, scenario.scale_height).density, scenario.air_density / std::exp(1.0), 1e-14);
    EXPECT_TRUE(first.sample(123'000'000, 100.0).wind.isApprox(second.sample(123'000'000, 100.0).wind));
    EXPECT_FALSE(first.sample(0, 100.0).wind.isApprox(first.sample(250'000'000, 100.0).wind));
    scenario.seed += 1;
    prometheus::sim::Environment changed(scenario);
    EXPECT_FALSE(first.sample(0, 100.0).wind.isApprox(changed.sample(0, 100.0).wind));
}

TEST(Environment, AerodynamicsProduceDragMomentAndDamping) {
    auto scenario = prometheus::test::scenario();
    scenario.reference_area = 2.0;
    scenario.drag_coefficient = 1.0;
    scenario.air_density = 1.0;
    scenario.center_of_pressure = {0.0, 1.0, 0.0};
    scenario.aero_damping = 0.5;
    prometheus::sim::Environment environment(scenario);
    prometheus::sim::VehicleState state;
    state.position = {0.0, 0.0, 0.0};
    state.velocity = {10.0, 0.0, 0.0};
    state.angular_velocity = {0.0, 0.0, 2.0};
    auto mass = prometheus::sim::mass_properties(scenario, 0.0);
    mass.center_of_mass.setZero();
    const auto wrench = environment.aerodynamics(state, mass, environment.sample(0, 0.0));
    const prometheus::sim::Vector3 expected_force{-100.0, 0.0, 0.0};
    EXPECT_TRUE(wrench.force.isApprox(expected_force, 1e-12));
    EXPECT_DOUBLE_EQ(wrench.moment.x(), 0.0);
    EXPECT_DOUBLE_EQ(wrench.moment.y(), 0.0);
    EXPECT_NEAR(wrench.moment.z(), 90.0, 1e-12);
    state.velocity.setZero();
    EXPECT_TRUE(environment.aerodynamics(state, mass, environment.sample(0, 0.0)).force.isZero());
}

TEST(Engine, EnforcesIgnitionDelayLimitsLagAndSlew) {
    auto scenario = prometheus::test::scenario();
    scenario.engine_ignition_delay_ns = 10'000'000;
    scenario.engine_min_throttle = 0.2;
    scenario.engine_throttle_slew = 1000.0;
    scenario.engine_gimbal_slew = 1000.0;
    prometheus::sim::EngineCluster cluster(scenario);
    EXPECT_DOUBLE_EQ(cluster.update(0, 0.005, 10.0, command(scenario, 1.0, 0.2, -0.2)).forces[0].norm(), 0.0);
    EXPECT_DOUBLE_EQ(cluster.update(5'000'000, 0.005, 10.0,
                                    command(scenario, 1.0, 0.2, -0.2, 5'000'000)).forces[0].norm(), 0.0);
    const auto output = cluster.update(10'000'000, 0.005, 10.0,
                                       command(scenario, 1.5, 0.2, -0.2, 10'000'000));
    EXPECT_NEAR(output.forces[0].norm(), scenario.engine_max_thrust, 1e-10);
    EXPECT_TRUE(output.acknowledgement.engines[0].saturated);
    EXPECT_NEAR(output.acknowledgement.engines[0].gimbal_x_rad, scenario.engine_gimbal_limit, 1e-15);
    EXPECT_NEAR(output.acknowledgement.engines[0].gimbal_y_rad, -scenario.engine_gimbal_limit, 1e-15);
    EXPECT_GT(output.forces[0].x(), 0.0);
    EXPECT_LT(output.forces[0].y(), 0.0);

    scenario.engine_ignition_delay_ns = 0;
    prometheus::sim::EngineCluster minimum_throttle(scenario);
    const auto minimum_output = minimum_throttle.update(0, 0.01, 10.0, command(scenario, 0.1));
    EXPECT_NEAR(minimum_output.acknowledgement.engines[0].throttle, 0.2, 1e-15);
    EXPECT_TRUE(minimum_output.acknowledgement.engines[0].saturated);

    scenario.engine_throttle_time_constant = 1.0;
    scenario.engine_gimbal_time_constant = 1.0;
    scenario.engine_throttle_slew = 0.1;
    scenario.engine_gimbal_slew = 10.0;
    prometheus::sim::EngineCluster limited(scenario);
    const auto limited_output = limited.update(0, 0.5, 10.0, command(scenario, 1.0, 0.1, -0.1));
    EXPECT_NEAR(limited_output.acknowledgement.engines[0].throttle, 0.05, 1e-15);
    EXPECT_NEAR(limited_output.acknowledgement.engines[0].gimbal_x_rad, 0.05, 1e-15);
    EXPECT_NEAR(limited_output.acknowledgement.engines[0].gimbal_y_rad, -0.05, 1e-15);
    EXPECT_TRUE(limited_output.acknowledgement.engines[0].saturated);

    auto expired = command(scenario, 1.0);
    expired.valid_until_ns = -1;
    EXPECT_THROW(limited.update(0, 0.5, 10.0, expired), std::invalid_argument);
}

TEST(Engine, AppliesDeterministicUncertaintyFailureMassFlowAndDryShutdown) {
    auto scenario = prometheus::test::scenario();
    scenario.engine_count = 2;
    scenario.engine_mount_radius = 1.0;
    scenario.engine_thrust_uncertainty = 0.1;
    scenario.engine_failure_index = 1;
    scenario.engine_failure_time_ns = 0;
    scenario.engine_failure_scale = 0.25;
    prometheus::sim::EngineCluster first(scenario);
    prometheus::sim::EngineCluster second(scenario);
    const auto first_output = first.update(0, 0.01, 10.0, command(scenario, 1.0));
    const auto second_output = second.update(0, 0.01, 10.0, command(scenario, 1.0));
    EXPECT_TRUE(first_output.forces[0].isApprox(second_output.forces[0]));
    EXPECT_TRUE(first_output.forces[1].isApprox(second_output.forces[1]));
    EXPECT_NE(first_output.forces[0].norm(), first_output.forces[1].norm());
    EXPECT_GT(first_output.mass_flow, 0.0);
    EXPECT_FALSE(first_output.acknowledgement.engines[1].faulted);
    auto disabled_scenario = scenario;
    disabled_scenario.engine_failure_scale = 0.0;
    prometheus::sim::EngineCluster disabled(disabled_scenario);
    const auto disabled_output = disabled.update(0, 0.01, 10.0, command(disabled_scenario, 1.0));
    EXPECT_DOUBLE_EQ(disabled_output.forces[1].norm(), 0.0);
    EXPECT_TRUE(disabled_output.acknowledgement.engines[1].faulted);
    const auto dry = first.update(5'000'000, 0.005, 0.0, command(scenario, 1.0, 0.0, 0.0, 5'000'000));
    EXPECT_DOUBLE_EQ(dry.forces[0].norm(), 0.0);
    EXPECT_DOUBLE_EQ(dry.forces[1].norm(), 0.0);
    EXPECT_TRUE(dry.acknowledgement.engines[0].faulted);
}

TEST(Engine, AppliesTimedGimbalDegradation) {
    auto scenario = prometheus::test::scenario();
    scenario.engine_gimbal_limit = 0.2;
    scenario.engine_gimbal_slew = 1.0;
    scenario.engine_gimbal_degradation_time_ns = scenario.step_ns;
    scenario.engine_gimbal_degradation_scale = 0.25;
    prometheus::sim::EngineCluster cluster(scenario);
    cluster.update(0, 0.005, 10.0, command(scenario, 1.0));
    const auto output = cluster.update(scenario.step_ns, 0.005, 10.0,
                                       command(scenario, 1.0, 0.2, 0.0, scenario.step_ns));
    EXPECT_NEAR(output.acknowledgement.engines[0].gimbal_x_rad, 0.00125, 1e-15);
    EXPECT_TRUE(output.acknowledgement.engines[0].saturated);
}
