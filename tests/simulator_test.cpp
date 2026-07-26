#include "test_helpers.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>

TEST(Simulator, MatchesAnalyticFreeFall) {
    auto scenario = prometheus::test::scenario();
    scenario.gravity = 9.80665;
    scenario.initial_position = {2.0, -3.0, 100.0};
    scenario.initial_velocity = {1.0, 2.0, -4.0};
    prometheus::sim::Simulator simulator(scenario);
    prometheus::test::run(simulator);
    const double time = 1.0;
    const prometheus::sim::Vector3 expected_position = scenario.initial_position + scenario.initial_velocity * time
                                                          + prometheus::sim::Vector3{0.0, 0.0, -0.5 * scenario.gravity}
                                                                * time * time;
    const prometheus::sim::Vector3 expected_velocity = scenario.initial_velocity
                                                        + prometheus::sim::Vector3{0.0, 0.0, -scenario.gravity} * time;
    EXPECT_TRUE(simulator.state().position.isApprox(expected_position, 1e-10));
    EXPECT_TRUE(simulator.state().velocity.isApprox(expected_velocity, 1e-10));
}

TEST(Simulator, MatchesConstantThrustTranslation) {
    auto scenario = prometheus::test::scenario();
    scenario.initial_position = {0.0, 0.0, 100.0};
    scenario.dry_mass = 1000.0;
    scenario.propellant_mass = 100.0;
    scenario.engine_max_thrust = 1100.0;
    scenario.engine_specific_impulse = 1e9;
    scenario.command_throttle = 1.0;
    prometheus::sim::Simulator simulator(scenario);
    prometheus::test::run(simulator);
    EXPECT_NEAR(simulator.state().velocity.z(), 1.0, 1e-9);
    EXPECT_NEAR(simulator.state().position.z(), 100.5, 1e-9);
    EXPECT_LT(simulator.state().propellant_mass, scenario.propellant_mass);
}

TEST(Simulator, InterpolatesTouchdownAndReportsTerminalState) {
    auto scenario = prometheus::test::scenario();
    scenario.step_ns = 10'000'000;
    scenario.duration_ns = 2'000'000'000;
    scenario.gravity = 10.0;
    scenario.initial_position = {0.5, -0.25, 1.0};
    scenario.terminal_horizontal_position_limit = 2.0;
    scenario.terminal_vertical_speed_limit = 5.0;
    prometheus::sim::Simulator simulator(scenario);
    prometheus::test::run(simulator);
    const auto result = simulator.result();
    EXPECT_TRUE(result.terminal.touchdown);
    EXPECT_DOUBLE_EQ(result.terminal.position.z(), 0.0);
    EXPECT_NEAR(static_cast<double>(result.terminal.time_ns) * 1e-9, std::sqrt(0.2), 1e-4);
    EXPECT_NEAR(result.terminal.velocity.z(), -std::sqrt(20.0), 0.02);
    EXPECT_DOUBLE_EQ(result.terminal.fuel_reserve, 1.0);
    EXPECT_TRUE(result.terminal.constraints_satisfied);
}

TEST(Simulator, ReportsEveryTerminalConstraintViolation) {
    auto scenario = prometheus::test::scenario();
    scenario.initial_position = {3.0, 0.0, 0.0};
    scenario.initial_velocity = {2.0, 0.0, -3.0};
    scenario.initial_attitude = prometheus::sim::Quaternion(Eigen::AngleAxisd(0.2, prometheus::sim::Vector3::UnitX()));
    scenario.initial_angular_velocity = {0.2, 0.0, 0.0};
    prometheus::sim::Simulator simulator(scenario);
    const auto report = simulator.result().terminal;
    EXPECT_FALSE(report.constraints_satisfied);
    EXPECT_NE(std::find(report.violations.begin(), report.violations.end(), "horizontal_position"),
              report.violations.end());
    EXPECT_NE(std::find(report.violations.begin(), report.violations.end(), "horizontal_speed"),
              report.violations.end());
    EXPECT_NE(std::find(report.violations.begin(), report.violations.end(), "vertical_speed"),
              report.violations.end());
    EXPECT_NE(std::find(report.violations.begin(), report.violations.end(), "tilt"), report.violations.end());
    EXPECT_NE(std::find(report.violations.begin(), report.violations.end(), "body_rate"), report.violations.end());
}

TEST(Simulator, RepeatsCanonicalHashAndChangesWithSeed) {
    auto scenario = prometheus::test::scenario();
    scenario.duration_ns = 200'000'000;
    scenario.command_throttle = 0.5;
    scenario.engine_thrust_uncertainty = 0.1;
    prometheus::sim::Simulator first(scenario);
    prometheus::sim::Simulator second(scenario);
    prometheus::test::run(first);
    prometheus::test::run(second);
    EXPECT_EQ(first.result().telemetry_hash, second.result().telemetry_hash);
    scenario.seed += 1;
    prometheus::sim::Simulator changed(scenario);
    prometheus::test::run(changed);
    EXPECT_NE(first.result().telemetry_hash, changed.result().telemetry_hash);
}

TEST(Simulator, PartialEngineFailureCreatesRotationalMotion) {
    auto scenario = prometheus::test::scenario();
    scenario.duration_ns = 50'000'000;
    scenario.engine_count = 2;
    scenario.engine_mount_radius = 1.0;
    scenario.engine_failure_index = 1;
    scenario.engine_failure_time_ns = 0;
    scenario.engine_failure_scale = 0.0;
    scenario.command_throttle = 1.0;
    prometheus::sim::Simulator simulator(scenario);
    prometheus::test::run(simulator);
    EXPECT_GT(simulator.state().angular_velocity.norm(), 0.0);
}

TEST(Simulator, AggregatesTimedInjectedFaults) {
    auto scenario = prometheus::test::scenario();
    scenario.duration_ns = 15'000'000;
    scenario.severe_wind = true;
    scenario.imu.enabled = true;
    scenario.imu.period_ns = scenario.step_ns;
    scenario.imu.bias_step[0] = 0.1;
    scenario.imu.bias_step_time_ns = scenario.step_ns;
    scenario.gnss.enabled = true;
    scenario.gnss.period_ns = scenario.step_ns;
    scenario.gnss.dropout_start_ns = scenario.step_ns;
    scenario.gnss.dropout_end_ns = 2 * scenario.step_ns;
    scenario.gnss.bias_step[0] = 1.0;
    scenario.gnss.bias_step_time_ns = scenario.step_ns;
    scenario.radar_altimeter.enabled = true;
    scenario.radar_altimeter.period_ns = scenario.step_ns;
    scenario.radar_altimeter.freeze_start_ns = scenario.step_ns;
    scenario.radar_altimeter.freeze_end_ns = 2 * scenario.step_ns;
    scenario.engine_failure_index = 0;
    scenario.engine_failure_time_ns = scenario.step_ns;
    scenario.engine_failure_scale = 0.5;
    scenario.engine_gimbal_degradation_time_ns = scenario.step_ns;
    scenario.engine_gimbal_degradation_scale = 0.5;
    scenario.guidance_timeout_start_ns = scenario.step_ns;
    scenario.guidance_timeout_end_ns = 2 * scenario.step_ns;
    prometheus::sim::Simulator simulator(scenario);
    prometheus::test::run(simulator);
    const auto result = simulator.result();
    const std::uint32_t expected = static_cast<std::uint32_t>(prometheus::sim::InjectedFault::severe_wind)
                                   | static_cast<std::uint32_t>(prometheus::sim::InjectedFault::gnss_dropout)
                                   | static_cast<std::uint32_t>(prometheus::sim::InjectedFault::gnss_bias_step)
                                   | static_cast<std::uint32_t>(prometheus::sim::InjectedFault::radar_altimeter_freeze)
                                   | static_cast<std::uint32_t>(prometheus::sim::InjectedFault::imu_bias_step)
                                   | static_cast<std::uint32_t>(prometheus::sim::InjectedFault::partial_thrust_loss)
                                   | static_cast<std::uint32_t>(prometheus::sim::InjectedFault::gimbal_degradation)
                                   | static_cast<std::uint32_t>(prometheus::sim::InjectedFault::guidance_timeout);
    EXPECT_EQ(result.injected_fault_mask, expected);
}

TEST(Simulator, ClassifiesDisabledEngineSeparately) {
    auto scenario = prometheus::test::scenario();
    scenario.duration_ns = 15'000'000;
    scenario.engine_failure_index = 0;
    scenario.engine_failure_time_ns = scenario.step_ns;
    scenario.engine_failure_scale = 0.0;
    prometheus::sim::Simulator simulator(scenario);
    prometheus::test::run(simulator);
    const auto result = simulator.result();
    const auto disabled = static_cast<std::uint32_t>(prometheus::sim::InjectedFault::disabled_engine);
    const auto partial = static_cast<std::uint32_t>(prometheus::sim::InjectedFault::partial_thrust_loss);
    EXPECT_EQ(result.injected_fault_mask & disabled, disabled);
    EXPECT_EQ(result.injected_fault_mask & partial, 0U);
}

TEST(Simulator, ReportsGimbalDegradationTrackingError) {
    auto scenario = prometheus::test::scenario();
    scenario.duration_ns = 15'000'000;
    scenario.command_throttle = 1.0;
    scenario.command_gimbal = {0.1, -0.1};
    scenario.engine_gimbal_degradation_time_ns = 0;
    scenario.engine_gimbal_degradation_scale = 0.1;
    prometheus::sim::Simulator simulator(scenario);
    prometheus::test::run(simulator);
    EXPECT_GT(simulator.result().maximum_gimbal_tracking_error_rad, 0.1);
}

TEST(Simulator, QuaternionRemainsNormalized) {
    auto scenario = prometheus::test::scenario();
    scenario.initial_angular_velocity = {0.3, -0.2, 0.1};
    scenario.terminal_body_rate_limit = 1.0;
    prometheus::sim::Simulator simulator(scenario);
    prometheus::test::run(simulator);
    EXPECT_NEAR(simulator.state().attitude.norm(), 1.0, 1e-15);
}
