#include "test_helpers.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <numbers>
#include <stdexcept>

namespace {

double rotation_error(prometheus::sim::TimeNs step_ns) {
    auto scenario = prometheus::test::scenario();
    scenario.step_ns = step_ns;
    scenario.duration_ns = 1'000'000'000;
    scenario.initial_angular_velocity = {0.0, 0.0, 1.0};
    scenario.terminal_body_rate_limit = 2.0;
    prometheus::sim::Simulator simulator(scenario);
    prometheus::test::run(simulator);
    const prometheus::sim::Quaternion expected(Eigen::AngleAxisd(1.0, prometheus::sim::Vector3::UnitZ()));
    return expected.angularDistance(simulator.state().attitude);
}

}

TEST(Math, QuaternionIdentityInverseCompositionAndRotation) {
    using prometheus::sim::Quaternion;
    using prometheus::sim::Vector3;
    const Quaternion first(Eigen::AngleAxisd(0.3, Vector3::UnitX()));
    const Quaternion second(Eigen::AngleAxisd(-0.2, Vector3::UnitY()));
    const Vector3 value{1.0, 2.0, 3.0};
    EXPECT_TRUE((Quaternion::Identity() * value).isApprox(value, 1e-15));
    EXPECT_TRUE((first.inverse() * (first * value)).isApprox(value, 1e-14));
    EXPECT_TRUE(((first * second) * value).isApprox(first * (second * value), 1e-14));
    const Quaternion quarter_turn(Eigen::AngleAxisd(std::numbers::pi / 2.0, Vector3::UnitZ()));
    EXPECT_TRUE((quarter_turn * Vector3::UnitX()).isApprox(Vector3::UnitY(), 1e-14));
}

TEST(Math, MassPropertiesInterpolateAndTrackInertiaRate) {
    const auto scenario = prometheus::test::scenario();
    const auto dry = prometheus::sim::mass_properties(scenario, 0.0);
    const auto wet = prometheus::sim::mass_properties(scenario, scenario.propellant_mass);
    const auto half = prometheus::sim::mass_properties(scenario, scenario.propellant_mass * 0.5, -2.0);
    EXPECT_DOUBLE_EQ(dry.mass, scenario.dry_mass);
    EXPECT_TRUE(dry.center_of_mass.isApprox(scenario.dry_com));
    EXPECT_TRUE(dry.inertia.diagonal().isApprox(scenario.dry_inertia));
    EXPECT_DOUBLE_EQ(wet.mass, scenario.dry_mass + scenario.propellant_mass);
    EXPECT_TRUE(wet.center_of_mass.isApprox(scenario.wet_com));
    EXPECT_TRUE(half.center_of_mass.isApprox((scenario.dry_com + scenario.wet_com) * 0.5));
    const auto expected_rate = (scenario.wet_inertia - scenario.dry_inertia) * (-2.0 / scenario.propellant_mass);
    EXPECT_TRUE(half.inertia_rate.diagonal().isApprox(expected_rate));
}

TEST(Math, Rk4QuaternionPropagationHasFourthOrderConvergence) {
    const double coarse = rotation_error(200'000'000);
    const double medium = rotation_error(100'000'000);
    const double fine = rotation_error(50'000'000);
    EXPECT_GT(coarse, medium);
    EXPECT_GT(medium, fine);
    EXPECT_GT(std::log2(coarse / medium), 3.8);
    EXPECT_GT(std::log2(medium / fine), 3.8);
}

TEST(Scenario, LoadsCompleteVersionedFile) {
    const auto scenario = prometheus::sim::load_scenario(std::filesystem::path("scenarios") / "deterministic.scn");
    EXPECT_EQ(scenario.schema_version, 1U);
    EXPECT_EQ(scenario.name, "deterministic_v1");
    EXPECT_EQ(scenario.engine_count, 2U);
    EXPECT_EQ(scenario.engine_failure_index, 1);
    EXPECT_EQ(scenario.engine_failure_time_ns % scenario.step_ns, 0);
}

TEST(Scenario, LoadsIndependentSensorConfiguration) {
    const auto scenario = prometheus::sim::load_scenario(std::filesystem::path("scenarios") / "navigation.scn");
    EXPECT_TRUE(scenario.imu.enabled);
    EXPECT_TRUE(scenario.gnss.enabled);
    EXPECT_TRUE(scenario.barometer.enabled);
    EXPECT_TRUE(scenario.radar_altimeter.enabled);
    EXPECT_EQ(scenario.imu.period_ns, 5'000'000);
    EXPECT_EQ(scenario.gnss.period_ns, 100'000'000);
    EXPECT_EQ(scenario.barometer.latency_ns, 20'000'000);
    EXPECT_EQ(scenario.radar_altimeter.latency_ns, 10'000'000);
    EXPECT_DOUBLE_EQ(scenario.gnss.noise_std[3], 0.03);
    EXPECT_DOUBLE_EQ(scenario.radar_altimeter.quantization[0], 0.005);
}

TEST(Scenario, RejectsInvalidSensorConfiguration) {
    auto scenario = prometheus::test::scenario();
    scenario.imu.enabled = true;
    scenario.imu.period_ns = 1;
    EXPECT_THROW(prometheus::sim::validate_scenario(scenario), std::invalid_argument);
    scenario.imu.period_ns = scenario.step_ns;
    scenario.imu.latency_ns = 1;
    EXPECT_THROW(prometheus::sim::validate_scenario(scenario), std::invalid_argument);
    scenario.imu.latency_ns = 0;
    scenario.imu.noise_std[0] = -1.0;
    EXPECT_THROW(prometheus::sim::validate_scenario(scenario), std::invalid_argument);
    scenario.imu.noise_std[0] = 0.0;
    scenario.imu.dropout_start_ns = scenario.step_ns;
    scenario.imu.dropout_end_ns = scenario.step_ns;
    EXPECT_THROW(prometheus::sim::validate_scenario(scenario), std::invalid_argument);
    scenario.imu.dropout_start_ns = -1;
    scenario.imu.dropout_end_ns = -1;
    scenario.imu.timestamp_offset_ns = scenario.duration_ns + 1;
    EXPECT_THROW(prometheus::sim::validate_scenario(scenario), std::invalid_argument);
    scenario.imu.timestamp_offset_ns = 0;
    scenario.imu.bias_step[0] = 0.1;
    EXPECT_THROW(prometheus::sim::validate_scenario(scenario), std::invalid_argument);
    scenario.imu.bias_step_time_ns = scenario.step_ns;
    EXPECT_NO_THROW(prometheus::sim::validate_scenario(scenario));
}

TEST(Scenario, RejectsInvalidTimingMassQuaternionAndFailure) {
    auto scenario = prometheus::test::scenario();
    scenario.duration_ns += 1;
    EXPECT_THROW(prometheus::sim::validate_scenario(scenario), std::invalid_argument);
    scenario = prometheus::test::scenario();
    scenario.dry_mass = 0.0;
    EXPECT_THROW(prometheus::sim::validate_scenario(scenario), std::invalid_argument);
    scenario = prometheus::test::scenario();
    scenario.initial_attitude = {2.0, 0.0, 0.0, 0.0};
    EXPECT_THROW(prometheus::sim::validate_scenario(scenario), std::invalid_argument);
    scenario = prometheus::test::scenario();
    scenario.engine_failure_index = 1;
    EXPECT_THROW(prometheus::sim::validate_scenario(scenario), std::invalid_argument);
    scenario = prometheus::test::scenario();
    scenario.engine_gimbal_degradation_time_ns = scenario.step_ns;
    scenario.engine_gimbal_degradation_scale = 0.5;
    EXPECT_NO_THROW(prometheus::sim::validate_scenario(scenario));
    scenario.engine_gimbal_degradation_scale = 1.0;
    EXPECT_THROW(prometheus::sim::validate_scenario(scenario), std::invalid_argument);
    scenario = prometheus::test::scenario();
    scenario.guidance_timeout_start_ns = scenario.step_ns;
    scenario.guidance_timeout_end_ns = 3 * scenario.step_ns;
    EXPECT_NO_THROW(prometheus::sim::validate_scenario(scenario));
    scenario.guidance_timeout_end_ns = scenario.guidance_timeout_start_ns;
    EXPECT_THROW(prometheus::sim::validate_scenario(scenario), std::invalid_argument);
}

TEST(Scenario, BuildsOrderedUniformCommand) {
    auto scenario = prometheus::test::scenario();
    scenario.engine_count = 3;
    scenario.command_throttle = 0.4;
    scenario.command_gimbal = {0.1, -0.05};
    const auto command = prometheus::sim::configured_command(scenario, 9, 15'000'000);
    ASSERT_EQ(command.engines.size(), 3U);
    EXPECT_EQ(command.sequence, 9U);
    EXPECT_EQ(command.valid_until_ns, 20'000'000);
    for (std::size_t index = 0; index < command.engines.size(); ++index) {
        EXPECT_EQ(command.engines[index].engine_id, index);
        EXPECT_TRUE(command.engines[index].ignite);
        EXPECT_DOUBLE_EQ(command.engines[index].throttle, 0.4);
        EXPECT_DOUBLE_EQ(command.engines[index].gimbal_x_rad, 0.1);
        EXPECT_DOUBLE_EQ(command.engines[index].gimbal_y_rad, -0.05);
    }
}
