#include "test_helpers.hpp"

#include <prometheus/navigation/filter.hpp>
#include <prometheus/sim/scenario.hpp>
#include <prometheus/sim/simulator.hpp>

#include <gtest/gtest.h>

#include <Eigen/Eigenvalues>
#include <Eigen/Cholesky>

#include <array>
#include <cstddef>

namespace {

using prometheus::navigation::NavigationConfig;
using prometheus::navigation::NavigationFilter;
using prometheus::navigation::NominalState;
using prometheus::navigation::Quaternion;
using prometheus::navigation::Vector3;
using prometheus::navigation::Vector15;
using prometheus::protocol::SensorEnvelope;
using prometheus::protocol::SensorKind;
using prometheus::protocol::TimeNs;

NavigationConfig navigation_config() {
    NavigationConfig config;
    config.freeze_sample_limit = 0;
    config.initial_standard_deviation.setConstant(0.2);
    return config;
}

SensorEnvelope measurement(SensorKind kind, TimeNs time_ns, const std::array<double, 6>& values) {
    SensorEnvelope result;
    result.sequence = static_cast<prometheus::protocol::Sequence>(time_ns / 5'000'000);
    result.sample_time_ns = time_ns;
    result.publish_time_ns = time_ns;
    result.kind = kind;
    result.values = values;
    return result;
}

SensorEnvelope imu(TimeNs time_ns, const Vector3& specific_force, const Vector3& angular_rate) {
    return measurement(SensorKind::imu, time_ns,
                       {specific_force.x(), specific_force.y(), specific_force.z(),
                        angular_rate.x(), angular_rate.y(), angular_rate.z()});
}

SensorEnvelope gnss(TimeNs time_ns, const Vector3& position, const Vector3& velocity) {
    return measurement(SensorKind::gnss, time_ns,
                       {position.x(), position.y(), position.z(), velocity.x(), velocity.y(), velocity.z()});
}

SensorEnvelope altitude(SensorKind kind, TimeNs time_ns, double value) {
    return measurement(kind, time_ns, {value, 0.0, 0.0, 0.0, 0.0, 0.0});
}

NominalState injected(NominalState state, const Vector15& error) {
    state.position += error.segment<3>(0);
    state.velocity += error.segment<3>(3);
    state.attitude *= prometheus::navigation::quaternion_exp(error.segment<3>(6));
    state.attitude.normalize();
    state.accelerometer_bias += error.segment<3>(9);
    state.gyroscope_bias += error.segment<3>(12);
    return state;
}

Vector3 rotation_vector(Quaternion attitude) {
    attitude.normalize();
    if (attitude.w() < 0.0) {
        attitude.coeffs() *= -1.0;
    }
    const double sine = attitude.vec().norm();
    if (sine < 1e-14) {
        return 2.0 * attitude.vec();
    }
    return 2.0 * std::atan2(sine, attitude.w()) * attitude.vec() / sine;
}

Vector15 error_state(const NominalState& reference, const NominalState& value) {
    Vector15 error;
    error.segment<3>(0) = value.position - reference.position;
    error.segment<3>(3) = value.velocity - reference.velocity;
    error.segment<3>(6) = rotation_vector(reference.attitude.conjugate() * value.attitude);
    error.segment<3>(9) = value.accelerometer_bias - reference.accelerometer_bias;
    error.segment<3>(12) = value.gyroscope_bias - reference.gyroscope_bias;
    return error;
}

NominalState propagated(NominalState state, const Vector3& measured_acceleration,
                        const Vector3& measured_angular_rate, double gravity, double dt) {
    const Vector3 specific_force = measured_acceleration - state.accelerometer_bias;
    const Vector3 angular_rate = measured_angular_rate - state.gyroscope_bias;
    const Quaternion midpoint = state.attitude * prometheus::navigation::quaternion_exp(0.5 * angular_rate * dt);
    const Vector3 acceleration = midpoint * specific_force + Vector3{0.0, 0.0, -gravity};
    state.position += state.velocity * dt + 0.5 * acceleration * dt * dt;
    state.velocity += acceleration * dt;
    state.attitude *= prometheus::navigation::quaternion_exp(angular_rate * dt);
    state.attitude.normalize();
    return state;
}

}

TEST(Navigation, StationaryImuPropagationPreservesState) {
    auto config = navigation_config();
    config.initial_position = {2.0, -3.0, 7.0};
    config.accelerometer_noise_density.setZero();
    config.gyroscope_noise_density.setZero();
    config.accelerometer_bias_walk.setZero();
    config.gyroscope_bias_walk.setZero();
    NavigationFilter filter(config);
    const Vector3 gravity{0.0, 0.0, config.gravity};

    for (TimeNs time_ns = 0; time_ns <= 1'000'000'000; time_ns += 5'000'000) {
        EXPECT_TRUE(filter.process(imu(time_ns, gravity, Vector3::Zero())));
    }

    EXPECT_TRUE(filter.state().position.isApprox(config.initial_position, 1e-12));
    EXPECT_TRUE(filter.state().velocity.isZero(1e-12));
    EXPECT_LT(filter.state().attitude.angularDistance(Quaternion::Identity()), 1e-12);
    EXPECT_EQ(filter.state().time_ns, 1'000'000'000);
}

TEST(Navigation, ConstantRateImuPropagationMatchesQuaternion) {
    auto config = navigation_config();
    config.accelerometer_noise_density.setZero();
    config.gyroscope_noise_density.setZero();
    config.accelerometer_bias_walk.setZero();
    config.gyroscope_bias_walk.setZero();
    NavigationFilter filter(config);
    const Vector3 gravity{0.0, 0.0, config.gravity};
    const Vector3 angular_rate{0.0, 0.0, 0.1};

    for (TimeNs time_ns = 0; time_ns <= 1'000'000'000; time_ns += 5'000'000) {
        EXPECT_TRUE(filter.process(imu(time_ns, gravity, angular_rate)));
    }

    const Quaternion expected(Eigen::AngleAxisd(0.1, Vector3::UnitZ()));
    EXPECT_LT(filter.state().attitude.angularDistance(expected), 1e-12);
    EXPECT_TRUE(filter.state().position.isZero(1e-12));
    EXPECT_TRUE(filter.state().velocity.isZero(1e-12));
}

TEST(Navigation, AsynchronousAidingReportsAcceptedAndRejectedInnovations) {
    auto config = navigation_config();
    config.gnss_standard_deviation.setConstant(0.1);
    config.barometer_standard_deviation = 0.1;
    config.radar_altimeter_standard_deviation = 0.1;
    NavigationFilter filter(config);
    const Vector3 zero = Vector3::Zero();

    ASSERT_TRUE(filter.process(imu(0, {0.0, 0.0, config.gravity}, zero)));
    EXPECT_TRUE(filter.process(gnss(100'000'000, zero, zero)));
    EXPECT_TRUE(filter.process(altitude(SensorKind::barometer, 40'000'000, 0.0)));
    EXPECT_TRUE(filter.process(altitude(SensorKind::radar_altimeter, 20'000'000, 0.0)));
    EXPECT_EQ(filter.mode(), prometheus::protocol::NavigationMode::nominal);
    EXPECT_EQ(filter.innovations()[1].size, 6U);
    EXPECT_TRUE(filter.innovations()[1].accepted);
    EXPECT_EQ(filter.innovations()[2].size, 1U);
    EXPECT_TRUE(filter.innovations()[2].accepted);
    EXPECT_EQ(filter.innovations()[3].size, 1U);
    EXPECT_TRUE(filter.innovations()[3].accepted);

    const auto state = filter.state();
    const auto covariance = filter.covariance();
    EXPECT_FALSE(filter.process(gnss(200'000'000, Vector3::Constant(1000.0), Vector3::Constant(1000.0))));
    EXPECT_FALSE(filter.innovations()[1].accepted);
    EXPECT_GT(filter.innovations()[1].nis, config.gnss_nis_gate);
    EXPECT_TRUE(filter.state().position.isApprox(state.position, 0.0));
    EXPECT_TRUE(filter.state().velocity.isApprox(state.velocity, 0.0));
    EXPECT_TRUE(filter.covariance().isApprox(covariance, 0.0));
    EXPECT_EQ(filter.mode(), prometheus::protocol::NavigationMode::altitude_aided);

    EXPECT_FALSE(filter.process(altitude(SensorKind::radar_altimeter, 60'000'000, 1000.0)));
    EXPECT_FALSE(filter.innovations()[3].accepted);
    EXPECT_GT(filter.innovations()[3].nis, config.radar_altimeter_nis_gate);
    const auto telemetry = filter.telemetry(1, 200'000'000);
    EXPECT_EQ(telemetry.diagnostics[1].health, prometheus::protocol::SensorHealth::degraded);
    EXPECT_EQ(telemetry.diagnostics[3].health, prometheus::protocol::SensorHealth::degraded);
}

TEST(Navigation, CovarianceRemainsSymmetricPositiveSemidefinite) {
    auto config = navigation_config();
    config.initial_standard_deviation.setConstant(0.5);
    NavigationFilter filter(config);

    for (std::size_t tick = 0; tick <= 400; ++tick) {
        const TimeNs time_ns = static_cast<TimeNs>(tick) * 5'000'000;
        ASSERT_TRUE(filter.process(imu(time_ns, {0.0, 0.0, config.gravity}, {0.0, 0.0, 0.001})));
        const auto state = filter.state();
        if (tick % 20 == 0) {
            ASSERT_TRUE(filter.process(gnss(time_ns, state.position, state.velocity)));
        }
        if (tick % 8 == 0) {
            ASSERT_TRUE(filter.process(altitude(SensorKind::barometer, time_ns, state.position.z())));
        }
        if (tick % 4 == 0) {
            ASSERT_TRUE(filter.process(altitude(SensorKind::radar_altimeter, time_ns, state.position.z())));
        }
        filter.tick(time_ns);
    }

    const auto covariance = filter.covariance();
    EXPECT_LT((covariance - covariance.transpose()).cwiseAbs().maxCoeff(), 1e-12);
    EXPECT_TRUE(covariance.array().isFinite().all());
    EXPECT_TRUE((covariance.diagonal().array() > 0.0).all());
    const Eigen::SelfAdjointEigenSolver<prometheus::navigation::Matrix15> eigenvalues(covariance);
    ASSERT_EQ(eigenvalues.info(), Eigen::Success);
    EXPECT_GE(eigenvalues.eigenvalues().minCoeff(), -1e-12);
    EXPECT_NEAR(filter.state().attitude.norm(), 1.0, 1e-14);
}

TEST(Navigation, SensorTimeoutsSelectDegradedModes) {
    auto config = navigation_config();
    config.imu_timeout_ns = 30'000'000;
    config.gnss_timeout_ns = 30'000'000;
    config.barometer_timeout_ns = 30'000'000;
    config.radar_altimeter_timeout_ns = 30'000'000;
    NavigationFilter filter(config);
    const Vector3 zero = Vector3::Zero();
    const Vector3 gravity{0.0, 0.0, config.gravity};

    ASSERT_TRUE(filter.process(imu(0, gravity, zero)));
    ASSERT_TRUE(filter.process(gnss(0, zero, zero)));
    ASSERT_TRUE(filter.process(altitude(SensorKind::barometer, 0, 0.0)));
    ASSERT_TRUE(filter.process(altitude(SensorKind::radar_altimeter, 0, 0.0)));
    EXPECT_EQ(filter.mode(), prometheus::protocol::NavigationMode::nominal);

    ASSERT_TRUE(filter.process(imu(30'000'000, gravity, zero)));
    ASSERT_TRUE(filter.process(altitude(SensorKind::barometer, 30'000'000, 0.0)));
    filter.tick(31'000'000);
    EXPECT_EQ(filter.mode(), prometheus::protocol::NavigationMode::altitude_aided);
    auto telemetry = filter.telemetry(1, 31'000'000);
    EXPECT_EQ(telemetry.diagnostics[1].health, prometheus::protocol::SensorHealth::failed);
    EXPECT_EQ(telemetry.diagnostics[3].health, prometheus::protocol::SensorHealth::failed);

    ASSERT_TRUE(filter.process(imu(60'000'000, gravity, zero)));
    filter.tick(61'000'000);
    EXPECT_EQ(filter.mode(), prometheus::protocol::NavigationMode::inertial_only);
    EXPECT_TRUE(filter.valid());

    filter.tick(91'000'000);
    EXPECT_EQ(filter.mode(), prometheus::protocol::NavigationMode::invalid);
    EXPECT_FALSE(filter.valid());
}

TEST(Navigation, JacobiansContainExpectedErrorStateBlocks) {
    prometheus::navigation::NominalState state;
    state.attitude = Quaternion(Eigen::AngleAxisd(0.3, Vector3{1.0, -2.0, 0.5}.normalized()));
    const Vector3 specific_force{0.4, -0.7, 9.5};
    const Vector3 angular_rate{0.03, -0.02, 0.01};
    const auto jacobian = prometheus::navigation::continuous_dynamics_jacobian(state, specific_force,
                                                                               angular_rate);
    prometheus::navigation::Matrix15 expected = prometheus::navigation::Matrix15::Zero();
    const auto rotation = state.attitude.toRotationMatrix();
    expected.block<3, 3>(0, 3).setIdentity();
    expected.block<3, 3>(3, 6) = -rotation * prometheus::navigation::skew(specific_force);
    expected.block<3, 3>(3, 9) = -rotation;
    expected.block<3, 3>(6, 6) = -prometheus::navigation::skew(angular_rate);
    expected.block<3, 3>(6, 12) = -prometheus::navigation::Matrix3::Identity();

    EXPECT_LT((jacobian - expected).cwiseAbs().maxCoeff(), 1e-15);
    const auto gnss_jacobian = prometheus::navigation::gnss_measurement_jacobian();
    EXPECT_TRUE((gnss_jacobian.block<3, 3>(0, 0).isIdentity(0.0)));
    EXPECT_TRUE((gnss_jacobian.block<3, 3>(3, 3).isIdentity(0.0)));
    EXPECT_EQ(gnss_jacobian.count(), 6);
    const auto altitude_jacobian = prometheus::navigation::altitude_measurement_jacobian();
    EXPECT_DOUBLE_EQ(altitude_jacobian(0, 2), 1.0);
    EXPECT_EQ(altitude_jacobian.count(), 1);
}

TEST(Navigation, JacobiansMatchFiniteDifferences) {
    NominalState state;
    state.position = {2.0, -3.0, 7.0};
    state.velocity = {0.4, -0.2, 0.1};
    state.attitude = Quaternion(Eigen::AngleAxisd(0.25, Vector3{1.0, -2.0, 0.5}.normalized()));
    state.accelerometer_bias = {0.03, -0.02, 0.01};
    state.gyroscope_bias = {0.002, -0.001, 0.0005};
    const Vector3 specific_force{0.7, -0.4, 9.2};
    const Vector3 angular_rate{0.04, -0.03, 0.02};
    const Vector3 measured_acceleration = specific_force + state.accelerometer_bias;
    const Vector3 measured_angular_rate = angular_rate + state.gyroscope_bias;
    const double dt = 1e-5;
    const double epsilon = 1e-6;
    const auto reference = propagated(state, measured_acceleration, measured_angular_rate, 9.80665, dt);
    prometheus::navigation::Matrix15 numerical;

    for (Eigen::Index column = 0; column < 15; ++column) {
        Vector15 delta = Vector15::Zero();
        delta[column] = epsilon;
        const auto plus = propagated(injected(state, delta), measured_acceleration, measured_angular_rate,
                                     9.80665, dt);
        const auto minus = propagated(injected(state, -delta), measured_acceleration, measured_angular_rate,
                                      9.80665, dt);
        numerical.col(column) = (error_state(reference, plus) - error_state(reference, minus)) / (2.0 * epsilon);
    }

    const auto dynamics = prometheus::navigation::continuous_dynamics_jacobian(state, specific_force,
                                                                                angular_rate);
    prometheus::navigation::Matrix15 expected = prometheus::navigation::Matrix15::Identity();
    expected += dynamics * dt;
    const auto difference = (numerical - expected).cwiseAbs().eval();
    Eigen::Index difference_row{};
    Eigen::Index difference_column{};
    const double maximum_difference = difference.maxCoeff(&difference_row, &difference_column);
    SCOPED_TRACE(::testing::Message() << difference_row << ',' << difference_column << ' '
                                     << numerical(difference_row, difference_column) << ' '
                                     << expected(difference_row, difference_column));
    EXPECT_LT(maximum_difference, 2e-6);

    Eigen::Matrix<double, 6, 15> numerical_gnss;
    Eigen::Matrix<double, 1, 15> numerical_altitude;
    for (Eigen::Index column = 0; column < 15; ++column) {
        Vector15 delta = Vector15::Zero();
        delta[column] = epsilon;
        const auto plus = injected(state, delta);
        const auto minus = injected(state, -delta);
        Eigen::Matrix<double, 6, 1> plus_gnss;
        Eigen::Matrix<double, 6, 1> minus_gnss;
        plus_gnss << plus.position, plus.velocity;
        minus_gnss << minus.position, minus.velocity;
        numerical_gnss.col(column) = (plus_gnss - minus_gnss) / (2.0 * epsilon);
        numerical_altitude(0, column) = (plus.position.z() - minus.position.z()) / (2.0 * epsilon);
    }
    EXPECT_LT((numerical_gnss - prometheus::navigation::gnss_measurement_jacobian()).cwiseAbs().maxCoeff(), 1e-9);
    EXPECT_LT((numerical_altitude - prometheus::navigation::altitude_measurement_jacobian())
                  .cwiseAbs().maxCoeff(),
              1e-9);
}

TEST(Navigation, NeesAndNisAreStatisticallyConsistent) {
    constexpr std::size_t runs = 64;
    double nees_sum{};
    double nis_sum{};
    std::size_t nis_count{};
    const Vector3 true_position{4.0, -2.0, 100.0};

    for (std::size_t run = 0; run < runs; ++run) {
        auto scenario = prometheus::test::scenario();
        scenario.seed = 50'000 + run;
        scenario.gravity = 9.80665;
        scenario.imu.enabled = true;
        scenario.imu.period_ns = scenario.step_ns;
        scenario.gnss.enabled = true;
        scenario.gnss.period_ns = 100'000'000;
        scenario.gnss.noise_std = {0.2, 0.2, 0.2, 0.05, 0.05, 0.05};
        prometheus::sim::SensorSuite sensors(scenario);
        auto config = navigation_config();
        config.accelerometer_noise_density.setZero();
        config.gyroscope_noise_density.setZero();
        config.accelerometer_bias_walk.setZero();
        config.gyroscope_bias_walk.setZero();
        config.gnss_standard_deviation << 0.2, 0.2, 0.2, 0.05, 0.05, 0.05;
        NavigationFilter filter(config);

        for (TimeNs time_ns = 0; time_ns <= 5'000'000'000; time_ns += scenario.step_ns) {
            prometheus::sim::SensorTruth truth;
            truth.time_ns = time_ns;
            truth.specific_force_b = {0.0, 0.0, scenario.gravity};
            truth.position_n = true_position;
            sensors.sample(truth);
            for (const auto& message : sensors.release(time_ns)) {
                const bool accepted = filter.process(message);
                if (message.kind == SensorKind::gnss && message.sequence > 0 && accepted) {
                    nis_sum += filter.innovations()[1].nis;
                    ++nis_count;
                }
            }
            filter.tick(time_ns);
        }

        Eigen::Matrix<double, 6, 1> error;
        error << filter.state().position - true_position, filter.state().velocity;
        const Eigen::Matrix<double, 6, 6> covariance = filter.covariance().block<6, 6>(0, 0);
        const Eigen::LDLT<Eigen::Matrix<double, 6, 6>> decomposition(covariance);
        ASSERT_EQ(decomposition.info(), Eigen::Success);
        nees_sum += error.dot(decomposition.solve(error));
    }

    ASSERT_GT(nis_count, 2500U);
    const double normalized_nees = nees_sum / (6.0 * static_cast<double>(runs));
    const double normalized_nis = nis_sum / (6.0 * static_cast<double>(nis_count));
    EXPECT_GT(normalized_nees, 0.5);
    EXPECT_LT(normalized_nees, 1.5);
    EXPECT_GT(normalized_nis, 0.5);
    EXPECT_LT(normalized_nis, 1.5);
}
