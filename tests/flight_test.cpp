#include <prometheus/flight/control.hpp>
#include <prometheus/flight/executive.hpp>
#include <prometheus/flight/guidance.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <thread>

namespace {

prometheus::flight::GuidanceConfig guidance_config() {
    prometheus::flight::GuidanceConfig config;
    config.horizon_steps = 10;
    config.horizon_step_s = 0.5;
    config.solve_period_s = 0.05;
    config.dry_mass_kg = 1000.0;
    config.initial_propellant_kg = 100.0;
    config.minimum_thrust_n = 1000.0;
    config.maximum_thrust_n = 20'000.0;
    config.maximum_gimbal_rad = 0.2;
    config.maximum_tilt_rad = 0.2;
    config.throttle_slew_per_s = 10.0;
    config.lateral_acceleration_mps2 = 4.0;
    config.glide_slope = 1.0;
    config.fuel_reserve_fraction = 0.03;
    config.target_velocity = {0.0, 0.0, -0.5};
    config.terminal_horizontal_position_m = 2.0;
    config.terminal_horizontal_speed_mps = 1.0;
    config.terminal_vertical_speed_mps = 2.0;
    config.terminal_altitude_m = 0.5;
    config.maximum_iterations = 1000;
    return config;
}

prometheus::protocol::NavigationTelemetry navigation(prometheus::protocol::Sequence sequence,
                                                     prometheus::protocol::TimeNs time_ns,
                                                     double altitude = 10.0) {
    prometheus::protocol::NavigationTelemetry result;
    result.sequence = sequence;
    result.time_ns = time_ns;
    result.valid = true;
    result.mode = prometheus::protocol::NavigationMode::nominal;
    result.position = {0.0, 0.0, altitude};
    result.velocity = {0.0, 0.0, -0.5};
    const std::array kinds{prometheus::protocol::SensorKind::imu,
                           prometheus::protocol::SensorKind::gnss,
                           prometheus::protocol::SensorKind::barometer,
                           prometheus::protocol::SensorKind::radar_altimeter};
    for (std::size_t index = 0; index < kinds.size(); ++index) {
        result.diagnostics[index].kind = kinds[index];
        result.diagnostics[index].health = prometheus::protocol::SensorHealth::healthy;
    }
    return result;
}

prometheus::flight::ExecutiveConfig executive_config() {
    prometheus::flight::ExecutiveConfig config;
    config.guidance = guidance_config();
    config.guidance_period_ns = 50'000'000;
    config.navigation_convergence_ns = 10'000'000;
    config.control.engine_count = 1;
    config.control.engine_maximum_thrust_n = 20'000.0;
    config.control.minimum_throttle = 0.05;
    config.control.maximum_throttle = 1.0;
    config.control.throttle_slew_per_s = 10.0;
    config.control.gimbal_slew_radps = 10.0;
    config.control.attitude_gain = {10.0, 10.0, 10.0};
    config.control.rate_gain = {2.0, 2.0, 2.0};
    return config;
}

std::array<double, 8> independent_margins(const prometheus::flight::GuidancePlan& plan,
                                          const prometheus::flight::GuidanceConfig& config,
                                          const prometheus::flight::Vector3& previous_thrust) {
    std::array<double, 8> result;
    result.fill(std::numeric_limits<double>::infinity());
    double previous_magnitude = previous_thrust.norm();
    const double slew = config.maximum_thrust_n * config.throttle_slew_per_s * config.horizon_step_s;
    const double reserve_mass = config.dry_mass_kg
                                + config.fuel_reserve_fraction * config.initial_propellant_kg;
    for (std::size_t step = 0; step < plan.knots.size(); ++step) {
        const auto& knot = plan.knots[step];
        result[5] = std::min(result[5], config.glide_slope
                                           * (knot.state.position.z() - config.target_position.z())
                                       - (knot.state.position - config.target_position).head<2>().norm());
        result[7] = std::min(result[7], knot.state.mass - reserve_mass);
        if (step + 1 == plan.knots.size()) {
            break;
        }
        const double magnitude = knot.thrust_n.norm();
        const double angle = std::atan2(knot.thrust_n.head<2>().norm(), std::max(0.0, knot.thrust_n.z()));
        result[0] = std::min(result[0], std::min(magnitude - config.minimum_thrust_n,
                                                 config.maximum_thrust_n - magnitude));
        result[1] = std::min(result[1], config.maximum_gimbal_rad - angle);
        result[2] = std::min(result[2], config.maximum_tilt_rad - angle);
        result[3] = std::min(result[3], slew - std::abs(magnitude - previous_magnitude));
        result[4] = std::min(result[4], config.lateral_acceleration_mps2
                                           - knot.thrust_n.head<2>().norm() / knot.state.mass);
        previous_magnitude = magnitude;
    }
    const auto& terminal = plan.knots.back().state;
    result[6] = std::min({config.terminal_horizontal_position_m
                              - (terminal.position - config.target_position).head<2>().norm(),
                          terminal.position.z() - config.target_position.z(),
                          config.target_position.z() + config.terminal_altitude_m - terminal.position.z(),
                          config.terminal_horizontal_speed_mps
                              - (terminal.velocity - config.target_velocity).head<2>().norm(),
                          config.terminal_vertical_speed_mps - std::abs(terminal.velocity.z())});
    return result;
}

}

TEST(Guidance, DynamicsJacobiansMatchFiniteDifferences) {
    prometheus::flight::DescentState state;
    state.position = {3.0, -2.0, 80.0};
    state.velocity = {1.0, -0.5, -6.0};
    state.mass = 1200.0;
    const prometheus::flight::Vector3 thrust{500.0, -300.0, 14'000.0};
    const auto model = prometheus::flight::linearize_dynamics(state, thrust, 0.4, 9.80665, 300.0);
    const double epsilon = 1e-5;
    for (Eigen::Index column = 0; column < 7; ++column) {
        auto plus = state;
        auto minus = state;
        if (column < 3) {
            plus.position[column] += epsilon;
            minus.position[column] -= epsilon;
        } else if (column < 6) {
            plus.velocity[column - 3] += epsilon;
            minus.velocity[column - 3] -= epsilon;
        } else {
            plus.mass += epsilon;
            minus.mass -= epsilon;
        }
        const auto forward = prometheus::flight::linearize_dynamics(plus, thrust, 0.4, 9.80665, 300.0).next;
        const auto backward = prometheus::flight::linearize_dynamics(minus, thrust, 0.4, 9.80665, 300.0).next;
        Eigen::Matrix<double, 7, 1> finite_difference;
        finite_difference << (forward.position - backward.position) / (2.0 * epsilon),
            (forward.velocity - backward.velocity) / (2.0 * epsilon),
            (forward.mass - backward.mass) / (2.0 * epsilon);
        EXPECT_LT((finite_difference - model.state_jacobian.col(column)).cwiseAbs().maxCoeff(), 2e-6);
    }
    for (Eigen::Index column = 0; column < 3; ++column) {
        auto plus = thrust;
        auto minus = thrust;
        plus[column] += epsilon;
        minus[column] -= epsilon;
        const auto forward = prometheus::flight::linearize_dynamics(state, plus, 0.4, 9.80665, 300.0).next;
        const auto backward = prometheus::flight::linearize_dynamics(state, minus, 0.4, 9.80665, 300.0).next;
        Eigen::Matrix<double, 7, 1> finite_difference;
        finite_difference << (forward.position - backward.position) / (2.0 * epsilon),
            (forward.velocity - backward.velocity) / (2.0 * epsilon),
            (forward.mass - backward.mass) / (2.0 * epsilon);
        EXPECT_LT((finite_difference - model.thrust_jacobian.col(column)).cwiseAbs().maxCoeff(), 2e-6);
    }
}

TEST(Guidance, ProducesDeterministicFeasibleHorizon) {
    const auto config = guidance_config();
    prometheus::flight::DescentState state;
    state.position = {0.0, 0.0, 10.0};
    state.velocity = {0.0, 0.0, -1.0};
    state.mass = 1100.0;
    const prometheus::flight::Vector3 previous{0.0, 0.0, state.mass * config.gravity};
    prometheus::flight::Guidance first(config);
    prometheus::flight::Guidance second(config);
    const auto a = first.solve(state, previous);
    const auto b = second.solve(state, previous);
    ASSERT_EQ(a.status, prometheus::protocol::GuidanceStatus::solved)
        << a.iterations << ' ' << a.objective;
    ASSERT_EQ(a.solve_status, prometheus::protocol::GuidanceStatus::solved);
    ASSERT_TRUE(a.feasible);
    ASSERT_EQ(a.knots.size(), config.horizon_steps + 1);
    ASSERT_EQ(b.status, a.status);
    EXPECT_DOUBLE_EQ(b.objective, a.objective);
    EXPECT_EQ(b.iterations, a.iterations);
    for (std::size_t index = 0; index < a.knots.size(); ++index) {
        EXPECT_LT((a.knots[index].state.position - b.knots[index].state.position).norm(), 1e-12);
        EXPECT_LT((a.knots[index].state.velocity - b.knots[index].state.velocity).norm(), 1e-12);
        EXPECT_LT((a.knots[index].thrust_n - b.knots[index].thrust_n).norm(), 1e-12);
    }
    EXPECT_TRUE(std::all_of(a.constraint_margin.begin(), a.constraint_margin.end(),
                            [](double margin) { return margin >= -1e-4; }));
}

TEST(Guidance, IndependentlySatisfiesAllReportedConstraints) {
    auto config = guidance_config();
    config.horizon_steps = 20;
    config.throttle_slew_per_s = 1.0;
    config.glide_slope = 0.8;
    prometheus::flight::DescentState state;
    state.position = {2.0, -1.0, 20.0};
    state.velocity = {0.3, -0.2, -2.0};
    state.mass = 1100.0;
    const prometheus::flight::Vector3 previous{100.0, -50.0, state.mass * config.gravity};
    prometheus::flight::Guidance guidance(config);
    const auto plan = guidance.solve(state, previous);
    ASSERT_EQ(plan.status, prometheus::protocol::GuidanceStatus::solved);
    ASSERT_TRUE(plan.feasible);
    ASSERT_EQ(plan.knots.size(), config.horizon_steps + 1);

    const auto margins = independent_margins(plan, config, previous);
    for (std::size_t index = 0; index < margins.size(); ++index) {
        EXPECT_TRUE(std::isfinite(margins[index]));
        EXPECT_GE(margins[index], -1e-4);
        EXPECT_NEAR(plan.constraint_margin[index], margins[index], 1e-9);
    }

    double maximum_lateral_thrust{};
    double maximum_thrust_change{};
    double previous_magnitude = previous.norm();
    for (std::size_t step = 0; step < config.horizon_steps; ++step) {
        maximum_lateral_thrust = std::max(maximum_lateral_thrust,
                                          plan.knots[step].thrust_n.head<2>().norm());
        const double magnitude = plan.knots[step].thrust_n.norm();
        maximum_thrust_change = std::max(maximum_thrust_change,
                                         std::abs(magnitude - previous_magnitude));
        previous_magnitude = magnitude;
    }
    EXPECT_GT(maximum_lateral_thrust, 1.0);
    EXPECT_GT(maximum_thrust_change, 1.0);
    EXPECT_LT(plan.knots.back().state.mass, plan.knots.front().state.mass);
    EXPECT_GT((plan.knots.front().state.position - config.target_position).head<2>().norm(), 1.0);
    EXPECT_LE((plan.knots.back().state.position - config.target_position).head<2>().norm(),
              config.terminal_horizontal_position_m + 1e-4);
    EXPECT_LE((plan.knots.back().state.velocity - config.target_velocity).head<2>().norm(),
              config.terminal_horizontal_speed_mps + 1e-4);
    EXPECT_GE(plan.knots.back().state.position.z(), config.target_position.z() - 1e-4);
    EXPECT_LE(plan.knots.back().state.position.z(),
              config.target_position.z() + config.terminal_altitude_m + 1e-4);
    EXPECT_LE(std::abs(plan.knots.back().state.velocity.z()),
              config.terminal_vertical_speed_mps + 1e-4);
}

TEST(Guidance, ShiftsPlanAndBrakesOnFailures) {
    const auto config = guidance_config();
    prometheus::flight::DescentState state;
    state.position = {0.0, 0.0, 10.0};
    state.velocity = {0.0, 0.0, -1.0};
    state.mass = 1100.0;
    const prometheus::flight::Vector3 previous{0.0, 0.0, state.mass * config.gravity};
    prometheus::flight::Guidance guidance(config);
    const auto solved = guidance.solve(state, previous);
    ASSERT_EQ(solved.status, prometheus::protocol::GuidanceStatus::solved);
    auto shifted = guidance.solve(state, previous, prometheus::flight::GuidanceFault::timeout);
    ASSERT_EQ(shifted.status, prometheus::protocol::GuidanceStatus::shifted);
    ASSERT_EQ(shifted.solve_status, prometheus::protocol::GuidanceStatus::timeout);
    const double fraction = config.solve_period_s / config.horizon_step_s;
    for (std::size_t index = 0; index + 1 < shifted.knots.size(); ++index) {
        const auto expected = solved.knots[index].thrust_n
                              + fraction * (solved.knots[index + 1].thrust_n
                                            - solved.knots[index].thrust_n);
        EXPECT_TRUE(shifted.knots[index].thrust_n.isApprox(expected, 1e-12));
    }
    for (std::size_t failure = 1; failure < 10; ++failure) {
        shifted = guidance.solve(state, previous, prometheus::flight::GuidanceFault::timeout);
    }
    for (std::size_t index = 0; index + 1 < shifted.knots.size(); ++index) {
        EXPECT_TRUE(shifted.knots[index].state.position.isApprox(solved.knots[index + 1].state.position, 1e-12));
        EXPECT_TRUE(shifted.knots[index].state.velocity.isApprox(solved.knots[index + 1].state.velocity, 1e-12));
        EXPECT_NEAR(shifted.knots[index].state.mass, solved.knots[index + 1].state.mass, 1e-12);
        EXPECT_TRUE(shifted.knots[index].thrust_n.isApprox(solved.knots[index + 1].thrust_n, 1e-12));
    }
    prometheus::flight::Guidance fresh(config);
    const auto braking = fresh.solve(state, previous, prometheus::flight::GuidanceFault::infeasible);
    ASSERT_EQ(braking.status, prometheus::protocol::GuidanceStatus::braking);
    ASSERT_EQ(braking.solve_status, prometheus::protocol::GuidanceStatus::infeasible);
    EXPECT_TRUE(braking.knots.front().thrust_n.array().isFinite().all());
    EXPECT_GE(braking.knots.front().thrust_n.z(), config.minimum_thrust_n);
    EXPECT_LE(braking.knots.front().thrust_n.norm(), config.maximum_thrust_n + 1e-9);
}

TEST(Guidance, ReportsSolverTimeLimitAsTimeout) {
    auto config = guidance_config();
    config.solve_time_limit_s = 1e-9;
    prometheus::flight::DescentState state;
    state.position = {0.0, 0.0, 10.0};
    state.velocity = {0.0, 0.0, -1.0};
    state.mass = 1100.0;
    const prometheus::flight::Vector3 previous{0.0, 0.0, state.mass * config.gravity};
    const auto plan = prometheus::flight::Guidance(config).solve(state, previous);
    EXPECT_EQ(plan.solve_status, prometheus::protocol::GuidanceStatus::timeout);
}

TEST(Control, AlignsThrustAndUsesShortestQuaternionError) {
    const prometheus::flight::Vector3 thrust{2.0, -1.0, 10.0};
    const auto target = prometheus::flight::thrust_attitude(thrust);
    EXPECT_LT((target * prometheus::flight::Vector3::UnitZ() - thrust.normalized()).norm(), 1e-12);
    prometheus::flight::Quaternion negative(-target.w(), -target.x(), -target.y(), -target.z());
    EXPECT_LT((prometheus::flight::shortest_quaternion_error(prometheus::flight::Quaternion::Identity(), target)
               - prometheus::flight::shortest_quaternion_error(prometheus::flight::Quaternion::Identity(), negative))
                  .norm(),
              1e-12);
    const prometheus::flight::Vector3 rate{0.1, -0.2, 0.3};
    const prometheus::flight::Vector3 damping{2.0, 3.0, 4.0};
    EXPECT_LT((prometheus::flight::attitude_moment(target, target, rate,
                                                    prometheus::flight::Vector3::Ones(), damping)
               + damping.cwiseProduct(rate)).norm(),
              1e-12);
}

TEST(Control, AllocationHonorsMagnitudeAndFiveMillisecondSlewLimits) {
    prometheus::flight::ControlConfig config;
    config.engine_count = 2;
    config.engine_maximum_thrust_n = 10'000.0;
    config.minimum_throttle = 0.1;
    config.throttle_slew_per_s = 2.0;
    config.gimbal_slew_radps = 0.5;
    config.control_step_s = 0.005;
    prometheus::flight::Controller controller(config);
    prometheus::flight::ControlInput input;
    input.ignite = true;
    input.desired_thrust_n = {1000.0, -500.0, 18'000.0};
    const auto first = controller.update(input);
    input.sequence = 1;
    input.time_ns = 5'000'000;
    input.angular_rate_b = {1.0, -1.0, 0.0};
    const auto second = controller.update(input);
    ASSERT_EQ(second.command.engines.size(), 2U);
    for (std::size_t index = 0; index < second.command.engines.size(); ++index) {
        EXPECT_EQ(second.command.engines[index].engine_id, index);
        EXPECT_LE(std::abs(second.command.engines[index].throttle - first.command.engines[index].throttle),
                  config.throttle_slew_per_s * config.control_step_s + 1e-12);
        EXPECT_LE(std::abs(second.command.engines[index].gimbal_x_rad - first.command.engines[index].gimbal_x_rad),
                  config.gimbal_slew_radps * config.control_step_s + 1e-12);
        EXPECT_LE(std::abs(second.command.engines[index].gimbal_y_rad - first.command.engines[index].gimbal_y_rad),
                  config.gimbal_slew_radps * config.control_step_s + 1e-12);
        EXPECT_LE(second.command.engines[index].throttle, config.maximum_throttle);
        EXPECT_LE(std::abs(second.command.engines[index].gimbal_x_rad), config.maximum_gimbal_rad);
        EXPECT_LE(std::abs(second.command.engines[index].gimbal_y_rad), config.maximum_gimbal_rad);
    }
}

TEST(Control, AllocatesFeasibleNonzeroThrottleAndGimbal) {
    prometheus::flight::ControlConfig config;
    config.engine_count = 2;
    config.engine_maximum_thrust_n = 10'000.0;
    config.maximum_gimbal_rad = 0.2;
    config.throttle_slew_per_s = 1000.0;
    config.gimbal_slew_radps = 1000.0;
    config.control_step_s = 0.005;
    config.attitude_gain = {100.0, 100.0, 0.0};
    config.rate_gain.setZero();
    prometheus::flight::Controller controller(config);
    prometheus::flight::ControlInput input;
    input.ignite = true;
    input.desired_thrust_n = {1000.0, -500.0, 12'000.0};
    const auto output = controller.update(input);
    ASSERT_FALSE(output.saturated);
    ASSERT_EQ(output.command.engines.size(), config.engine_count);
    const double expected_throttle = input.desired_thrust_n.norm()
                                     / (config.engine_count * config.engine_maximum_thrust_n);
    for (const auto& engine : output.command.engines) {
        EXPECT_TRUE(engine.ignite);
        EXPECT_NEAR(engine.throttle, expected_throttle, 1e-12);
        EXPECT_GT(std::abs(engine.gimbal_x_rad), 1e-6);
        EXPECT_GT(std::abs(engine.gimbal_y_rad), 1e-6);
        EXPECT_LT(std::abs(engine.gimbal_x_rad), config.maximum_gimbal_rad);
        EXPECT_LT(std::abs(engine.gimbal_y_rad), config.maximum_gimbal_rad);
    }
}

TEST(Control, ReportsThrottleAndGimbalClipping) {
    prometheus::flight::ControlConfig throttle_config;
    throttle_config.engine_count = 1;
    throttle_config.engine_maximum_thrust_n = 10'000.0;
    throttle_config.maximum_throttle = 0.6;
    throttle_config.throttle_slew_per_s = 1000.0;
    throttle_config.gimbal_slew_radps = 1000.0;
    throttle_config.control_step_s = 0.005;
    prometheus::flight::Controller throttle_controller(throttle_config);
    prometheus::flight::ControlInput throttle_input;
    throttle_input.ignite = true;
    throttle_input.desired_thrust_n = {0.0, 0.0, 9000.0};
    const auto throttle_output = throttle_controller.update(throttle_input);
    ASSERT_TRUE(throttle_output.saturated);
    ASSERT_EQ(throttle_output.command.engines.size(), 1U);
    EXPECT_DOUBLE_EQ(throttle_output.command.engines[0].throttle, throttle_config.maximum_throttle);

    prometheus::flight::ControlConfig gimbal_config;
    gimbal_config.engine_count = 1;
    gimbal_config.engine_maximum_thrust_n = 10'000.0;
    gimbal_config.maximum_gimbal_rad = 0.05;
    gimbal_config.throttle_slew_per_s = 1000.0;
    gimbal_config.gimbal_slew_radps = 1000.0;
    gimbal_config.control_step_s = 0.005;
    gimbal_config.attitude_gain = {1'000'000.0, 1'000'000.0, 0.0};
    gimbal_config.rate_gain.setZero();
    prometheus::flight::Controller gimbal_controller(gimbal_config);
    prometheus::flight::ControlInput gimbal_input;
    gimbal_input.ignite = true;
    gimbal_input.desired_thrust_n = {5000.0, 0.0, 5000.0};
    const auto gimbal_output = gimbal_controller.update(gimbal_input);
    ASSERT_TRUE(gimbal_output.saturated);
    ASSERT_EQ(gimbal_output.command.engines.size(), 1U);
    EXPECT_NEAR(std::abs(gimbal_output.command.engines[0].gimbal_x_rad),
                gimbal_config.maximum_gimbal_rad, 1e-12);
}

TEST(Control, DoesNotReportInactiveOrSlewLimitedCommandsAsSaturation) {
    prometheus::flight::ControlConfig config;
    config.engine_count = 1;
    config.engine_maximum_thrust_n = 20'000.0;
    config.throttle_slew_per_s = 1.0;
    config.control_step_s = 0.005;
    prometheus::flight::Controller controller(config);
    prometheus::flight::ControlInput input;
    input.desired_thrust_n = {1000.0, 0.0, 10'000.0};
    EXPECT_FALSE(controller.update(input).saturated);
    input.ignite = true;
    input.desired_thrust_n = {0.0, 0.0, 10'000.0};
    input.angular_rate_b.z() = 0.01;
    const auto active = controller.update(input);
    EXPECT_FALSE(active.saturated);
    ASSERT_EQ(active.command.engines.size(), 1U);
    EXPECT_DOUBLE_EQ(active.command.engines[0].throttle,
                     config.throttle_slew_per_s * config.control_step_s);
}

TEST(Executive, RunsTwoHundredControlAndTwentyGuidanceUpdatesPerSecond) {
    auto config = executive_config();
    prometheus::flight::FlightExecutive executive(config);
    for (prometheus::protocol::Sequence sequence = 0; sequence < 200; ++sequence) {
        prometheus::flight::ExecutiveInput input;
        input.sequence = sequence;
        input.time_ns = static_cast<prometheus::protocol::TimeNs>(sequence) * 5'000'000;
        input.navigation = navigation(sequence, input.time_ns);
        input.guidance_fault = prometheus::flight::GuidanceFault::timeout;
        input.acknowledgement.engines = {{0, true, 0.5, 0.0, 0.0, false, false}};
        const auto output = executive.step(input);
        EXPECT_EQ(output.command.sequence, sequence);
        EXPECT_EQ(output.command.command_time_ns, input.time_ns);
        EXPECT_EQ(output.command.valid_until_ns, input.time_ns + 5'000'000);
    }
    EXPECT_EQ(executive.control_count(), 200U);
    EXPECT_EQ(executive.guidance_count(), 20U);
}

TEST(Executive, HandsOffAsynchronousGuidanceAfterOnePeriod) {
    auto config = executive_config();
    config.asynchronous_guidance = true;
    prometheus::flight::FlightExecutive executive(config);
    prometheus::flight::ExecutiveInput input;
    input.navigation = navigation(0, 0);
    input.guidance_fault = prometheus::flight::GuidanceFault::timeout;
    executive.step(input);
    EXPECT_EQ(executive.guidance_count(), 0U);
    input.acknowledgement.engines = {{0, true, 0.5, 0.0, 0.0, false, false}};
    for (prometheus::protocol::Sequence sequence = 1; sequence <= 3; ++sequence) {
        input.sequence = sequence;
        input.time_ns = static_cast<prometheus::protocol::TimeNs>(sequence) * 5'000'000;
        input.navigation = navigation(sequence, input.time_ns);
        executive.step(input);
    }
    EXPECT_EQ(executive.guidance_count(), 1U);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    for (prometheus::protocol::Sequence sequence = 4; sequence < 13; ++sequence) {
        input.sequence = sequence;
        input.time_ns = static_cast<prometheus::protocol::TimeNs>(sequence) * 5'000'000;
        input.navigation = navigation(sequence, input.time_ns);
        executive.step(input);
    }
    input.sequence = 13;
    input.time_ns = 65'000'000;
    input.navigation = navigation(input.sequence, input.time_ns);
    const auto telemetry = executive.step(input).telemetry;
    EXPECT_EQ(telemetry.guidance_solve_status, prometheus::protocol::GuidanceStatus::timeout);
    EXPECT_EQ(executive.guidance_count(), 2U);
    EXPECT_EQ(executive.guidance_deadline_overruns(), 0U);
    EXPECT_EQ(executive.guidance_drops(), 0U);
}

TEST(Executive, TraversesAndLatchesFlightModes) {
    auto config = executive_config();
    prometheus::flight::FlightExecutive executive(config);
    const auto run = [&](prometheus::protocol::Sequence sequence, prometheus::protocol::TimeNs time,
                         double altitude, bool ignited) {
        prometheus::flight::ExecutiveInput input;
        input.sequence = sequence;
        input.time_ns = time;
        input.navigation = navigation(sequence, time, altitude);
        input.guidance_fault = prometheus::flight::GuidanceFault::timeout;
        input.acknowledgement.engines = {{0, ignited, 0.5, 0.0, 0.0, false, false}};
        return executive.step(input).telemetry.mode;
    };
    EXPECT_EQ(run(0, 0, 100.0, false), prometheus::protocol::FlightMode::initialization);
    EXPECT_EQ(run(1, 5'000'000, 100.0, false), prometheus::protocol::FlightMode::navigation_convergence);
    EXPECT_EQ(run(2, 10'000'000, 100.0, false), prometheus::protocol::FlightMode::ignition);
    EXPECT_EQ(run(3, 15'000'000, 100.0, true), prometheus::protocol::FlightMode::powered_descent);
    EXPECT_EQ(run(4, 20'000'000, 10.0, true), prometheus::protocol::FlightMode::terminal_descent);
    EXPECT_EQ(run(5, 25'000'000, 0.1, true), prometheus::protocol::FlightMode::touchdown);
    EXPECT_EQ(run(6, 30'000'000, 100.0, false), prometheus::protocol::FlightMode::touchdown);
}

TEST(Executive, RequiresContinuousNavigationAndDescendingTouchdown) {
    auto config = executive_config();
    prometheus::flight::FlightExecutive convergence(config);
    const auto run = [&](prometheus::flight::FlightExecutive& executive,
                         prometheus::protocol::Sequence sequence, bool valid, double altitude,
                         double vertical_speed, bool ignited) {
        prometheus::flight::ExecutiveInput input;
        input.sequence = sequence;
        input.time_ns = static_cast<prometheus::protocol::TimeNs>(sequence) * 5'000'000;
        input.navigation = navigation(sequence, input.time_ns, altitude);
        input.navigation.valid = valid;
        input.navigation.velocity[2] = vertical_speed;
        input.guidance_fault = prometheus::flight::GuidanceFault::timeout;
        input.acknowledgement.engines = {{0, ignited, 0.5, 0.0, 0.0, false, false}};
        return executive.step(input).telemetry.mode;
    };
    EXPECT_EQ(run(convergence, 0, true, 100.0, -0.5, false),
              prometheus::protocol::FlightMode::initialization);
    EXPECT_EQ(run(convergence, 1, false, 100.0, -0.5, false),
              prometheus::protocol::FlightMode::navigation_convergence);
    EXPECT_EQ(run(convergence, 2, true, 100.0, -0.5, false),
              prometheus::protocol::FlightMode::navigation_convergence);
    EXPECT_EQ(run(convergence, 3, true, 100.0, -0.5, false),
              prometheus::protocol::FlightMode::navigation_convergence);
    EXPECT_EQ(run(convergence, 4, true, 100.0, -0.5, false),
              prometheus::protocol::FlightMode::ignition);

    config.navigation_convergence_ns = 0;
    prometheus::flight::FlightExecutive touchdown(config);
    run(touchdown, 0, true, 10.0, -0.5, false);
    run(touchdown, 1, true, 10.0, -0.5, false);
    run(touchdown, 2, true, 10.0, -0.5, true);
    EXPECT_EQ(run(touchdown, 3, true, 10.0, -0.5, true),
              prometheus::protocol::FlightMode::terminal_descent);
    EXPECT_EQ(run(touchdown, 4, true, 0.1, 0.1, true),
              prometheus::protocol::FlightMode::terminal_descent);
    EXPECT_EQ(run(touchdown, 5, true, 0.1, -0.1, true),
              prometheus::protocol::FlightMode::touchdown);
}

TEST(Executive, AdaptsAndBoundsThrustEfficiency) {
    auto config = executive_config();
    config.navigation_convergence_ns = 0;
    config.control.engine_maximum_thrust_n = 30'000.0;
    config.control.throttle_slew_per_s = 1000.0;
    prometheus::flight::FlightExecutive executive(config);
    prometheus::flight::ExecutiveInput input;
    input.guidance_fault = prometheus::flight::GuidanceFault::timeout;
    input.navigation = navigation(0, 0);
    executive.step(input);
    input.sequence = 1;
    input.time_ns = 5'000'000;
    input.navigation = navigation(input.sequence, input.time_ns);
    executive.step(input);
    input.sequence = 2;
    input.time_ns = 10'000'000;
    input.navigation = navigation(input.sequence, input.time_ns);
    const auto initial = executive.step(input).telemetry.desired_thrust_n;
    const double physical_thrust = std::sqrt(initial[0] * initial[0] + initial[1] * initial[1]
                                             + initial[2] * initial[2]);
    input.acknowledgement.engines = {{0, true, 0.4, 0.0, 0.0, false, false}};
    input.specific_force_valid = true;
    prometheus::flight::ExecutiveOutput output;
    const auto run = [&](double efficiency, prometheus::protocol::Sequence first) {
        for (prometheus::protocol::Sequence sequence = first; sequence < first + 1000; ++sequence) {
            input.sequence = sequence;
            input.time_ns = static_cast<prometheus::protocol::TimeNs>(sequence) * 5'000'000;
            input.navigation = navigation(sequence, input.time_ns);
            input.navigation.valid = false;
            input.specific_force_b.z() = efficiency * 0.4 * config.control.engine_maximum_thrust_n
                                         / executive.estimated_mass();
            output = executive.step(input);
        }
    };
    run(1.1, 3);
    EXPECT_NEAR(output.command.engines[0].throttle,
                physical_thrust / (1.1 * config.control.engine_maximum_thrust_n), 1e-5);
    EXPECT_LT(output.telemetry.thrust_residual, 3e-4);
    run(5.0, 1003);
    EXPECT_NEAR(output.command.engines[0].throttle,
                physical_thrust / (1.5 * config.control.engine_maximum_thrust_n), 1e-5);
    run(0.1, 2003);
    EXPECT_NEAR(output.command.engines[0].throttle,
                physical_thrust / (0.5 * config.control.engine_maximum_thrust_n), 1e-4);
}

TEST(Executive, DebouncesInnovationMeasurementEvents) {
    auto config = executive_config();
    config.navigation_convergence_ns = 1'000'000'000;
    prometheus::flight::FlightExecutive executive(config);
    prometheus::flight::ExecutiveInput input;
    input.guidance_fault = prometheus::flight::GuidanceFault::timeout;
    for (prometheus::protocol::Sequence sequence = 0; sequence < 5; ++sequence) {
        input.sequence = sequence;
        input.time_ns = static_cast<prometheus::protocol::TimeNs>(sequence) * 5'000'000;
        input.navigation = navigation(sequence, input.time_ns);
        input.navigation.diagnostics[1].health = prometheus::protocol::SensorHealth::degraded;
        input.navigation.diagnostics[1].rejected_count = sequence / 2 + 1;
        const auto faults = executive.step(input).telemetry.faults;
        if (sequence < 4) {
            EXPECT_EQ(faults & static_cast<std::uint32_t>(prometheus::protocol::FlightFault::excessive_innovation),
                      0U);
        } else {
            EXPECT_NE(faults & static_cast<std::uint32_t>(prometheus::protocol::FlightFault::excessive_innovation),
                      0U);
        }
    }
}

TEST(Executive, KeepsAcknowledgedSaturationOutOfControllerMonitor) {
    auto config = executive_config();
    config.fault_debounce_ticks = 1;
    prometheus::flight::FlightExecutive executive(config);
    prometheus::flight::ExecutiveInput input;
    input.navigation = navigation(0, 0);
    input.guidance_fault = prometheus::flight::GuidanceFault::timeout;
    input.acknowledgement.engines = {{0, false, 0.0, 0.0, 0.0, true, false}};
    const auto telemetry = executive.step(input).telemetry;
    EXPECT_FALSE(telemetry.control_saturated);
    EXPECT_EQ(telemetry.faults
                  & static_cast<std::uint32_t>(prometheus::protocol::FlightFault::actuator_saturation),
              0U);
}

TEST(Executive, DetectsAllFaultClassesAndLatchesFailure) {
    auto config = executive_config();
    config.fault_debounce_ticks = 1;
    config.navigation_convergence_ns = 0;
    prometheus::flight::FlightExecutive executive(config);
    prometheus::flight::ExecutiveInput input;
    input.navigation = navigation(0, 0);
    input.guidance_fault = prometheus::flight::GuidanceFault::timeout;
    input.navigation.diagnostics[1].health = prometheus::protocol::SensorHealth::failed;
    input.navigation.diagnostics[2].health = prometheus::protocol::SensorHealth::degraded;
    input.navigation.diagnostics[2].rejected_count = 1;
    input.specific_force_valid = true;
    input.angular_rate_b.x() = 20'000.0;
    input.acknowledgement.engines = {{0, true, 1.0, 0.0, 0.0, true, false}};
    executive.step(input);
    input.sequence = 1;
    input.time_ns = 5'000'000;
    input.navigation.sequence = 1;
    input.navigation.time_ns = input.time_ns;
    executive.step(input);
    input.sequence = 2;
    input.time_ns = 10'000'000;
    input.navigation.sequence = 2;
    input.navigation.time_ns = input.time_ns;
    executive.step(input);
    input.sequence = 3;
    input.time_ns = 15'000'000;
    input.navigation.sequence = 3;
    input.navigation.time_ns = input.time_ns;
    const auto telemetry = executive.step(input).telemetry;
    const std::uint32_t expected = static_cast<std::uint32_t>(prometheus::protocol::FlightFault::sensor_timeout)
                                   | static_cast<std::uint32_t>(prometheus::protocol::FlightFault::excessive_innovation)
                                   | static_cast<std::uint32_t>(prometheus::protocol::FlightFault::thrust_residual)
                                   | static_cast<std::uint32_t>(prometheus::protocol::FlightFault::actuator_saturation)
                                   | static_cast<std::uint32_t>(prometheus::protocol::FlightFault::guidance_infeasible);
    EXPECT_EQ(telemetry.faults & expected, expected);

    prometheus::flight::FlightExecutive failed(config);
    input.sequence = 0;
    input.time_ns = 0;
    input.navigation = navigation(0, 0);
    input.acknowledgement.engines = {{0, false, 0.0, 0.0, 0.0, false, true}};
    EXPECT_EQ(failed.step(input).telemetry.mode, prometheus::protocol::FlightMode::failure_declaration);
    input.sequence = 1;
    input.time_ns = 5'000'000;
    input.navigation = navigation(1, input.time_ns);
    input.acknowledgement.engines[0].faulted = false;
    EXPECT_EQ(failed.step(input).telemetry.mode, prometheus::protocol::FlightMode::failure_declaration);
}
