#include <prometheus/flight/executive.hpp>

#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <utility>

namespace {

using prometheus::flight::ExecutiveBackend;
using prometheus::flight::ExecutiveConfig;
using prometheus::flight::ExecutiveInput;
using prometheus::flight::ExecutiveOutput;
using prometheus::flight::FlightExecutive;
using prometheus::protocol::FlightFault;
using prometheus::protocol::FlightMode;
using prometheus::protocol::SensorHealth;
using prometheus::protocol::SensorKind;

constexpr prometheus::protocol::TimeNs tick_ns = 5'000'000;

ExecutiveConfig config() {
    ExecutiveConfig value;
    value.navigation_convergence_ns = tick_ns;
    value.guidance.horizon_steps = 2;
    value.guidance.maximum_iterations = 8;
    return value;
}

ExecutiveConfig backend(ExecutiveConfig value, ExecutiveBackend selected) {
    value.backend = selected;
    return value;
}

ExecutiveInput input(prometheus::protocol::Sequence sequence, bool valid = true,
                     double altitude = 100.0, double vertical_speed = -0.5,
                     bool ignited = false, bool faulted = false) {
    ExecutiveInput value;
    value.sequence = sequence;
    value.time_ns = static_cast<prometheus::protocol::TimeNs>(sequence) * tick_ns;
    value.navigation.sequence = sequence;
    value.navigation.time_ns = value.time_ns;
    value.navigation.valid = valid;
    value.navigation.mode = prometheus::protocol::NavigationMode::nominal;
    value.navigation.position = {0.0, 0.0, altitude};
    value.navigation.velocity = {0.0, 0.0, vertical_speed};
    const std::array kinds{SensorKind::imu, SensorKind::gnss, SensorKind::barometer,
                           SensorKind::radar_altimeter};
    for (std::size_t index = 0; index < kinds.size(); ++index) {
        value.navigation.diagnostics[index].kind = kinds[index];
        value.navigation.diagnostics[index].health = SensorHealth::healthy;
    }
    value.acknowledgement.sequence = sequence;
    value.acknowledgement.time_ns = value.time_ns;
    value.acknowledgement.engines = {{0, ignited, 0.5, 0.0, 0.0, false, faulted}};
    value.guidance_fault = prometheus::flight::GuidanceFault::timeout;
    return value;
}

class Backends {
public:
    explicit Backends(const ExecutiveConfig& value)
        : compare_(backend(value, ExecutiveBackend::compare)),
          rust_(backend(value, ExecutiveBackend::rust)) {
    }

    ExecutiveOutput step(const ExecutiveInput& value) {
        auto expected = compare_.step(value);
        auto actual = rust_.step(value);
        EXPECT_EQ(prometheus::protocol::encode(expected.command),
                  prometheus::protocol::encode(actual.command));
        EXPECT_EQ(prometheus::protocol::encode(expected.telemetry),
                  prometheus::protocol::encode(actual.telemetry));
        return actual;
    }

private:
    FlightExecutive compare_;
    FlightExecutive rust_;
};

std::uint32_t bit(FlightFault fault) {
    return static_cast<std::uint32_t>(fault);
}

}

TEST(RustExecutive, MatchesNormalModeSequence) {
    Backends executives(config());
    const std::array expected{
        FlightMode::initialization,
        FlightMode::navigation_convergence,
        FlightMode::ignition,
        FlightMode::powered_descent,
        FlightMode::terminal_descent,
        FlightMode::touchdown,
        FlightMode::touchdown,
    };
    const std::array values{
        input(0),
        input(1),
        input(2),
        input(3, true, 100.0, -0.5, true),
        input(4, true, 20.0, -0.5, true),
        input(5, true, 0.15, -2.0, true),
        input(6, true, 100.0, -0.5, false, true),
    };
    for (std::size_t index = 0; index < values.size(); ++index) {
        const auto output = executives.step(values[index]);
        EXPECT_EQ(output.telemetry.mode, expected[index]);
        ASSERT_EQ(output.command.engines.size(), 1U);
        EXPECT_EQ(output.command.engines[0].ignite, index >= 2 && index <= 4);
    }
}

TEST(RustExecutive, ResetsNavigationConvergence) {
    auto value = config();
    value.navigation_convergence_ns = 2 * tick_ns;
    Backends executives(value);
    const std::array valid{true, false, true, true, false, true, true, true};
    for (std::size_t index = 0; index < valid.size(); ++index) {
        const auto output = executives.step(input(index, valid[index]));
        const auto expected = index == 0 ? FlightMode::initialization
                                        : index == valid.size() - 1
                                              ? FlightMode::ignition
                                              : FlightMode::navigation_convergence;
        EXPECT_EQ(output.telemetry.mode, expected);
    }
}

TEST(RustExecutive, LatchesPropulsionAndAgedImuFailures) {
    Backends propulsion(config());
    EXPECT_EQ(propulsion.step(input(0, true, 100.0, -0.5, false, true)).telemetry.mode,
              FlightMode::failure_declaration);
    EXPECT_EQ(propulsion.step(input(1)).telemetry.mode, FlightMode::failure_declaration);

    auto value = config();
    value.navigation_convergence_ns = 0;
    Backends imu(value);
    EXPECT_EQ(imu.step(input(0)).telemetry.mode, FlightMode::initialization);
    EXPECT_EQ(imu.step(input(1)).telemetry.mode, FlightMode::navigation_convergence);
    EXPECT_EQ(imu.step(input(2)).telemetry.mode, FlightMode::ignition);
    auto fresh = input(3);
    fresh.navigation.diagnostics[0].health = SensorHealth::failed;
    fresh.navigation.diagnostics[0].data_age_ns = tick_ns - 1;
    EXPECT_EQ(imu.step(fresh).telemetry.mode, FlightMode::ignition);
    auto aged = input(4);
    aged.navigation.diagnostics[0].health = SensorHealth::failed;
    aged.navigation.diagnostics[0].data_age_ns = tick_ns;
    EXPECT_EQ(imu.step(aged).telemetry.mode, FlightMode::failure_declaration);
    EXPECT_EQ(imu.step(input(5)).telemetry.mode, FlightMode::failure_declaration);
}

TEST(RustExecutive, DebouncesInnovationEvents) {
    auto value = config();
    value.navigation_convergence_ns = 100 * tick_ns;
    Backends executives(value);
    const std::array rejected{1U, 2U, 2U, 3U, 4U, 5U, 5U};
    const std::array accepted{0U, 0U, 1U, 1U, 1U, 1U, 2U};
    for (std::size_t index = 0; index < rejected.size(); ++index) {
        auto current = input(index, false);
        auto& diagnostic = current.navigation.diagnostics[1];
        diagnostic.health = index == rejected.size() - 1 ? SensorHealth::healthy : SensorHealth::degraded;
        diagnostic.rejected_count = rejected[index];
        diagnostic.accepted_count = accepted[index];
        const auto faults = executives.step(current).telemetry.faults;
        if (index < 5) {
            EXPECT_EQ(faults & bit(FlightFault::excessive_innovation), 0U);
        } else {
            EXPECT_NE(faults & bit(FlightFault::excessive_innovation), 0U);
        }
    }
}

TEST(RustExecutive, MatchesFaultAndActuatorDecisions) {
    auto value = config();
    value.navigation_convergence_ns = 0;
    value.fault_debounce_ticks = 2;
    Backends executives(value);
    executives.step(input(0));
    executives.step(input(1));
    executives.step(input(2));
    executives.step(input(3, true, 100.0, -0.5, true));
    ExecutiveOutput output;
    for (prometheus::protocol::Sequence sequence = 4; sequence <= 5; ++sequence) {
        auto current = input(sequence, true, 100.0, -0.5, true);
        current.navigation.diagnostics[1].health = SensorHealth::failed;
        current.specific_force_valid = true;
        current.specific_force_b = {100.0, 0.0, 0.0};
        current.angular_rate_b = {10'000.0, 0.0, 0.0};
        output = executives.step(current);
    }
    const auto expected = bit(FlightFault::sensor_timeout)
                          | bit(FlightFault::thrust_residual)
                          | bit(FlightFault::actuator_saturation)
                          | bit(FlightFault::guidance_infeasible);
    EXPECT_EQ(output.telemetry.faults & expected, expected);
    EXPECT_TRUE(output.telemetry.control_saturated);
}
