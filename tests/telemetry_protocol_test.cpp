#include "test_helpers.hpp"

#include <prometheus/protocol.hpp>
#include <prometheus/protocol_binary.hpp>
#include <prometheus/sim/telemetry.hpp>

#include <gtest/gtest.h>
#include <hdf5.h>

#include <array>
#include <filesystem>
#include <fstream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

TEST(Protocol, RoundTripsSensorCommandAndAcknowledgement) {
    const std::array sensor_kinds{
        prometheus::protocol::SensorKind::clock,
        prometheus::protocol::SensorKind::imu,
        prometheus::protocol::SensorKind::gnss,
        prometheus::protocol::SensorKind::barometer,
        prometheus::protocol::SensorKind::radar_altimeter
    };
    for (std::size_t kind_index = 0; kind_index < sensor_kinds.size(); ++kind_index) {
        prometheus::protocol::SensorEnvelope sensor;
        sensor.sequence = 7 + kind_index;
        sensor.sample_time_ns = 10;
        sensor.publish_time_ns = 12;
        sensor.kind = sensor_kinds[kind_index];
        for (std::size_t index = 0; index < sensor.values.size(); ++index) {
            sensor.values[index] = static_cast<double>(10 * kind_index + index) + 0.25;
        }
        const auto encoded = prometheus::protocol::encode(sensor);
        const auto decoded = prometheus::protocol::decode_sensor(encoded);
        EXPECT_EQ(decoded.sequence, sensor.sequence);
        EXPECT_EQ(decoded.sample_time_ns, sensor.sample_time_ns);
        EXPECT_EQ(decoded.publish_time_ns, sensor.publish_time_ns);
        EXPECT_EQ(decoded.kind, sensor.kind);
        for (std::size_t index = 0; index < prometheus::protocol::sensor_dimension(sensor.kind); ++index) {
            EXPECT_DOUBLE_EQ(decoded.values[index], sensor.values[index]);
        }
        EXPECT_THROW(prometheus::protocol::decode_sensor(encoded + " 0"), std::invalid_argument);
    }

    prometheus::protocol::ActuatorCommand command;
    command.sequence = 8;
    command.command_time_ns = 20;
    command.valid_until_ns = 30;
    command.engines = {{0, true, 0.4, 0.1, -0.1}, {1, false, 0.0, 0.0, 0.0}};
    const auto decoded_command = prometheus::protocol::decode_command(prometheus::protocol::encode(command));
    ASSERT_EQ(decoded_command.engines.size(), 2U);
    EXPECT_DOUBLE_EQ(decoded_command.engines[0].throttle, 0.4);
    EXPECT_TRUE(decoded_command.engines[0].ignite);
    EXPECT_FALSE(decoded_command.engines[1].ignite);

    prometheus::protocol::ActuatorAcknowledgement acknowledgement;
    acknowledgement.sequence = 9;
    acknowledgement.time_ns = 40;
    acknowledgement.engines = {{0, true, 0.3, 0.01, -0.02, true, false}};
    const auto decoded_ack = prometheus::protocol::decode_acknowledgement(
        prometheus::protocol::encode(acknowledgement));
    ASSERT_EQ(decoded_ack.engines.size(), 1U);
    EXPECT_TRUE(decoded_ack.engines[0].saturated);
    EXPECT_FALSE(decoded_ack.engines[0].faulted);
    EXPECT_THROW(prometheus::protocol::decode_command("C bad"), std::invalid_argument);
    EXPECT_THROW(prometheus::protocol::decode_sensor("S 1 2 3 TRUTH 0 0 0"), std::invalid_argument);
}

TEST(Protocol, RoundTripsNavigationTelemetryWithExactFields) {
    // TODO: add a fuzz target for truncated binary frames, the hand-picked cases miss mixed-length payloads
    prometheus::protocol::NavigationTelemetry telemetry;
    telemetry.sequence = 42;
    telemetry.time_ns = 25'000'000;
    telemetry.valid = true;
    telemetry.mode = prometheus::protocol::NavigationMode::altitude_aided;
    telemetry.position = {1.0, 2.0, 3.0};
    telemetry.velocity = {-1.0, -2.0, -3.0};
    telemetry.accel_bias = {0.01, 0.02, 0.03};
    telemetry.gyro_bias = {-0.01, -0.02, -0.03};
    telemetry.attitude_nb = {0.5, 0.5, 0.5, 0.5};
    for (std::size_t index = 0; index < telemetry.covariance.size(); ++index) {
        telemetry.covariance[index] = static_cast<double>(index + 1) * 1e-6;
    }
    const std::array health{
        prometheus::protocol::SensorHealth::uninitialized,
        prometheus::protocol::SensorHealth::healthy,
        prometheus::protocol::SensorHealth::degraded,
        prometheus::protocol::SensorHealth::failed
    };
    for (std::size_t index = 0; index < telemetry.diagnostics.size(); ++index) {
        auto& diagnostic = telemetry.diagnostics[index];
        diagnostic.kind = std::array{
            prometheus::protocol::SensorKind::imu,
            prometheus::protocol::SensorKind::gnss,
            prometheus::protocol::SensorKind::barometer,
            prometheus::protocol::SensorKind::radar_altimeter
        }[index];
        diagnostic.health = health[index];
        diagnostic.data_age_ns = 5'000'000 + static_cast<prometheus::protocol::TimeNs>(index);
        diagnostic.nis = static_cast<double>(index) + 0.5;
        diagnostic.innovation_size = static_cast<std::uint8_t>(
            prometheus::protocol::sensor_dimension(diagnostic.kind));
        for (std::size_t value_index = 0; value_index < diagnostic.innovation.size(); ++value_index) {
            diagnostic.innovation[value_index] = static_cast<double>(10 * index + value_index) - 2.5;
        }
        diagnostic.accepted_count = 100 + index;
        diagnostic.rejected_count = 10 + index;
    }

    const auto encoded = prometheus::protocol::encode(telemetry);
    const auto decoded = prometheus::protocol::decode_navigation(encoded);
    EXPECT_EQ(decoded.sequence, telemetry.sequence);
    EXPECT_EQ(decoded.time_ns, telemetry.time_ns);
    EXPECT_EQ(decoded.valid, telemetry.valid);
    EXPECT_EQ(decoded.mode, telemetry.mode);
    EXPECT_EQ(decoded.position, telemetry.position);
    EXPECT_EQ(decoded.velocity, telemetry.velocity);
    EXPECT_EQ(decoded.accel_bias, telemetry.accel_bias);
    EXPECT_EQ(decoded.gyro_bias, telemetry.gyro_bias);
    EXPECT_EQ(decoded.attitude_nb, telemetry.attitude_nb);
    EXPECT_EQ(decoded.covariance, telemetry.covariance);
    for (std::size_t index = 0; index < telemetry.diagnostics.size(); ++index) {
        EXPECT_EQ(decoded.diagnostics[index].kind, telemetry.diagnostics[index].kind);
        EXPECT_EQ(decoded.diagnostics[index].health, telemetry.diagnostics[index].health);
        EXPECT_EQ(decoded.diagnostics[index].data_age_ns, telemetry.diagnostics[index].data_age_ns);
        EXPECT_DOUBLE_EQ(decoded.diagnostics[index].nis, telemetry.diagnostics[index].nis);
        EXPECT_EQ(decoded.diagnostics[index].innovation_size, telemetry.diagnostics[index].innovation_size);
        EXPECT_EQ(decoded.diagnostics[index].innovation, telemetry.diagnostics[index].innovation);
        EXPECT_EQ(decoded.diagnostics[index].accepted_count, telemetry.diagnostics[index].accepted_count);
        EXPECT_EQ(decoded.diagnostics[index].rejected_count, telemetry.diagnostics[index].rejected_count);
    }

    EXPECT_THROW(prometheus::protocol::decode_navigation(encoded + " 0"), std::invalid_argument);
    EXPECT_THROW(prometheus::protocol::decode_navigation(encoded.substr(0, encoded.find_last_of(' '))),
                 std::invalid_argument);
    EXPECT_THROW(prometheus::protocol::decode_navigation("N 1 2 1 UNKNOWN"), std::invalid_argument);

    auto invalid = telemetry;
    invalid.diagnostics[0].kind = prometheus::protocol::SensorKind::gnss;
    EXPECT_THROW(prometheus::protocol::encode(invalid), std::invalid_argument);
    invalid = telemetry;
    invalid.covariance[0] = std::numeric_limits<double>::infinity();
    EXPECT_THROW(prometheus::protocol::encode(invalid), std::invalid_argument);
    invalid = telemetry;
    invalid.diagnostics[2].innovation_size = 2;
    EXPECT_THROW(prometheus::protocol::encode(invalid), std::invalid_argument);
}

TEST(Protocol, RoundTripsFlightTelemetryWithExactFields) {
    prometheus::protocol::FlightTelemetry telemetry;
    telemetry.sequence = 43;
    telemetry.time_ns = 30'000'000;
    telemetry.mode = prometheus::protocol::FlightMode::powered_descent;
    telemetry.guidance_status = prometheus::protocol::GuidanceStatus::shifted;
    telemetry.guidance_solve_status = prometheus::protocol::GuidanceStatus::timeout;
    telemetry.faults = static_cast<std::uint32_t>(prometheus::protocol::FlightFault::guidance_infeasible)
                       | static_cast<std::uint32_t>(prometheus::protocol::FlightFault::actuator_saturation);
    telemetry.desired_thrust_n = {100.0, -200.0, 12'000.0};
    telemetry.target_attitude_nb = {0.9, 0.1, -0.2, 0.3};
    for (std::size_t index = 0; index < telemetry.constraint_margin.size(); ++index) {
        telemetry.constraint_margin[index] = static_cast<double>(index) + 0.25;
    }
    telemetry.objective = 12.5;
    telemetry.iterations = 35;
    telemetry.guidance_updates = 7;
    telemetry.control_saturated = true;
    telemetry.thrust_residual = 0.2;
    const auto decoded = prometheus::protocol::decode_flight(prometheus::protocol::encode(telemetry));
    EXPECT_EQ(decoded.sequence, telemetry.sequence);
    EXPECT_EQ(decoded.time_ns, telemetry.time_ns);
    EXPECT_EQ(decoded.mode, telemetry.mode);
    EXPECT_EQ(decoded.guidance_status, telemetry.guidance_status);
    EXPECT_EQ(decoded.guidance_solve_status, telemetry.guidance_solve_status);
    EXPECT_EQ(decoded.faults, telemetry.faults);
    EXPECT_EQ(decoded.desired_thrust_n, telemetry.desired_thrust_n);
    EXPECT_EQ(decoded.target_attitude_nb, telemetry.target_attitude_nb);
    EXPECT_EQ(decoded.constraint_margin, telemetry.constraint_margin);
    EXPECT_DOUBLE_EQ(decoded.objective, telemetry.objective);
    EXPECT_EQ(decoded.iterations, telemetry.iterations);
    EXPECT_EQ(decoded.guidance_updates, telemetry.guidance_updates);
    EXPECT_EQ(decoded.control_saturated, telemetry.control_saturated);
    EXPECT_DOUBLE_EQ(decoded.thrust_residual, telemetry.thrust_residual);
    EXPECT_THROW(prometheus::protocol::decode_flight(prometheus::protocol::encode(telemetry) + " 0"),
                 std::invalid_argument);
    EXPECT_THROW(prometheus::protocol::decode_flight("F 1 2 UNKNOWN SOLVED SOLVED 0"), std::invalid_argument);
    telemetry.objective = std::numeric_limits<double>::infinity();
    EXPECT_THROW(prometheus::protocol::encode(telemetry), std::invalid_argument);
}

TEST(Protocol, BinaryRoundTripsMessages) {
    prometheus::protocol::SensorEnvelope sensor;
    sensor.sequence = 4;
    sensor.sample_time_ns = 5;
    sensor.publish_time_ns = 6;
    sensor.kind = prometheus::protocol::SensorKind::imu;
    sensor.values = {1.0, 2.0, 3.0, 4.0, 5.0, 6.0};
    prometheus::protocol::ActuatorAcknowledgement acknowledgement;
    acknowledgement.sequence = 7;
    acknowledgement.time_ns = 8;
    acknowledgement.engines = {{0, true, 0.4, 0.01, -0.02, true, false}};
    std::stringstream input;
    prometheus::protocol::binary::write(input, acknowledgement);
    prometheus::protocol::binary::write(input, sensor);
    const auto decoded_ack = std::get<prometheus::protocol::ActuatorAcknowledgement>(
        *prometheus::protocol::binary::read_flight_input(input));
    const auto decoded_sensor = std::get<prometheus::protocol::SensorEnvelope>(
        *prometheus::protocol::binary::read_flight_input(input));
    EXPECT_EQ(decoded_ack.sequence, acknowledgement.sequence);
    EXPECT_EQ(decoded_ack.engines.size(), acknowledgement.engines.size());
    EXPECT_DOUBLE_EQ(decoded_ack.engines[0].gimbal_y_rad, acknowledgement.engines[0].gimbal_y_rad);
    EXPECT_EQ(decoded_sensor.kind, sensor.kind);
    EXPECT_EQ(decoded_sensor.values, sensor.values);
    EXPECT_FALSE(prometheus::protocol::binary::read_flight_input(input));

    prometheus::protocol::NavigationTelemetry navigation;
    navigation.sequence = 9;
    navigation.time_ns = 10;
    navigation.valid = true;
    navigation.mode = prometheus::protocol::NavigationMode::nominal;
    navigation.position = {1.0, 2.0, 3.0};
    navigation.covariance[224] = 0.25;
    const std::array kinds{
        prometheus::protocol::SensorKind::imu,
        prometheus::protocol::SensorKind::gnss,
        prometheus::protocol::SensorKind::barometer,
        prometheus::protocol::SensorKind::radar_altimeter
    };
    for (std::size_t index = 0; index < kinds.size(); ++index) {
        navigation.diagnostics[index].kind = kinds[index];
        navigation.diagnostics[index].innovation_size = static_cast<std::uint8_t>(
            prometheus::protocol::sensor_dimension(kinds[index]));
    }
    prometheus::protocol::FlightTelemetry flight;
    flight.sequence = 11;
    flight.time_ns = 12;
    flight.mode = prometheus::protocol::FlightMode::powered_descent;
    flight.guidance_status = prometheus::protocol::GuidanceStatus::solved;
    flight.guidance_solve_status = prometheus::protocol::GuidanceStatus::shifted;
    flight.desired_thrust_n = {1.0, 2.0, 3.0};
    flight.objective = 4.0;
    prometheus::protocol::ActuatorCommand command;
    command.sequence = 13;
    command.command_time_ns = 14;
    command.valid_until_ns = 15;
    command.engines = {{0, true, 0.5, 0.02, -0.03}};
    std::stringstream output;
    prometheus::protocol::binary::write(output, navigation);
    prometheus::protocol::binary::write(output, flight);
    prometheus::protocol::binary::write(output, command);
    const auto decoded_navigation = prometheus::protocol::binary::read_navigation(output);
    const auto decoded_flight = prometheus::protocol::binary::read_flight(output);
    const auto decoded_command = prometheus::protocol::binary::read_command(output);
    EXPECT_EQ(decoded_navigation.position, navigation.position);
    EXPECT_EQ(decoded_navigation.covariance, navigation.covariance);
    EXPECT_EQ(decoded_flight.guidance_solve_status, flight.guidance_solve_status);
    EXPECT_EQ(decoded_flight.desired_thrust_n, flight.desired_thrust_n);
    ASSERT_EQ(decoded_command.engines.size(), 1U);
    EXPECT_DOUBLE_EQ(decoded_command.engines[0].gimbal_y_rad, command.engines[0].gimbal_y_rad);
    std::stringstream invalid("X");
    EXPECT_THROW(prometheus::protocol::binary::read_flight_input(invalid), std::invalid_argument);
}

TEST(Telemetry, CanonicalHashNormalizesNegativeZeroAndDetectsChanges) {
    const auto scenario = prometheus::test::scenario();
    std::vector<prometheus::sim::TelemetrySample> first(1);
    std::vector<prometheus::sim::TelemetrySample> second(1);
    first[0].state.position.x() = -0.0;
    second[0].state.position.x() = 0.0;
    prometheus::sim::TerminalReport terminal;
    EXPECT_EQ(prometheus::sim::canonical_hash(scenario, first, terminal),
              prometheus::sim::canonical_hash(scenario, second, terminal));
    second[0].state.position.x() = 1.0;
    EXPECT_NE(prometheus::sim::canonical_hash(scenario, first, terminal),
              prometheus::sim::canonical_hash(scenario, second, terminal));
}

TEST(Telemetry, CanonicalHashIncludesFlightTelemetryWhenEnabled) {
    auto scenario = prometheus::test::scenario();
    scenario.flight_control_enabled = true;
    std::vector<prometheus::sim::TelemetrySample> first(1);
    std::vector<prometheus::sim::TelemetrySample> second(1);
    first[0].flight = prometheus::protocol::FlightTelemetry{};
    second[0].flight = prometheus::protocol::FlightTelemetry{};
    prometheus::sim::TerminalReport terminal;
    EXPECT_EQ(prometheus::sim::canonical_hash(scenario, first, terminal),
              prometheus::sim::canonical_hash(scenario, second, terminal));
    second[0].flight->guidance_solve_status = prometheus::protocol::GuidanceStatus::timeout;
    EXPECT_NE(prometheus::sim::canonical_hash(scenario, first, terminal),
              prometheus::sim::canonical_hash(scenario, second, terminal));
}

TEST(Telemetry, CanonicalHashIncludesInjectedFaults) {
    const auto scenario = prometheus::test::scenario();
    std::vector<prometheus::sim::TelemetrySample> first(1);
    auto second = first;
    second[0].injected_fault_mask = static_cast<std::uint32_t>(prometheus::sim::InjectedFault::severe_wind);
    EXPECT_NE(prometheus::sim::canonical_hash(scenario, first, {}),
              prometheus::sim::canonical_hash(scenario, second, {}));
}

TEST(Telemetry, RejectsNonFiniteValues) {
    const auto scenario = prometheus::test::scenario();
    std::vector<prometheus::sim::TelemetrySample> samples(1);
    samples[0].state.position.x() = std::numeric_limits<double>::infinity();
    EXPECT_THROW(prometheus::sim::canonical_hash(scenario, samples, {}), std::runtime_error);
}

TEST(Telemetry, WritesReadableHdf5AndSummary) {
    auto scenario = prometheus::test::scenario();
    scenario.duration_ns = 50'000'000;
    scenario.severe_wind = true;
    prometheus::sim::Simulator simulator(scenario);
    prometheus::test::run(simulator);
    const auto result = simulator.result();
    EXPECT_EQ(result.navigation_mode_mask, 1U);
    EXPECT_EQ(result.injected_fault_mask,
              static_cast<std::uint32_t>(prometheus::sim::InjectedFault::severe_wind));
    const auto root = std::filesystem::temp_directory_path() / "prometheus_protocol_test";
    const auto hdf5_path = root / "telemetry.h5";
    const auto summary_path = root / "summary.json";
    prometheus::sim::write_hdf5(hdf5_path, scenario, simulator.telemetry(), result.terminal,
                                result.telemetry_hash);
    prometheus::sim::write_summary(summary_path, scenario, result);

    const hid_t file = H5Fopen(hdf5_path.string().c_str(), H5F_ACC_RDONLY, H5P_DEFAULT);
    ASSERT_GE(file, 0);
    const hid_t values = H5Dopen2(file, "time_ns", H5P_DEFAULT);
    ASSERT_GE(values, 0);
    const hid_t space = H5Dget_space(values);
    hsize_t dimensions[1]{};
    EXPECT_EQ(H5Sget_simple_extent_dims(space, dimensions, nullptr), 1);
    EXPECT_EQ(dimensions[0], simulator.telemetry().size());
    H5Sclose(space);
    H5Dclose(values);

    const hid_t covariance_values = H5Dopen2(file, "navigation_covariance", H5P_DEFAULT);
    ASSERT_GE(covariance_values, 0);
    const hid_t covariance_space = H5Dget_space(covariance_values);
    hsize_t covariance_dimensions[3]{};
    EXPECT_EQ(H5Sget_simple_extent_dims(covariance_space, covariance_dimensions, nullptr), 3);
    EXPECT_EQ(covariance_dimensions[0], simulator.telemetry().size());
    EXPECT_EQ(covariance_dimensions[1], 15U);
    EXPECT_EQ(covariance_dimensions[2], 15U);
    H5Sclose(covariance_space);
    H5Dclose(covariance_values);

    const hid_t sensor_values = H5Dopen2(file, "sensor_values", H5P_DEFAULT);
    ASSERT_GE(sensor_values, 0);
    const hid_t sensor_space = H5Dget_space(sensor_values);
    hsize_t sensor_dimensions[2]{};
    EXPECT_EQ(H5Sget_simple_extent_dims(sensor_space, sensor_dimensions, nullptr), 2);
    EXPECT_EQ(sensor_dimensions[0], simulator.telemetry().size());
    EXPECT_EQ(sensor_dimensions[1], 6U);
    H5Sclose(sensor_space);
    H5Dclose(sensor_values);

    const hid_t flight_values = H5Dopen2(file, "guidance_constraint_margin", H5P_DEFAULT);
    ASSERT_GE(flight_values, 0);
    const hid_t flight_space = H5Dget_space(flight_values);
    hsize_t flight_dimensions[2]{};
    EXPECT_EQ(H5Sget_simple_extent_dims(flight_space, flight_dimensions, nullptr), 2);
    EXPECT_EQ(flight_dimensions[0], simulator.telemetry().size());
    EXPECT_EQ(flight_dimensions[1], 8U);
    H5Sclose(flight_space);
    H5Dclose(flight_values);

    const hid_t solve_status_values = H5Dopen2(file, "guidance_solve_status", H5P_DEFAULT);
    ASSERT_GE(solve_status_values, 0);
    H5Dclose(solve_status_values);

    const hid_t injected_fault_values = H5Dopen2(file, "injected_fault_mask", H5P_DEFAULT);
    ASSERT_GE(injected_fault_values, 0);
    H5Dclose(injected_fault_values);
    EXPECT_GT(H5Aexists(file, "injected_fault_labels"), 0);

    const hid_t attribute = H5Aopen(file, "telemetry_hash", H5P_DEFAULT);
    ASSERT_GE(attribute, 0);
    const hid_t type = H5Aget_type(attribute);
    std::vector<char> hash(H5Tget_size(type), '\0');
    EXPECT_GE(H5Aread(attribute, type, hash.data()), 0);
    EXPECT_EQ(std::string(hash.data()), result.telemetry_hash);
    H5Tclose(type);
    H5Aclose(attribute);
    H5Fclose(file);

    std::ifstream summary(summary_path);
    const std::string text((std::istreambuf_iterator<char>(summary)), std::istreambuf_iterator<char>());
    EXPECT_NE(text.find(result.telemetry_hash), std::string::npos);
    EXPECT_NE(text.find("\"sample_count\": 10"), std::string::npos);
}
