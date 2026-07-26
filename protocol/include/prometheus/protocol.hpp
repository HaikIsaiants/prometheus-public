#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace prometheus::protocol {

using TimeNs = std::int64_t;
using Sequence = std::uint64_t;

enum class SensorKind {
    clock,
    imu,
    gnss,
    barometer,
    radar_altimeter
};

enum class SensorHealth {
    uninitialized,
    healthy,
    degraded,
    failed
};

enum class NavigationMode {
    initializing,
    nominal,
    altitude_aided,
    inertial_only,
    invalid
};

enum class FlightMode {
    initialization,
    navigation_convergence,
    ignition,
    powered_descent,
    terminal_descent,
    touchdown,
    failure_declaration
};

enum class GuidanceStatus {
    uninitialized,
    solved,
    shifted,
    braking,
    infeasible,
    timeout
};

enum class FlightFault : std::uint32_t {
    sensor_timeout = 1U << 0U,
    excessive_innovation = 1U << 1U,
    thrust_residual = 1U << 2U,
    actuator_saturation = 1U << 3U,
    guidance_infeasible = 1U << 4U
};

struct SensorEnvelope {
    Sequence sequence{};
    TimeNs sample_time_ns{};
    TimeNs publish_time_ns{};
    SensorKind kind{SensorKind::clock};
    std::array<double, 6> values{};
};

struct EngineCommand {
    std::uint32_t engine_id{};
    bool ignite{};
    double throttle{};
    double gimbal_x_rad{};
    double gimbal_y_rad{};
};

struct ActuatorCommand {
    Sequence sequence{};
    TimeNs command_time_ns{};
    TimeNs valid_until_ns{};
    std::vector<EngineCommand> engines;
};

struct EngineAcknowledgement {
    std::uint32_t engine_id{};
    bool ignited{};
    double throttle{};
    double gimbal_x_rad{};
    double gimbal_y_rad{};
    bool saturated{};
    bool faulted{};
};

struct ActuatorAcknowledgement {
    Sequence sequence{};
    TimeNs time_ns{};
    std::vector<EngineAcknowledgement> engines;
};

struct SensorDiagnostic {
    SensorKind kind{};
    SensorHealth health{};
    TimeNs data_age_ns{};
    double nis{};
    std::uint8_t innovation_size{};
    std::array<double, 6> innovation{};
    Sequence accepted_count{};
    Sequence rejected_count{};
};

struct NavigationTelemetry {
    Sequence sequence{};
    TimeNs time_ns{};
    bool valid{};
    NavigationMode mode{NavigationMode::initializing};
    std::array<double, 3> position{};
    std::array<double, 3> velocity{};
    std::array<double, 3> accel_bias{};
    std::array<double, 3> gyro_bias{};
    std::array<double, 4> attitude_nb{1.0, 0.0, 0.0, 0.0};
    std::array<double, 225> covariance{};
    std::array<SensorDiagnostic, 4> diagnostics{};
};

struct FlightTelemetry {
    Sequence sequence{};
    TimeNs time_ns{};
    FlightMode mode{FlightMode::initialization};
    GuidanceStatus guidance_status{GuidanceStatus::uninitialized};
    GuidanceStatus guidance_solve_status{GuidanceStatus::uninitialized};
    std::uint32_t faults{};
    std::array<double, 3> desired_thrust_n{};
    std::array<double, 4> target_attitude_nb{1.0, 0.0, 0.0, 0.0};
    std::array<double, 8> constraint_margin{};
    double objective{};
    std::uint32_t iterations{};
    Sequence guidance_updates{};
    bool control_saturated{};
    double thrust_residual{};
};

std::string encode(const SensorEnvelope& message);
std::string encode(const ActuatorCommand& message);
std::string encode(const ActuatorAcknowledgement& message);
std::string encode(const NavigationTelemetry& message);
std::string encode(const FlightTelemetry& message);
SensorEnvelope decode_sensor(const std::string& line);
ActuatorCommand decode_command(const std::string& line);
ActuatorAcknowledgement decode_acknowledgement(const std::string& line);
NavigationTelemetry decode_navigation(const std::string& line);
FlightTelemetry decode_flight(const std::string& line);
std::size_t sensor_dimension(SensorKind kind);
std::string sensor_name(SensorKind kind);
std::string sensor_health_name(SensorHealth health);
std::string navigation_mode_name(NavigationMode mode);
std::string flight_mode_name(FlightMode mode);
std::string guidance_status_name(GuidanceStatus status);

}
