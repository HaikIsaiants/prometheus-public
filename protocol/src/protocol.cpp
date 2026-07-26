#include <prometheus/protocol.hpp>

#include <cmath>
#include <iomanip>
#include <locale>
#include <sstream>
#include <stdexcept>

namespace prometheus::protocol {
namespace {

void require_end(std::istringstream& stream) {
    stream >> std::ws;
    if (!stream.eof()) {
        throw std::invalid_argument("unexpected protocol data");
    }
}

int flag(bool value) {
    return value ? 1 : 0;
}

bool read_flag(std::istringstream& stream) {
    int value{};
    if (!(stream >> value) || (value != 0 && value != 1)) {
        throw std::invalid_argument("invalid protocol flag");
    }
    return value == 1;
}

void require_finite(double value) {
    if (!std::isfinite(value)) {
        throw std::invalid_argument("non-finite protocol value");
    }
}

template <std::size_t Size>
void validate_values(const std::array<double, Size>& values) {
    for (const double value : values) {
        require_finite(value);
    }
}

template <std::size_t Size>
void write_values(std::ostringstream& stream, const std::array<double, Size>& values) {
    for (const double value : values) {
        stream << ' ' << value;
    }
}

template <std::size_t Size>
void read_values(std::istringstream& stream, std::array<double, Size>& values) {
    for (double& value : values) {
        if (!(stream >> value)) {
            throw std::invalid_argument("invalid protocol values");
        }
        require_finite(value);
    }
}

// TODO: use lookup tables for the enum parsers
SensorKind sensor_kind(const std::string& name) {
    if (name == "CLOCK") {
        return SensorKind::clock;
    }
    if (name == "IMU") {
        return SensorKind::imu;
    }
    if (name == "GNSS") {
        return SensorKind::gnss;
    }
    if (name == "BAROMETER") {
        return SensorKind::barometer;
    }
    if (name == "RADAR_ALTIMETER") {
        return SensorKind::radar_altimeter;
    }
    throw std::invalid_argument("invalid sensor kind");
}

SensorHealth sensor_health(const std::string& name) {
    if (name == "UNINITIALIZED") {
        return SensorHealth::uninitialized;
    }
    if (name == "HEALTHY") {
        return SensorHealth::healthy;
    }
    if (name == "DEGRADED") {
        return SensorHealth::degraded;
    }
    if (name == "FAILED") {
        return SensorHealth::failed;
    }
    throw std::invalid_argument("invalid sensor health");
}

NavigationMode navigation_mode(const std::string& name) {
    if (name == "INITIALIZING") {
        return NavigationMode::initializing;
    }
    if (name == "NOMINAL") {
        return NavigationMode::nominal;
    }
    if (name == "ALTITUDE_AIDED") {
        return NavigationMode::altitude_aided;
    }
    if (name == "INERTIAL_ONLY") {
        return NavigationMode::inertial_only;
    }
    if (name == "INVALID") {
        return NavigationMode::invalid;
    }
    throw std::invalid_argument("invalid navigation mode");
}

FlightMode flight_mode(const std::string& name) {
    if (name == "INITIALIZATION") {
        return FlightMode::initialization;
    }
    if (name == "NAVIGATION_CONVERGENCE") {
        return FlightMode::navigation_convergence;
    }
    if (name == "IGNITION") {
        return FlightMode::ignition;
    }
    if (name == "POWERED_DESCENT") {
        return FlightMode::powered_descent;
    }
    if (name == "TERMINAL_DESCENT") {
        return FlightMode::terminal_descent;
    }
    if (name == "TOUCHDOWN") {
        return FlightMode::touchdown;
    }
    if (name == "FAILURE_DECLARATION") {
        return FlightMode::failure_declaration;
    }
    throw std::invalid_argument("invalid flight mode");
}

GuidanceStatus guidance_status(const std::string& name) {
    if (name == "UNINITIALIZED") {
        return GuidanceStatus::uninitialized;
    }
    if (name == "SOLVED") {
        return GuidanceStatus::solved;
    }
    if (name == "SHIFTED") {
        return GuidanceStatus::shifted;
    }
    if (name == "BRAKING") {
        return GuidanceStatus::braking;
    }
    if (name == "INFEASIBLE") {
        return GuidanceStatus::infeasible;
    }
    if (name == "TIMEOUT") {
        return GuidanceStatus::timeout;
    }
    throw std::invalid_argument("invalid guidance status");
}

void validate_navigation(const NavigationTelemetry& message) {
    validate_values(message.position);
    validate_values(message.velocity);
    validate_values(message.accel_bias);
    validate_values(message.gyro_bias);
    validate_values(message.attitude_nb);
    validate_values(message.covariance);
    const std::array<SensorKind, 4> expected{
        SensorKind::imu,
        SensorKind::gnss,
        SensorKind::barometer,
        SensorKind::radar_altimeter
    };
    for (std::size_t index = 0; index < message.diagnostics.size(); ++index) {
        const auto& diagnostic = message.diagnostics[index];
        if (diagnostic.kind != expected[index]) {
            throw std::invalid_argument("invalid navigation diagnostic order");
        }
        sensor_health_name(diagnostic.health);
        require_finite(diagnostic.nis);
        if (diagnostic.innovation_size > sensor_dimension(diagnostic.kind)) {
            throw std::invalid_argument("invalid navigation innovation size");
        }
        validate_values(diagnostic.innovation);
    }
    navigation_mode_name(message.mode);
}

void validate_flight(const FlightTelemetry& message) {
    flight_mode_name(message.mode);
    guidance_status_name(message.guidance_status);
    guidance_status_name(message.guidance_solve_status);
    validate_values(message.desired_thrust_n);
    validate_values(message.target_attitude_nb);
    validate_values(message.constraint_margin);
    require_finite(message.objective);
    require_finite(message.thrust_residual);
}

}

std::size_t sensor_dimension(SensorKind kind) {
    switch (kind) {
    case SensorKind::clock:
        return 3;
    case SensorKind::imu:
    case SensorKind::gnss:
        return 6;
    case SensorKind::barometer:
    case SensorKind::radar_altimeter:
        return 1;
    }
    throw std::invalid_argument("invalid sensor kind");
}

std::string sensor_name(SensorKind kind) {
    switch (kind) {
    case SensorKind::clock:
        return "CLOCK";
    case SensorKind::imu:
        return "IMU";
    case SensorKind::gnss:
        return "GNSS";
    case SensorKind::barometer:
        return "BAROMETER";
    case SensorKind::radar_altimeter:
        return "RADAR_ALTIMETER";
    }
    throw std::invalid_argument("invalid sensor kind");
}

std::string sensor_health_name(SensorHealth health) {
    switch (health) {
    case SensorHealth::uninitialized:
        return "UNINITIALIZED";
    case SensorHealth::healthy:
        return "HEALTHY";
    case SensorHealth::degraded:
        return "DEGRADED";
    case SensorHealth::failed:
        return "FAILED";
    }
    throw std::invalid_argument("invalid sensor health");
}

std::string navigation_mode_name(NavigationMode mode) {
    switch (mode) {
    case NavigationMode::initializing:
        return "INITIALIZING";
    case NavigationMode::nominal:
        return "NOMINAL";
    case NavigationMode::altitude_aided:
        return "ALTITUDE_AIDED";
    case NavigationMode::inertial_only:
        return "INERTIAL_ONLY";
    case NavigationMode::invalid:
        return "INVALID";
    }
    throw std::invalid_argument("invalid navigation mode");
}

std::string flight_mode_name(FlightMode mode) {
    switch (mode) {
    case FlightMode::initialization:
        return "INITIALIZATION";
    case FlightMode::navigation_convergence:
        return "NAVIGATION_CONVERGENCE";
    case FlightMode::ignition:
        return "IGNITION";
    case FlightMode::powered_descent:
        return "POWERED_DESCENT";
    case FlightMode::terminal_descent:
        return "TERMINAL_DESCENT";
    case FlightMode::touchdown:
        return "TOUCHDOWN";
    case FlightMode::failure_declaration:
        return "FAILURE_DECLARATION";
    }
    throw std::invalid_argument("invalid flight mode");
}

std::string guidance_status_name(GuidanceStatus status) {
    switch (status) {
    case GuidanceStatus::uninitialized:
        return "UNINITIALIZED";
    case GuidanceStatus::solved:
        return "SOLVED";
    case GuidanceStatus::shifted:
        return "SHIFTED";
    case GuidanceStatus::braking:
        return "BRAKING";
    case GuidanceStatus::infeasible:
        return "INFEASIBLE";
    case GuidanceStatus::timeout:
        return "TIMEOUT";
    }
    throw std::invalid_argument("invalid guidance status");
}

std::string encode(const SensorEnvelope& message) {
    std::ostringstream stream;
    stream.imbue(std::locale::classic());
    stream << std::setprecision(17) << "S " << message.sequence << ' ' << message.sample_time_ns << ' '
           << message.publish_time_ns << ' ' << sensor_name(message.kind);
    for (std::size_t index = 0; index < sensor_dimension(message.kind); ++index) {
        require_finite(message.values[index]);
        stream << ' ' << message.values[index];
    }
    return stream.str();
}

std::string encode(const ActuatorCommand& message) {
    std::ostringstream stream;
    stream.imbue(std::locale::classic());
    stream << std::setprecision(17) << "C " << message.sequence << ' ' << message.command_time_ns << ' '
           << message.valid_until_ns << ' ' << message.engines.size();
    for (const auto& engine : message.engines) {
        stream << ' ' << engine.engine_id << ' ' << flag(engine.ignite) << ' ' << engine.throttle << ' '
               << engine.gimbal_x_rad << ' ' << engine.gimbal_y_rad;
    }
    return stream.str();
}

std::string encode(const ActuatorAcknowledgement& message) {
    std::ostringstream stream;
    stream.imbue(std::locale::classic());
    stream << std::setprecision(17) << "A " << message.sequence << ' ' << message.time_ns << ' '
           << message.engines.size();
    for (const auto& engine : message.engines) {
        stream << ' ' << engine.engine_id << ' ' << flag(engine.ignited) << ' ' << engine.throttle << ' '
               << engine.gimbal_x_rad << ' ' << engine.gimbal_y_rad << ' ' << flag(engine.saturated) << ' '
               << flag(engine.faulted);
    }
    return stream.str();
}

std::string encode(const NavigationTelemetry& message) {
    validate_navigation(message);
    std::ostringstream stream;
    stream.imbue(std::locale::classic());
    stream << std::setprecision(17) << "N " << message.sequence << ' ' << message.time_ns << ' '
           << flag(message.valid) << ' ' << navigation_mode_name(message.mode);
    write_values(stream, message.position);
    write_values(stream, message.velocity);
    write_values(stream, message.accel_bias);
    write_values(stream, message.gyro_bias);
    write_values(stream, message.attitude_nb);
    write_values(stream, message.covariance);
    for (const auto& diagnostic : message.diagnostics) {
        stream << ' ' << sensor_name(diagnostic.kind) << ' ' << sensor_health_name(diagnostic.health) << ' '
               << diagnostic.data_age_ns << ' ' << diagnostic.nis << ' '
               << static_cast<unsigned int>(diagnostic.innovation_size);
        write_values(stream, diagnostic.innovation);
        stream << ' ' << diagnostic.accepted_count << ' ' << diagnostic.rejected_count;
    }
    return stream.str();
}

std::string encode(const FlightTelemetry& message) {
    validate_flight(message);
    std::ostringstream stream;
    stream.imbue(std::locale::classic());
    stream << std::setprecision(17) << "F " << message.sequence << ' ' << message.time_ns << ' '
           << flight_mode_name(message.mode) << ' ' << guidance_status_name(message.guidance_status) << ' '
           << guidance_status_name(message.guidance_solve_status) << ' ' << message.faults;
    write_values(stream, message.desired_thrust_n);
    write_values(stream, message.target_attitude_nb);
    write_values(stream, message.constraint_margin);
    stream << ' ' << message.objective << ' ' << message.iterations << ' ' << message.guidance_updates << ' '
           << flag(message.control_saturated) << ' ' << message.thrust_residual;
    return stream.str();
}

SensorEnvelope decode_sensor(const std::string& line) {
    std::istringstream stream(line);
    stream.imbue(std::locale::classic());
    std::string tag;
    std::string kind;
    SensorEnvelope message;
    if (!(stream >> tag >> message.sequence >> message.sample_time_ns >> message.publish_time_ns >> kind)
        || tag != "S") {
        throw std::invalid_argument("invalid sensor message");
    }
    message.kind = sensor_kind(kind);
    for (std::size_t index = 0; index < sensor_dimension(message.kind); ++index) {
        if (!(stream >> message.values[index]) || !std::isfinite(message.values[index])) {
            throw std::invalid_argument("invalid sensor message");
        }
    }
    require_end(stream);
    return message;
}

ActuatorCommand decode_command(const std::string& line) {
    std::istringstream stream(line);
    stream.imbue(std::locale::classic());
    std::string tag;
    std::size_t count{};
    ActuatorCommand message;
    if (!(stream >> tag >> message.sequence >> message.command_time_ns >> message.valid_until_ns >> count) || tag != "C") {
        throw std::invalid_argument("invalid command message");
    }
    message.engines.reserve(count);
    for (std::size_t index = 0; index < count; ++index) {
        EngineCommand engine;
        if (!(stream >> engine.engine_id)) {
            throw std::invalid_argument("invalid engine command");
        }
        engine.ignite = read_flag(stream);
        if (!(stream >> engine.throttle >> engine.gimbal_x_rad >> engine.gimbal_y_rad)) {
            throw std::invalid_argument("invalid engine command");
        }
        message.engines.push_back(engine);
    }
    require_end(stream);
    return message;
}

ActuatorAcknowledgement decode_acknowledgement(const std::string& line) {
    std::istringstream stream(line);
    stream.imbue(std::locale::classic());
    std::string tag;
    std::size_t count{};
    ActuatorAcknowledgement message;
    if (!(stream >> tag >> message.sequence >> message.time_ns >> count) || tag != "A") {
        throw std::invalid_argument("invalid acknowledgement message");
    }
    message.engines.reserve(count);
    for (std::size_t index = 0; index < count; ++index) {
        EngineAcknowledgement engine;
        if (!(stream >> engine.engine_id)) {
            throw std::invalid_argument("invalid engine acknowledgement");
        }
        engine.ignited = read_flag(stream);
        if (!(stream >> engine.throttle >> engine.gimbal_x_rad >> engine.gimbal_y_rad)) {
            throw std::invalid_argument("invalid engine acknowledgement");
        }
        engine.saturated = read_flag(stream);
        engine.faulted = read_flag(stream);
        message.engines.push_back(engine);
    }
    require_end(stream);
    return message;
}

NavigationTelemetry decode_navigation(const std::string& line) {
    std::istringstream stream(line);
    stream.imbue(std::locale::classic());
    std::string tag;
    std::string mode;
    NavigationTelemetry message;
    if (!(stream >> tag >> message.sequence >> message.time_ns) || tag != "N") {
        throw std::invalid_argument("invalid navigation telemetry");
    }
    message.valid = read_flag(stream);
    if (!(stream >> mode)) {
        throw std::invalid_argument("invalid navigation telemetry");
    }
    message.mode = navigation_mode(mode);
    read_values(stream, message.position);
    read_values(stream, message.velocity);
    read_values(stream, message.accel_bias);
    read_values(stream, message.gyro_bias);
    read_values(stream, message.attitude_nb);
    read_values(stream, message.covariance);
    for (auto& diagnostic : message.diagnostics) {
        std::string kind;
        std::string health;
        unsigned int innovation_size{};
        if (!(stream >> kind >> health >> diagnostic.data_age_ns >> diagnostic.nis >> innovation_size)
            || innovation_size > diagnostic.innovation.size()) {
            throw std::invalid_argument("invalid navigation diagnostic");
        }
        diagnostic.kind = sensor_kind(kind);
        diagnostic.health = sensor_health(health);
        diagnostic.innovation_size = static_cast<std::uint8_t>(innovation_size);
        require_finite(diagnostic.nis);
        read_values(stream, diagnostic.innovation);
        if (!(stream >> diagnostic.accepted_count >> diagnostic.rejected_count)) {
            throw std::invalid_argument("invalid navigation diagnostic");
        }
    }
    require_end(stream);
    validate_navigation(message);
    return message;
}

FlightTelemetry decode_flight(const std::string& line) {
    std::istringstream stream(line);
    stream.imbue(std::locale::classic());
    std::string tag;
    std::string mode;
    std::string status;
    std::string solve_status;
    FlightTelemetry message;
    if (!(stream >> tag >> message.sequence >> message.time_ns >> mode >> status >> solve_status >> message.faults)
        || tag != "F") {
        throw std::invalid_argument("invalid flight telemetry");
    }
    message.mode = flight_mode(mode);
    message.guidance_status = guidance_status(status);
    message.guidance_solve_status = guidance_status(solve_status);
    read_values(stream, message.desired_thrust_n);
    read_values(stream, message.target_attitude_nb);
    read_values(stream, message.constraint_margin);
    if (!(stream >> message.objective >> message.iterations >> message.guidance_updates)) {
        throw std::invalid_argument("invalid flight telemetry");
    }
    require_finite(message.objective);
    message.control_saturated = read_flag(stream);
    if (!(stream >> message.thrust_residual)) {
        throw std::invalid_argument("invalid flight telemetry");
    }
    require_finite(message.thrust_residual);
    require_end(stream);
    validate_flight(message);
    return message;
}

}
