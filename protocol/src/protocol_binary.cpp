#include <prometheus/protocol_binary.hpp>

#include <bit>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <type_traits>

namespace prometheus::protocol::binary {
namespace {

constexpr std::uint32_t maximum_engine_count = 1024;

void write_bytes(std::ostream& stream, const char* data, std::size_t size) {
    stream.write(data, static_cast<std::streamsize>(size));
    if (!stream) {
        throw std::runtime_error("binary protocol write failed");
    }
}

void read_bytes(std::istream& stream, char* data, std::size_t size) {
    if (!stream.read(data, static_cast<std::streamsize>(size))) {
        throw std::runtime_error("truncated binary protocol message");
    }
}

template <typename T>
void write_integer(std::ostream& stream, T value) {
    using U = std::make_unsigned_t<T>;
    const U bits = std::bit_cast<U>(value);
    char data[sizeof(T)];
    // Integers use little-endian bytes for platform-stable wire data.
    for (std::size_t index = 0; index < sizeof(T); ++index) {
        data[index] = std::bit_cast<char>(static_cast<std::uint8_t>(bits >> (index * 8U)));
    }
    write_bytes(stream, data, sizeof(data));
}

template <typename T>
T read_integer(std::istream& stream) {
    using U = std::make_unsigned_t<T>;
    char data[sizeof(T)];
    read_bytes(stream, data, sizeof(data));
    U bits{};
    for (std::size_t index = 0; index < sizeof(T); ++index) {
        bits |= static_cast<U>(static_cast<unsigned char>(data[index])) << (index * 8U);
    }
    return std::bit_cast<T>(bits);
}

void write_bool(std::ostream& stream, bool value) {
    write_integer(stream, static_cast<std::uint8_t>(value));
}

bool read_bool(std::istream& stream) {
    const auto value = read_integer<std::uint8_t>(stream);
    if (value > 1) {
        throw std::invalid_argument("invalid binary protocol flag");
    }
    return value == 1;
}

void write_double(std::ostream& stream, double value) {
    if (!std::isfinite(value)) {
        throw std::invalid_argument("non-finite binary protocol value");
    }
    write_integer(stream, std::bit_cast<std::uint64_t>(value));
}

double read_double(std::istream& stream) {
    const double value = std::bit_cast<double>(read_integer<std::uint64_t>(stream));
    if (!std::isfinite(value)) {
        throw std::invalid_argument("non-finite binary protocol value");
    }
    return value;
}

template <typename E>
void write_enum(std::ostream& stream, E value, std::uint8_t maximum) {
    const auto encoded = static_cast<std::underlying_type_t<E>>(value);
    if (encoded < 0 || encoded > maximum) {
        throw std::invalid_argument("invalid binary protocol enum");
    }
    write_integer(stream, static_cast<std::uint8_t>(encoded));
}

template <typename E>
E read_enum(std::istream& stream, std::uint8_t maximum) {
    const auto value = read_integer<std::uint8_t>(stream);
    if (value > maximum) {
        throw std::invalid_argument("invalid binary protocol enum");
    }
    return static_cast<E>(value);
}

template <std::size_t Size>
void write_array(std::ostream& stream, const std::array<double, Size>& values) {
    for (const double value : values) {
        write_double(stream, value);
    }
}

template <std::size_t Size>
void read_array(std::istream& stream, std::array<double, Size>& values) {
    for (double& value : values) {
        value = read_double(stream);
    }
}

void write_tag(std::ostream& stream, char tag) {
    write_bytes(stream, &tag, 1);
}

char read_tag(std::istream& stream) {
    char tag{};
    read_bytes(stream, &tag, 1);
    return tag;
}

void expect_tag(std::istream& stream, char expected) {
    if (read_tag(stream) != expected) {
        throw std::invalid_argument("unexpected binary protocol tag");
    }
}

SensorEnvelope read_sensor_body(std::istream& stream) {
    SensorEnvelope message;
    message.sequence = read_integer<Sequence>(stream);
    message.sample_time_ns = read_integer<TimeNs>(stream);
    message.publish_time_ns = read_integer<TimeNs>(stream);
    message.kind = read_enum<SensorKind>(stream, static_cast<std::uint8_t>(SensorKind::radar_altimeter));
    read_array(stream, message.values);
    return message;
}

ActuatorAcknowledgement read_acknowledgement_body(std::istream& stream) {
    ActuatorAcknowledgement message;
    message.sequence = read_integer<Sequence>(stream);
    message.time_ns = read_integer<TimeNs>(stream);
    const auto count = read_integer<std::uint32_t>(stream);
    if (count > maximum_engine_count) {
        throw std::invalid_argument("invalid binary protocol engine count");
    }
    message.engines.reserve(count);
    for (std::uint32_t index = 0; index < count; ++index) {
        EngineAcknowledgement engine;
        engine.engine_id = read_integer<std::uint32_t>(stream);
        engine.ignited = read_bool(stream);
        engine.throttle = read_double(stream);
        engine.gimbal_x_rad = read_double(stream);
        engine.gimbal_y_rad = read_double(stream);
        engine.saturated = read_bool(stream);
        engine.faulted = read_bool(stream);
        message.engines.push_back(engine);
    }
    return message;
}

void write_engine_count(std::ostream& stream, std::size_t count) {
    if (count > maximum_engine_count) {
        throw std::invalid_argument("invalid binary protocol engine count");
    }
    write_integer(stream, static_cast<std::uint32_t>(count));
}

}

std::optional<FlightInput> read_flight_input(std::istream& stream) {
    const int next = stream.get();
    if (next == std::char_traits<char>::eof()) {
        return std::nullopt;
    }
    if (next == 'S') {
        return FlightInput{read_sensor_body(stream)};
    }
    if (next == 'A') {
        return FlightInput{read_acknowledgement_body(stream)};
    }
    throw std::invalid_argument("unexpected binary protocol tag");
}

NavigationTelemetry read_navigation(std::istream& stream) {
    expect_tag(stream, 'N');
    NavigationTelemetry message;
    message.sequence = read_integer<Sequence>(stream);
    message.time_ns = read_integer<TimeNs>(stream);
    message.valid = read_bool(stream);
    message.mode = read_enum<NavigationMode>(stream, static_cast<std::uint8_t>(NavigationMode::invalid));
    read_array(stream, message.position);
    read_array(stream, message.velocity);
    read_array(stream, message.accel_bias);
    read_array(stream, message.gyro_bias);
    read_array(stream, message.attitude_nb);
    read_array(stream, message.covariance);
    const std::array<SensorKind, 4> kinds{
        SensorKind::imu,
        SensorKind::gnss,
        SensorKind::barometer,
        SensorKind::radar_altimeter
    };
    for (std::size_t index = 0; index < message.diagnostics.size(); ++index) {
        auto& diagnostic = message.diagnostics[index];
        diagnostic.kind = read_enum<SensorKind>(stream, static_cast<std::uint8_t>(SensorKind::radar_altimeter));
        diagnostic.health = read_enum<SensorHealth>(stream, static_cast<std::uint8_t>(SensorHealth::failed));
        diagnostic.data_age_ns = read_integer<TimeNs>(stream);
        diagnostic.nis = read_double(stream);
        diagnostic.innovation_size = read_integer<std::uint8_t>(stream);
        read_array(stream, diagnostic.innovation);
        diagnostic.accepted_count = read_integer<Sequence>(stream);
        diagnostic.rejected_count = read_integer<Sequence>(stream);
        if (diagnostic.kind != kinds[index] || diagnostic.innovation_size > sensor_dimension(diagnostic.kind)) {
            throw std::invalid_argument("invalid binary navigation diagnostic");
        }
    }
    return message;
}

FlightTelemetry read_flight(std::istream& stream) {
    expect_tag(stream, 'F');
    FlightTelemetry message;
    message.sequence = read_integer<Sequence>(stream);
    message.time_ns = read_integer<TimeNs>(stream);
    message.mode = read_enum<FlightMode>(stream, static_cast<std::uint8_t>(FlightMode::failure_declaration));
    message.guidance_status = read_enum<GuidanceStatus>(stream, static_cast<std::uint8_t>(GuidanceStatus::timeout));
    message.guidance_solve_status = read_enum<GuidanceStatus>(stream, static_cast<std::uint8_t>(GuidanceStatus::timeout));
    message.faults = read_integer<std::uint32_t>(stream);
    read_array(stream, message.desired_thrust_n);
    read_array(stream, message.target_attitude_nb);
    read_array(stream, message.constraint_margin);
    message.objective = read_double(stream);
    message.iterations = read_integer<std::uint32_t>(stream);
    message.guidance_updates = read_integer<Sequence>(stream);
    message.control_saturated = read_bool(stream);
    message.thrust_residual = read_double(stream);
    return message;
}

ActuatorCommand read_command(std::istream& stream) {
    expect_tag(stream, 'C');
    ActuatorCommand message;
    message.sequence = read_integer<Sequence>(stream);
    message.command_time_ns = read_integer<TimeNs>(stream);
    message.valid_until_ns = read_integer<TimeNs>(stream);
    const auto count = read_integer<std::uint32_t>(stream);
    if (count > maximum_engine_count) {
        throw std::invalid_argument("invalid binary protocol engine count");
    }
    message.engines.reserve(count);
    for (std::uint32_t index = 0; index < count; ++index) {
        EngineCommand engine;
        engine.engine_id = read_integer<std::uint32_t>(stream);
        engine.ignite = read_bool(stream);
        engine.throttle = read_double(stream);
        engine.gimbal_x_rad = read_double(stream);
        engine.gimbal_y_rad = read_double(stream);
        message.engines.push_back(engine);
    }
    return message;
}

void write(std::ostream& stream, const SensorEnvelope& message) {
    write_tag(stream, 'S');
    write_integer(stream, message.sequence);
    write_integer(stream, message.sample_time_ns);
    write_integer(stream, message.publish_time_ns);
    write_enum(stream, message.kind, static_cast<std::uint8_t>(SensorKind::radar_altimeter));
    write_array(stream, message.values);
}

void write(std::ostream& stream, const ActuatorAcknowledgement& message) {
    write_tag(stream, 'A');
    write_integer(stream, message.sequence);
    write_integer(stream, message.time_ns);
    write_engine_count(stream, message.engines.size());
    for (const auto& engine : message.engines) {
        write_integer(stream, engine.engine_id);
        write_bool(stream, engine.ignited);
        write_double(stream, engine.throttle);
        write_double(stream, engine.gimbal_x_rad);
        write_double(stream, engine.gimbal_y_rad);
        write_bool(stream, engine.saturated);
        write_bool(stream, engine.faulted);
    }
}

void write(std::ostream& stream, const NavigationTelemetry& message) {
    write_tag(stream, 'N');
    write_integer(stream, message.sequence);
    write_integer(stream, message.time_ns);
    write_bool(stream, message.valid);
    write_enum(stream, message.mode, static_cast<std::uint8_t>(NavigationMode::invalid));
    write_array(stream, message.position);
    write_array(stream, message.velocity);
    write_array(stream, message.accel_bias);
    write_array(stream, message.gyro_bias);
    write_array(stream, message.attitude_nb);
    write_array(stream, message.covariance);
    const std::array<SensorKind, 4> kinds{
        SensorKind::imu,
        SensorKind::gnss,
        SensorKind::barometer,
        SensorKind::radar_altimeter
    };
    for (std::size_t index = 0; index < message.diagnostics.size(); ++index) {
        const auto& diagnostic = message.diagnostics[index];
        if (diagnostic.kind != kinds[index] || diagnostic.innovation_size > sensor_dimension(diagnostic.kind)) {
            throw std::invalid_argument("invalid binary navigation diagnostic");
        }
        write_enum(stream, diagnostic.kind, static_cast<std::uint8_t>(SensorKind::radar_altimeter));
        write_enum(stream, diagnostic.health, static_cast<std::uint8_t>(SensorHealth::failed));
        write_integer(stream, diagnostic.data_age_ns);
        write_double(stream, diagnostic.nis);
        write_integer(stream, diagnostic.innovation_size);
        write_array(stream, diagnostic.innovation);
        write_integer(stream, diagnostic.accepted_count);
        write_integer(stream, diagnostic.rejected_count);
    }
}

void write(std::ostream& stream, const FlightTelemetry& message) {
    write_tag(stream, 'F');
    write_integer(stream, message.sequence);
    write_integer(stream, message.time_ns);
    write_enum(stream, message.mode, static_cast<std::uint8_t>(FlightMode::failure_declaration));
    write_enum(stream, message.guidance_status, static_cast<std::uint8_t>(GuidanceStatus::timeout));
    write_enum(stream, message.guidance_solve_status, static_cast<std::uint8_t>(GuidanceStatus::timeout));
    write_integer(stream, message.faults);
    write_array(stream, message.desired_thrust_n);
    write_array(stream, message.target_attitude_nb);
    write_array(stream, message.constraint_margin);
    write_double(stream, message.objective);
    write_integer(stream, message.iterations);
    write_integer(stream, message.guidance_updates);
    write_bool(stream, message.control_saturated);
    write_double(stream, message.thrust_residual);
}

void write(std::ostream& stream, const ActuatorCommand& message) {
    write_tag(stream, 'C');
    write_integer(stream, message.sequence);
    write_integer(stream, message.command_time_ns);
    write_integer(stream, message.valid_until_ns);
    write_engine_count(stream, message.engines.size());
    for (const auto& engine : message.engines) {
        write_integer(stream, engine.engine_id);
        write_bool(stream, engine.ignite);
        write_double(stream, engine.throttle);
        write_double(stream, engine.gimbal_x_rad);
        write_double(stream, engine.gimbal_y_rad);
    }
}

}
