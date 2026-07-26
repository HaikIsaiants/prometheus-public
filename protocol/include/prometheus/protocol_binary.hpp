#pragma once

#include <prometheus/protocol.hpp>

#include <istream>
#include <optional>
#include <ostream>
#include <variant>

namespace prometheus::protocol::binary {

using FlightInput = std::variant<SensorEnvelope, ActuatorAcknowledgement>;

std::optional<FlightInput> read_flight_input(std::istream& stream);
NavigationTelemetry read_navigation(std::istream& stream);
FlightTelemetry read_flight(std::istream& stream);
ActuatorCommand read_command(std::istream& stream);
void write(std::ostream& stream, const SensorEnvelope& message);
void write(std::ostream& stream, const ActuatorAcknowledgement& message);
void write(std::ostream& stream, const NavigationTelemetry& message);
void write(std::ostream& stream, const FlightTelemetry& message);
void write(std::ostream& stream, const ActuatorCommand& message);

}
