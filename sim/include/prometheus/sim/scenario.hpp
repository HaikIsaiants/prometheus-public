#pragma once

#include <prometheus/sim/types.hpp>

#include <filesystem>

namespace prometheus::sim {

Scenario load_scenario(const std::filesystem::path& path);
void validate_scenario(const Scenario& scenario);
protocol::ActuatorCommand configured_command(const Scenario& scenario, protocol::Sequence sequence, TimeNs time_ns);

}
