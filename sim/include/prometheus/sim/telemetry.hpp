#pragma once

#include <prometheus/sim/types.hpp>

#include <filesystem>
#include <string>

namespace prometheus::sim {

std::string canonical_hash(const Scenario& scenario, const std::vector<TelemetrySample>& samples, const TerminalReport& terminal);
void write_hdf5(const std::filesystem::path& path, const Scenario& scenario, const std::vector<TelemetrySample>& samples,
                const TerminalReport& terminal, const std::string& hash);
void write_summary(const std::filesystem::path& path, const Scenario& scenario, const SimulationResult& result);

}
