#include <prometheus/protocol.hpp>
#include <prometheus/protocol_binary.hpp>
#include <prometheus/sim/scenario.hpp>
#include <prometheus/sim/simulator.hpp>
#include <prometheus/sim/telemetry.hpp>

#include <filesystem>
#include <iostream>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif

namespace {

struct Arguments {
    std::filesystem::path scenario;
    std::filesystem::path output;
    std::filesystem::path summary;
    bool interactive{};
    bool no_telemetry{};
    bool quiet_completion{};
    bool binary{};
};

Arguments arguments(int argc, char** argv) {
    Arguments result;
    for (int index = 1; index < argc; ++index) {
        const std::string name = argv[index];
        if (name == "--interactive") {
            result.interactive = true;
        } else if (name == "--no-telemetry") {
            result.no_telemetry = true;
        } else if (name == "--quiet-completion") {
            result.quiet_completion = true;
        } else if (name == "--binary") {
            result.binary = true;
        } else if (index + 1 < argc && name == "--scenario") {
            result.scenario = argv[++index];
        } else if (index + 1 < argc && name == "--output") {
            result.output = argv[++index];
        } else if (index + 1 < argc && name == "--summary") {
            result.summary = argv[++index];
        } else {
            throw std::invalid_argument("invalid simulator arguments");
        }
    }
    if (result.scenario.empty() || result.summary.empty() || (!result.no_telemetry && result.output.empty())
        || (result.binary && (!result.interactive || !result.quiet_completion))) {
        throw std::invalid_argument("scenario, summary, and telemetry output are required");
    }
    return result;
}

}

int main(int argc, char** argv) {
    try {
        const auto options = arguments(argc, argv);
#ifdef _WIN32
        if (options.binary
            && (_setmode(_fileno(stdin), _O_BINARY) == -1 || _setmode(_fileno(stdout), _O_BINARY) == -1)) {
            throw std::runtime_error("unable to configure binary protocol");
        }
#endif
        if (options.binary) {
            std::ios::sync_with_stdio(false);
            std::cin.tie(nullptr);
        }
        const auto scenario = prometheus::sim::load_scenario(options.scenario);
        prometheus::sim::Simulator simulator(scenario);

        while (!simulator.finished()) {
            if (options.interactive) {
                if (options.binary) {
                    prometheus::protocol::binary::write(std::cout, simulator.acknowledgement());
                    for (const auto& sensor : simulator.sensors()) {
                        prometheus::protocol::binary::write(std::cout, sensor);
                    }
                    std::cout << std::flush;
                    auto navigation = prometheus::protocol::binary::read_navigation(std::cin);
                    std::optional<prometheus::protocol::FlightTelemetry> flight;
                    if (scenario.flight_control_enabled) {
                        flight = prometheus::protocol::binary::read_flight(std::cin);
                    }
                    simulator.advance(prometheus::protocol::binary::read_command(std::cin),
                                      std::move(navigation), std::move(flight));
                } else {
                    std::cout << prometheus::protocol::encode(simulator.acknowledgement()) << '\n';
                    for (const auto& sensor : simulator.sensors()) {
                        std::cout << prometheus::protocol::encode(sensor) << '\n';
                    }
                    std::cout << std::flush;
                    std::string line;
                    if (!std::getline(std::cin, line)) {
                        throw std::runtime_error("flight computer disconnected");
                    }
                    const auto navigation = prometheus::protocol::decode_navigation(line);
                    std::optional<prometheus::protocol::FlightTelemetry> flight;
                    if (scenario.flight_control_enabled) {
                        if (!std::getline(std::cin, line)) {
                            throw std::runtime_error("flight computer disconnected");
                        }
                        flight = prometheus::protocol::decode_flight(line);
                    }
                    if (!std::getline(std::cin, line)) {
                        throw std::runtime_error("flight computer disconnected");
                    }
                    simulator.advance(prometheus::protocol::decode_command(line), navigation, std::move(flight));
                }
            } else {
                simulator.sensors();
                const auto sequence = static_cast<prometheus::protocol::Sequence>(simulator.state().time_ns
                                                                                  / scenario.step_ns);
                simulator.advance(prometheus::sim::configured_command(scenario, sequence, simulator.state().time_ns));
            }
        }

        const auto result = simulator.result();
        if (!options.no_telemetry) {
            prometheus::sim::write_hdf5(options.output, scenario, simulator.telemetry(), result.terminal,
                                        result.telemetry_hash);
        }
        prometheus::sim::write_summary(options.summary, scenario, result);
        if (!options.quiet_completion) {
            std::cout << "DONE " << result.telemetry_hash << ' ' << (result.terminal.touchdown ? 1 : 0) << ' '
                      << result.terminal.time_ns << '\n' << std::flush;
        }
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
