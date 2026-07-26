#include <prometheus/protocol.hpp>
#include <prometheus/protocol_binary.hpp>
#include <prometheus/flight/executive.hpp>
#include <prometheus/navigation/filter.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#include <windows.h>
#include <avrt.h>
#endif

namespace {

struct Arguments {
    std::size_t engine_count{1};
    double throttle{};
    double gimbal_x{};
    double gimbal_y{};
    prometheus::protocol::TimeNs step_ns{5'000'000};
    double gravity{9.80665};
    bool closed_loop{};
    bool asynchronous_guidance{};
    bool mmcss_flight_loop{};
    bool binary{};
    std::uintptr_t main_affinity_mask{};
    std::uintptr_t guidance_affinity_mask{};
    double engine_max_thrust{20'000.0};
    double minimum_throttle{0.1};
    double maximum_throttle{1.0};
    double gimbal_limit{0.17453292519943295};
    double throttle_slew{1.0};
    double gimbal_slew{0.5};
    double specific_impulse{300.0};
    double dry_mass{1000.0};
    double propellant_mass{100.0};
    double lever_arm{1.0};
    prometheus::protocol::TimeNs guidance_period_ns{50'000'000};
    prometheus::protocol::TimeNs guidance_timeout_start_ns{-1};
    prometheus::protocol::TimeNs guidance_timeout_end_ns{-1};
    double guidance_time_limit_s{};
    std::size_t guidance_max_iterations{1000};
    std::size_t horizon_steps{20};
    double horizon_step{0.5};
    prometheus::flight::Vector3 target_position{prometheus::flight::Vector3::Zero()};
    prometheus::flight::Vector3 target_velocity{0.0, 0.0, -0.5};
    double maximum_tilt{0.2617993877991494};
    double lateral_acceleration{4.0};
    double glide_slope{0.5};
    double fuel_reserve{0.03};
    double terminal_horizontal_position{2.0};
    double terminal_horizontal_speed{1.0};
    double terminal_vertical_speed{2.0};
    double terminal_descent_altitude{20.0};
    double touchdown_altitude{};
};

Arguments arguments(int argc, char** argv) {
    Arguments result;
    for (int index = 1; index < argc; ++index) {
        const std::string name = argv[index];
        if (name == "--closed-loop") {
            result.closed_loop = true;
            continue;
        }
        if (name == "--binary") {
            result.binary = true;
            continue;
        }
        if (name == "--async-guidance") {
            result.asynchronous_guidance = true;
            continue;
        }
        if (name == "--mmcss-flight-loop") {
            result.mmcss_flight_loop = true;
            continue;
        }
        if (index + 1 >= argc) {
            throw std::invalid_argument("invalid flight computer arguments");
        }
        const std::string value = argv[++index];
        if (name == "--engine-count") {
            result.engine_count = std::stoull(value);
        } else if (name == "--throttle") {
            result.throttle = std::stod(value);
        } else if (name == "--gimbal-x") {
            result.gimbal_x = std::stod(value);
        } else if (name == "--gimbal-y") {
            result.gimbal_y = std::stod(value);
        } else if (name == "--step-ns") {
            result.step_ns = std::stoll(value);
        } else if (name == "--gravity") {
            result.gravity = std::stod(value);
        } else if (name == "--engine-max-thrust") {
            result.engine_max_thrust = std::stod(value);
        } else if (name == "--minimum-throttle") {
            result.minimum_throttle = std::stod(value);
        } else if (name == "--maximum-throttle") {
            result.maximum_throttle = std::stod(value);
        } else if (name == "--gimbal-limit") {
            result.gimbal_limit = std::stod(value);
        } else if (name == "--throttle-slew") {
            result.throttle_slew = std::stod(value);
        } else if (name == "--gimbal-slew") {
            result.gimbal_slew = std::stod(value);
        } else if (name == "--specific-impulse") {
            result.specific_impulse = std::stod(value);
        } else if (name == "--dry-mass") {
            result.dry_mass = std::stod(value);
        } else if (name == "--propellant-mass") {
            result.propellant_mass = std::stod(value);
        } else if (name == "--lever-arm") {
            result.lever_arm = std::stod(value);
        } else if (name == "--guidance-period-ns") {
            result.guidance_period_ns = std::stoll(value);
        } else if (name == "--guidance-timeout-start-ns") {
            result.guidance_timeout_start_ns = std::stoll(value);
        } else if (name == "--guidance-timeout-end-ns") {
            result.guidance_timeout_end_ns = std::stoll(value);
        } else if (name == "--guidance-time-limit") {
            result.guidance_time_limit_s = std::stod(value);
        } else if (name == "--guidance-max-iterations") {
            result.guidance_max_iterations = std::stoull(value);
        } else if (name == "--main-affinity-mask") {
            result.main_affinity_mask = std::stoull(value, nullptr, 0);
        } else if (name == "--guidance-affinity-mask") {
            result.guidance_affinity_mask = std::stoull(value, nullptr, 0);
        } else if (name == "--horizon-steps") {
            result.horizon_steps = std::stoull(value);
        } else if (name == "--horizon-step") {
            result.horizon_step = std::stod(value);
        } else if (name == "--target-x") {
            result.target_position.x() = std::stod(value);
        } else if (name == "--target-y") {
            result.target_position.y() = std::stod(value);
        } else if (name == "--target-z") {
            result.target_position.z() = std::stod(value);
        } else if (name == "--target-vx") {
            result.target_velocity.x() = std::stod(value);
        } else if (name == "--target-vy") {
            result.target_velocity.y() = std::stod(value);
        } else if (name == "--target-vz") {
            result.target_velocity.z() = std::stod(value);
        } else if (name == "--maximum-tilt") {
            result.maximum_tilt = std::stod(value);
        } else if (name == "--lateral-acceleration") {
            result.lateral_acceleration = std::stod(value);
        } else if (name == "--glide-slope") {
            result.glide_slope = std::stod(value);
        } else if (name == "--fuel-reserve") {
            result.fuel_reserve = std::stod(value);
        } else if (name == "--terminal-horizontal-position") {
            result.terminal_horizontal_position = std::stod(value);
        } else if (name == "--terminal-horizontal-speed") {
            result.terminal_horizontal_speed = std::stod(value);
        } else if (name == "--terminal-vertical-speed") {
            result.terminal_vertical_speed = std::stod(value);
        } else if (name == "--terminal-descent-altitude") {
            result.terminal_descent_altitude = std::stod(value);
        } else if (name == "--touchdown-altitude") {
            result.touchdown_altitude = std::stod(value);
        } else {
            throw std::invalid_argument("invalid flight computer argument");
        }
    }
    const bool timeout_disabled = result.guidance_timeout_start_ns == -1
                                  && result.guidance_timeout_end_ns == -1;
    const bool timeout_valid = result.step_ns > 0 && result.guidance_timeout_start_ns >= 0
                               && result.guidance_timeout_start_ns < result.guidance_timeout_end_ns
                               && result.guidance_timeout_start_ns % result.step_ns == 0
                               && result.guidance_timeout_end_ns % result.step_ns == 0;
    if (result.engine_count == 0 || result.step_ns <= 0 || !std::isfinite(result.gravity)
        || !std::isfinite(result.guidance_time_limit_s) || result.guidance_time_limit_s < 0.0
        || result.guidance_max_iterations == 0
        || (result.mmcss_flight_loop && !result.asynchronous_guidance)
        || (!timeout_disabled && !timeout_valid)) {
        throw std::invalid_argument("invalid flight computer configuration");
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
        HANDLE mmcss{};
        if (options.asynchronous_guidance) {
            if (options.main_affinity_mask != 0
                && !SetThreadAffinityMask(GetCurrentThread(), options.main_affinity_mask)) {
                throw std::runtime_error("unable to isolate flight loop");
            }
        }
        if (options.mmcss_flight_loop) {
            DWORD task_index{};
            mmcss = AvSetMmThreadCharacteristicsW(L"Pro Audio", &task_index);
            if (!mmcss || !AvSetMmThreadPriority(mmcss, AVRT_PRIORITY_CRITICAL)) {
                throw std::runtime_error("unable to prioritize flight loop");
            }
        }
#endif
        if (options.binary) {
            std::ios::sync_with_stdio(false);
            std::cin.tie(nullptr);
        }
        prometheus::navigation::NavigationConfig navigation_config;
        navigation_config.gravity = options.gravity;
        navigation_config.initial_standard_deviation << 2.0, 2.0, 2.0, 0.5, 0.5, 0.5,
            0.005235987755982988, 0.005235987755982988, 0.005235987755982988,
            0.1, 0.1, 0.1, 0.001, 0.001, 0.001;
        prometheus::navigation::NavigationFilter navigation(navigation_config);
        prometheus::flight::ExecutiveConfig executive_config;
#ifdef PROMETHEUS_FSW_RUST_BACKEND
        executive_config.backend = prometheus::flight::ExecutiveBackend::rust;
#elif defined(PROMETHEUS_FSW_COMPARE_BACKEND)
        executive_config.backend = prometheus::flight::ExecutiveBackend::compare;
#endif
        executive_config.control_period_ns = options.step_ns;
        executive_config.guidance_period_ns = options.guidance_period_ns;
        executive_config.asynchronous_guidance = options.asynchronous_guidance;
        executive_config.guidance_affinity_mask = options.guidance_affinity_mask;
        executive_config.terminal_descent_altitude_m = options.terminal_descent_altitude;
        executive_config.touchdown_altitude_m = options.touchdown_altitude;
        executive_config.guidance.horizon_steps = options.horizon_steps;
        executive_config.guidance.horizon_step_s = options.horizon_step;
        executive_config.guidance.solve_period_s = static_cast<double>(options.guidance_period_ns) * 1e-9;
        executive_config.guidance.solve_time_limit_s = options.guidance_time_limit_s;
        executive_config.guidance.maximum_iterations = options.guidance_max_iterations;
        executive_config.guidance.gravity = options.gravity;
        executive_config.guidance.specific_impulse_s = options.specific_impulse;
        executive_config.guidance.dry_mass_kg = options.dry_mass;
        executive_config.guidance.initial_propellant_kg = options.propellant_mass;
        executive_config.guidance.minimum_thrust_n = static_cast<double>(options.engine_count)
                                                     * options.engine_max_thrust * options.minimum_throttle;
        executive_config.guidance.maximum_thrust_n = static_cast<double>(options.engine_count)
                                                     * options.engine_max_thrust * options.maximum_throttle;
        executive_config.guidance.maximum_gimbal_rad = options.gimbal_limit;
        executive_config.guidance.maximum_tilt_rad = options.maximum_tilt;
        executive_config.guidance.throttle_slew_per_s = options.throttle_slew;
        executive_config.guidance.lateral_acceleration_mps2 = options.lateral_acceleration;
        executive_config.guidance.glide_slope = options.glide_slope;
        executive_config.guidance.fuel_reserve_fraction = options.fuel_reserve;
        executive_config.guidance.target_position = options.target_position;
        executive_config.guidance.target_velocity = options.target_velocity;
        executive_config.guidance.terminal_horizontal_position_m = options.terminal_horizontal_position;
        executive_config.guidance.terminal_horizontal_speed_mps = options.terminal_horizontal_speed;
        executive_config.guidance.terminal_vertical_speed_mps = options.terminal_vertical_speed;
        executive_config.control.engine_count = options.engine_count;
        executive_config.control.engine_maximum_thrust_n = options.engine_max_thrust;
        executive_config.control.minimum_throttle = options.minimum_throttle;
        executive_config.control.maximum_throttle = options.maximum_throttle;
        executive_config.control.maximum_gimbal_rad = options.gimbal_limit;
        executive_config.control.throttle_slew_per_s = options.throttle_slew;
        executive_config.control.gimbal_slew_radps = options.gimbal_slew;
        executive_config.control.control_step_s = static_cast<double>(options.step_ns) * 1e-9;
        executive_config.control.thrust_lever_arm_m = options.lever_arm;
        prometheus::flight::FlightExecutive executive(executive_config);
        prometheus::protocol::ActuatorAcknowledgement acknowledgement;
        prometheus::flight::Vector3 angular_rate{prometheus::flight::Vector3::Zero()};
        prometheus::flight::Vector3 specific_force{prometheus::flight::Vector3::Zero()};
        bool has_specific_force{};
        struct Response {
            prometheus::protocol::NavigationTelemetry navigation;
            std::optional<prometheus::protocol::FlightTelemetry> flight;
            prometheus::protocol::ActuatorCommand command;
        };
        const auto process_sensor = [&](const prometheus::protocol::SensorEnvelope& sensor) -> std::optional<Response> {
            // The clock envelope closes a sensor batch and advances one control tick.
            if (sensor.kind != prometheus::protocol::SensorKind::clock) {
                if (sensor.kind == prometheus::protocol::SensorKind::imu) {
                    specific_force = {sensor.values[0], sensor.values[1], sensor.values[2]};
                    angular_rate = {sensor.values[3], sensor.values[4], sensor.values[5]};
                    has_specific_force = true;
                }
                navigation.process(sensor);
                return std::nullopt;
            }
            navigation.tick(sensor.sample_time_ns);
            Response response;
            response.navigation = navigation.telemetry(sensor.sequence, sensor.sample_time_ns);
            if (options.closed_loop) {
                prometheus::flight::ExecutiveInput input;
                input.sequence = sensor.sequence;
                input.time_ns = sensor.sample_time_ns;
                input.navigation = response.navigation;
                input.angular_rate_b = angular_rate - navigation.state().gyroscope_bias;
                input.specific_force_b = specific_force - navigation.state().accelerometer_bias;
                input.specific_force_valid = has_specific_force
                                             && response.navigation.diagnostics[0].health
                                                    != prometheus::protocol::SensorHealth::failed;
                input.acknowledgement = acknowledgement;
                if (options.guidance_timeout_start_ns >= 0
                    && input.time_ns >= options.guidance_timeout_start_ns
                    && input.time_ns < options.guidance_timeout_end_ns) {
                    input.guidance_fault = prometheus::flight::GuidanceFault::timeout;
                }
                auto output = executive.step(input);
                response.flight = std::move(output.telemetry);
                response.command = std::move(output.command);
                return response;
            }
            response.command.sequence = sensor.sequence;
            response.command.command_time_ns = sensor.sample_time_ns;
            response.command.valid_until_ns = sensor.sample_time_ns + options.step_ns;
            response.command.engines.reserve(options.engine_count);
            for (std::size_t index = 0; index < options.engine_count; ++index) {
                response.command.engines.push_back({static_cast<std::uint32_t>(index), options.throttle > 0.0,
                                                    options.throttle, options.gimbal_x, options.gimbal_y});
            }
            return response;
        };
        if (options.binary) {
            while (auto message = prometheus::protocol::binary::read_flight_input(std::cin)) {
                if (const auto* value = std::get_if<prometheus::protocol::ActuatorAcknowledgement>(&*message)) {
                    acknowledgement = *value;
                    continue;
                }
                auto response = process_sensor(std::get<prometheus::protocol::SensorEnvelope>(*message));
                if (!response) {
                    continue;
                }
                prometheus::protocol::binary::write(std::cout, response->navigation);
                if (response->flight) {
                    prometheus::protocol::binary::write(std::cout, *response->flight);
                }
                prometheus::protocol::binary::write(std::cout, response->command);
                std::cout << std::flush;
            }
        } else {
            std::chrono::steady_clock::time_point compute_started;
            std::string line;
            while (std::getline(std::cin, line)) {
                const bool framed = line.starts_with("B ");
                std::vector<std::string> messages;
                if (framed) {
                    line.erase(0, 2);
                    std::replace(line.begin(), line.end(), '\x1e', '\n');
                    std::istringstream stream(line);
                    std::string message;
                    while (std::getline(stream, message)) {
                        messages.push_back(std::move(message));
                    }
                    compute_started = std::chrono::steady_clock::now();
                } else {
                    messages.push_back(std::move(line));
                }
                for (const auto& message : messages) {
                    line = message;
                    if (line.starts_with("A ")) {
                        if (!framed) {
                            compute_started = std::chrono::steady_clock::now();
                        }
                        acknowledgement = prometheus::protocol::decode_acknowledgement(line);
                        continue;
                    }
                    if (!line.starts_with("S ")) {
                        throw std::invalid_argument("unexpected flight computer input");
                    }
                    auto response = process_sensor(prometheus::protocol::decode_sensor(line));
                    if (!response) {
                        continue;
                    }
                    const auto navigation_message = prometheus::protocol::encode(response->navigation);
                    if (response->flight) {
                        const auto compute_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                            std::chrono::steady_clock::now() - compute_started).count();
                        std::cout << navigation_message << '\n' << prometheus::protocol::encode(*response->flight) << '\n'
                                  << prometheus::protocol::encode(response->command) << '\n';
                        if (options.asynchronous_guidance) {
                            std::cout << "G " << executive.guidance_count() << ' '
                                      << executive.guidance_deadline_overruns() << ' '
                                      << executive.guidance_drops() << ' ' << compute_ns << '\n';
                        }
                        std::cout << std::flush;
                        continue;
                    }
                    std::cout << navigation_message << '\n' << prometheus::protocol::encode(response->command) << '\n'
                              << std::flush;
                }
            }
        }
#ifdef _WIN32
        if (mmcss && !AvRevertMmThreadCharacteristics(mmcss)) {
            throw std::runtime_error("unable to release flight loop scheduler");
        }
#endif
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
