#include <prometheus/sim/scenario.hpp>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <map>
#include <optional>
#include <sstream>
#include <stdexcept>

namespace prometheus::sim {
namespace {

std::string trim(std::string value) {
    const auto first = value.find_first_not_of(" \t\r\n");
    if (first == std::string::npos) {
        return {};
    }
    const auto last = value.find_last_not_of(" \t\r\n");
    return value.substr(first, last - first + 1);
}

std::string take(std::map<std::string, std::string>& values, const std::string& key) {
    const auto found = values.find(key);
    if (found == values.end()) {
        throw std::invalid_argument("missing scenario field: " + key);
    }
    const auto value = found->second;
    values.erase(found);
    return value;
}

std::optional<std::string> take_optional(std::map<std::string, std::string>& values, const std::string& key) {
    const auto found = values.find(key);
    if (found == values.end()) {
        return std::nullopt;
    }
    const auto value = found->second;
    values.erase(found);
    return value;
}

std::vector<double> numbers(const std::string& value, std::size_t count) {
    std::istringstream stream(value);
    std::vector<double> result;
    std::string part;
    while (std::getline(stream, part, ',')) {
        result.push_back(std::stod(trim(part)));
    }
    if (result.size() != count) {
        throw std::invalid_argument("invalid scenario vector");
    }
    return result;
}

Vector3 vector3(const std::string& value) {
    const auto parsed = numbers(value, 3);
    return {parsed[0], parsed[1], parsed[2]};
}

Eigen::Vector2d vector2(const std::string& value) {
    const auto parsed = numbers(value, 2);
    return {parsed[0], parsed[1]};
}

Quaternion quaternion(const std::string& value) {
    const auto parsed = numbers(value, 4);
    return {parsed[0], parsed[1], parsed[2], parsed[3]};
}

bool finite(const Vector3& value) {
    return value.array().isFinite().all();
}

void sensor_config(std::map<std::string, std::string>& values, const std::string& prefix,
                   SensorModelConfig& config, std::size_t dimension) {
    const auto read_bool = [&](const std::string& suffix, bool& target) {
        if (const auto value = take_optional(values, prefix + suffix)) {
            if (*value != "true" && *value != "false") {
                throw std::invalid_argument("invalid sensor boolean");
            }
            target = *value == "true";
        }
    };
    const auto read_time = [&](const std::string& suffix, TimeNs& target) {
        if (const auto value = take_optional(values, prefix + suffix)) {
            target = std::stoll(*value);
        }
    };
    const auto read_values = [&](const std::string& suffix, std::array<double, 6>& target) {
        if (const auto value = take_optional(values, prefix + suffix)) {
            const auto parsed = numbers(*value, dimension);
            std::copy(parsed.begin(), parsed.end(), target.begin());
        }
    };
    read_bool("enabled", config.enabled);
    read_time("period_ns", config.period_ns);
    read_time("latency_ns", config.latency_ns);
    read_values("noise_std", config.noise_std);
    read_values("bias", config.bias);
    read_values("bias_walk_std", config.bias_walk_std);
    read_values("bias_step", config.bias_step);
    read_time("bias_step_time_ns", config.bias_step_time_ns);
    read_values("quantization", config.quantization);
    read_time("dropout_start_ns", config.dropout_start_ns);
    read_time("dropout_end_ns", config.dropout_end_ns);
    read_time("freeze_start_ns", config.freeze_start_ns);
    read_time("freeze_end_ns", config.freeze_end_ns);
    read_time("timestamp_fault_start_ns", config.timestamp_fault_start_ns);
    read_time("timestamp_fault_end_ns", config.timestamp_fault_end_ns);
    read_time("timestamp_offset_ns", config.timestamp_offset_ns);
}

void validate_sensor(const Scenario& scenario, const SensorModelConfig& config, std::size_t dimension) {
    if (!config.enabled) {
        return;
    }
    if (config.period_ns <= 0 || config.period_ns % scenario.step_ns != 0 || config.latency_ns < 0
        || config.latency_ns % scenario.step_ns != 0) {
        throw std::invalid_argument("invalid sensor timing");
    }
    for (std::size_t index = 0; index < dimension; ++index) {
        if (!std::isfinite(config.noise_std[index]) || config.noise_std[index] < 0.0
            || !std::isfinite(config.bias[index]) || !std::isfinite(config.bias_walk_std[index])
            || config.bias_walk_std[index] < 0.0 || !std::isfinite(config.bias_step[index])
            || !std::isfinite(config.quantization[index])
            || config.quantization[index] < 0.0) {
            throw std::invalid_argument("invalid sensor error model");
        }
    }
    const bool has_bias_step = std::any_of(config.bias_step.begin(), config.bias_step.begin() + dimension,
                                           [](double value) { return value != 0.0; });
    const bool valid_bias_step = (!has_bias_step && config.bias_step_time_ns == -1)
                                 || (has_bias_step && config.bias_step_time_ns >= 0
                                     && config.bias_step_time_ns <= scenario.duration_ns
                                     && config.bias_step_time_ns % scenario.step_ns == 0);
    const auto valid_window = [&](TimeNs start, TimeNs end) {
        return (start == -1 && end == -1)
               || (start >= 0 && start < end && end <= scenario.duration_ns && start % scenario.step_ns == 0
                   && end % scenario.step_ns == 0);
    };
    if (!valid_window(config.dropout_start_ns, config.dropout_end_ns)
        || !valid_window(config.freeze_start_ns, config.freeze_end_ns)
        || !valid_window(config.timestamp_fault_start_ns, config.timestamp_fault_end_ns)
        || !valid_bias_step || std::abs(config.timestamp_offset_ns) > scenario.duration_ns) {
        throw std::invalid_argument("invalid sensor fault window");
    }
}

}

Scenario load_scenario(const std::filesystem::path& path) {
    std::ifstream input(path);
    if (!input) {
        throw std::runtime_error("cannot open scenario: " + path.string());
    }

    std::map<std::string, std::string> values;
    std::string line;
    while (std::getline(input, line)) {
        line = trim(line);
        if (line.empty()) {
            continue;
        }
        const auto separator = line.find('=');
        if (separator == std::string::npos) {
            throw std::invalid_argument("invalid scenario line");
        }
        const auto key = trim(line.substr(0, separator));
        const auto value = trim(line.substr(separator + 1));
        if (key.empty() || value.empty() || !values.emplace(key, value).second) {
            throw std::invalid_argument("invalid or duplicate scenario field");
        }
    }

    Scenario scenario;
    // TODO: split field loading into subsystem helpers
    scenario.schema_version = static_cast<std::uint32_t>(std::stoul(take(values, "schema_version")));
    scenario.name = take(values, "name");
    scenario.seed = std::stoull(take(values, "seed"));
    scenario.step_ns = std::stoll(take(values, "step_ns"));
    scenario.duration_ns = std::stoll(take(values, "duration_ns"));
    scenario.gravity = std::stod(take(values, "gravity"));
    scenario.initial_position = vector3(take(values, "initial_position"));
    scenario.initial_velocity = vector3(take(values, "initial_velocity"));
    scenario.initial_attitude = quaternion(take(values, "initial_attitude"));
    scenario.initial_angular_velocity = vector3(take(values, "initial_angular_velocity"));
    scenario.dry_mass = std::stod(take(values, "dry_mass"));
    scenario.propellant_mass = std::stod(take(values, "propellant_mass"));
    scenario.dry_com = vector3(take(values, "dry_com"));
    scenario.wet_com = vector3(take(values, "wet_com"));
    scenario.dry_inertia = vector3(take(values, "dry_inertia"));
    scenario.wet_inertia = vector3(take(values, "wet_inertia"));
    scenario.reference_area = std::stod(take(values, "reference_area"));
    scenario.drag_coefficient = std::stod(take(values, "drag_coefficient"));
    scenario.center_of_pressure = vector3(take(values, "center_of_pressure"));
    scenario.aero_damping = std::stod(take(values, "aero_damping"));
    scenario.air_density = std::stod(take(values, "air_density"));
    scenario.scale_height = std::stod(take(values, "scale_height"));
    scenario.steady_wind = vector3(take(values, "steady_wind"));
    scenario.gust_amplitude = vector3(take(values, "gust_amplitude"));
    scenario.gust_frequency = vector3(take(values, "gust_frequency"));
    if (const auto value = take_optional(values, "severe_wind")) {
        if (*value != "true" && *value != "false") {
            throw std::invalid_argument("invalid severe wind boolean");
        }
        scenario.severe_wind = *value == "true";
    }
    scenario.engine_count = std::stoull(take(values, "engine_count"));
    scenario.engine_mount_radius = std::stod(take(values, "engine_mount_radius"));
    scenario.engine_max_thrust = std::stod(take(values, "engine_max_thrust"));
    scenario.engine_min_throttle = std::stod(take(values, "engine_min_throttle"));
    scenario.engine_max_throttle = std::stod(take(values, "engine_max_throttle"));
    scenario.engine_specific_impulse = std::stod(take(values, "engine_specific_impulse"));
    scenario.engine_ignition_delay_ns = std::stoll(take(values, "engine_ignition_delay_ns"));
    scenario.engine_throttle_time_constant = std::stod(take(values, "engine_throttle_time_constant"));
    scenario.engine_gimbal_time_constant = std::stod(take(values, "engine_gimbal_time_constant"));
    scenario.engine_throttle_slew = std::stod(take(values, "engine_throttle_slew"));
    scenario.engine_gimbal_slew = std::stod(take(values, "engine_gimbal_slew"));
    scenario.engine_gimbal_limit = std::stod(take(values, "engine_gimbal_limit"));
    scenario.engine_thrust_uncertainty = std::stod(take(values, "engine_thrust_uncertainty"));
    scenario.engine_failure_index = std::stoi(take(values, "engine_failure_index"));
    scenario.engine_failure_time_ns = std::stoll(take(values, "engine_failure_time_ns"));
    scenario.engine_failure_scale = std::stod(take(values, "engine_failure_scale"));
    if (const auto value = take_optional(values, "engine_gimbal_degradation_time_ns")) {
        scenario.engine_gimbal_degradation_time_ns = std::stoll(*value);
    }
    if (const auto value = take_optional(values, "engine_gimbal_degradation_scale")) {
        scenario.engine_gimbal_degradation_scale = std::stod(*value);
    }
    scenario.touchdown_altitude = std::stod(take(values, "touchdown_altitude"));
    scenario.command_throttle = std::stod(take(values, "command_throttle"));
    scenario.command_gimbal = vector2(take(values, "command_gimbal"));
    scenario.terminal_horizontal_position_limit = std::stod(take(values, "terminal_horizontal_position_limit"));
    scenario.terminal_horizontal_speed_limit = std::stod(take(values, "terminal_horizontal_speed_limit"));
    scenario.terminal_vertical_speed_limit = std::stod(take(values, "terminal_vertical_speed_limit"));
    scenario.terminal_tilt_limit = std::stod(take(values, "terminal_tilt_limit"));
    scenario.terminal_body_rate_limit = std::stod(take(values, "terminal_body_rate_limit"));
    sensor_config(values, "imu_", scenario.imu, 6);
    sensor_config(values, "gnss_", scenario.gnss, 6);
    sensor_config(values, "barometer_", scenario.barometer, 1);
    sensor_config(values, "radar_altimeter_", scenario.radar_altimeter, 1);
    if (const auto value = take_optional(values, "flight_control_enabled")) {
        if (*value != "true" && *value != "false") {
            throw std::invalid_argument("invalid flight control boolean");
        }
        scenario.flight_control_enabled = *value == "true";
    }
    if (const auto value = take_optional(values, "guidance_period_ns")) {
        scenario.guidance_period_ns = std::stoll(*value);
    }
    if (const auto value = take_optional(values, "guidance_horizon_steps")) {
        scenario.guidance_horizon_steps = std::stoull(*value);
    }
    if (const auto value = take_optional(values, "guidance_horizon_step_s")) {
        scenario.guidance_horizon_step_s = std::stod(*value);
    }
    if (const auto value = take_optional(values, "guidance_target_position")) {
        scenario.guidance_target_position = vector3(*value);
    }
    if (const auto value = take_optional(values, "guidance_target_velocity")) {
        scenario.guidance_target_velocity = vector3(*value);
    }
    if (const auto value = take_optional(values, "guidance_maximum_tilt")) {
        scenario.guidance_maximum_tilt = std::stod(*value);
    }
    if (const auto value = take_optional(values, "guidance_lateral_acceleration")) {
        scenario.guidance_lateral_acceleration = std::stod(*value);
    }
    if (const auto value = take_optional(values, "guidance_glide_slope")) {
        scenario.guidance_glide_slope = std::stod(*value);
    }
    if (const auto value = take_optional(values, "guidance_fuel_reserve")) {
        scenario.guidance_fuel_reserve = std::stod(*value);
    }
    if (const auto value = take_optional(values, "guidance_timeout_start_ns")) {
        scenario.guidance_timeout_start_ns = std::stoll(*value);
    }
    if (const auto value = take_optional(values, "guidance_timeout_end_ns")) {
        scenario.guidance_timeout_end_ns = std::stoll(*value);
    }
    if (const auto value = take_optional(values, "terminal_descent_altitude")) {
        scenario.terminal_descent_altitude = std::stod(*value);
    }

    if (!values.empty()) {
        throw std::invalid_argument("unknown scenario field: " + values.begin()->first);
    }

    validate_scenario(scenario);
    return scenario;
}

void validate_scenario(const Scenario& scenario) {
    const auto positive = [](double value) { return std::isfinite(value) && value > 0.0; };
    const auto nonnegative = [](double value) { return std::isfinite(value) && value >= 0.0; };
    if (scenario.schema_version != 1 || scenario.name.empty() || scenario.step_ns <= 0 || scenario.duration_ns <= 0
        || scenario.duration_ns % scenario.step_ns != 0) {
        throw std::invalid_argument("invalid scenario identity or timing");
    }
    if (!std::isfinite(scenario.gravity) || !finite(scenario.initial_position) || !finite(scenario.initial_velocity)
        || !finite(scenario.initial_angular_velocity) || !std::isfinite(scenario.initial_attitude.norm())
        || std::abs(scenario.initial_attitude.norm() - 1.0) > 1e-9) {
        throw std::invalid_argument("invalid initial state");
    }
    if (!positive(scenario.dry_mass) || !nonnegative(scenario.propellant_mass) || !finite(scenario.dry_com)
        || !finite(scenario.wet_com) || !(scenario.dry_inertia.array() > 0.0).all()
        || !(scenario.wet_inertia.array() > 0.0).all()) {
        throw std::invalid_argument("invalid mass properties");
    }
    if (!nonnegative(scenario.reference_area) || !nonnegative(scenario.drag_coefficient)
        || !finite(scenario.center_of_pressure) || !nonnegative(scenario.aero_damping)
        || !nonnegative(scenario.air_density) || !positive(scenario.scale_height) || !finite(scenario.steady_wind)
        || !finite(scenario.gust_amplitude) || !finite(scenario.gust_frequency)) {
        throw std::invalid_argument("invalid environment");
    }
    if (scenario.engine_count == 0 || !nonnegative(scenario.engine_mount_radius) || !positive(scenario.engine_max_thrust)
        || !nonnegative(scenario.engine_min_throttle) || !positive(scenario.engine_max_throttle)
        || scenario.engine_min_throttle > scenario.engine_max_throttle || scenario.engine_max_throttle > 1.0
        || !positive(scenario.engine_specific_impulse) || scenario.engine_ignition_delay_ns < 0
        || !nonnegative(scenario.engine_throttle_time_constant) || !nonnegative(scenario.engine_gimbal_time_constant)
        || !positive(scenario.engine_throttle_slew) || !positive(scenario.engine_gimbal_slew)
        || !nonnegative(scenario.engine_gimbal_limit) || !nonnegative(scenario.engine_thrust_uncertainty)
        || scenario.engine_thrust_uncertainty >= 1.0 || !nonnegative(scenario.engine_failure_scale)
        || scenario.engine_failure_scale > 1.0) {
        throw std::invalid_argument("invalid engine configuration");
    }
    if (scenario.engine_failure_index >= static_cast<int>(scenario.engine_count) || scenario.engine_failure_index < -1
        || (scenario.engine_failure_index >= 0
            && (scenario.engine_failure_time_ns < 0 || scenario.engine_failure_time_ns > scenario.duration_ns
                || scenario.engine_failure_time_ns % scenario.step_ns != 0))) {
        throw std::invalid_argument("invalid engine failure event");
    }
    const bool gimbal_degradation_disabled = scenario.engine_gimbal_degradation_time_ns == -1
                                             && scenario.engine_gimbal_degradation_scale == 1.0;
    const bool valid_gimbal_degradation = scenario.engine_gimbal_degradation_time_ns >= 0
                                          && scenario.engine_gimbal_degradation_time_ns <= scenario.duration_ns
                                          && scenario.engine_gimbal_degradation_time_ns % scenario.step_ns == 0
                                          && std::isfinite(scenario.engine_gimbal_degradation_scale)
                                          && scenario.engine_gimbal_degradation_scale >= 0.0
                                          && scenario.engine_gimbal_degradation_scale < 1.0;
    if (!gimbal_degradation_disabled && !valid_gimbal_degradation) {
        throw std::invalid_argument("invalid gimbal degradation event");
    }
    if (!std::isfinite(scenario.command_throttle) || !scenario.command_gimbal.array().isFinite().all()
        || !positive(scenario.terminal_horizontal_position_limit) || !positive(scenario.terminal_horizontal_speed_limit)
        || !positive(scenario.terminal_vertical_speed_limit)
        || !positive(scenario.terminal_tilt_limit) || !positive(scenario.terminal_body_rate_limit)) {
        throw std::invalid_argument("invalid command or terminal limits");
    }
    validate_sensor(scenario, scenario.imu, 6);
    validate_sensor(scenario, scenario.gnss, 6);
    validate_sensor(scenario, scenario.barometer, 1);
    validate_sensor(scenario, scenario.radar_altimeter, 1);
    const bool guidance_timeout_disabled = scenario.guidance_timeout_start_ns == -1
                                           && scenario.guidance_timeout_end_ns == -1;
    const bool valid_guidance_timeout = scenario.guidance_timeout_start_ns >= 0
                                        && scenario.guidance_timeout_start_ns < scenario.guidance_timeout_end_ns
                                        && scenario.guidance_timeout_end_ns <= scenario.duration_ns
                                        && scenario.guidance_timeout_start_ns % scenario.step_ns == 0
                                        && scenario.guidance_timeout_end_ns % scenario.step_ns == 0;
    if (!guidance_timeout_disabled && !valid_guidance_timeout) {
        throw std::invalid_argument("invalid guidance timeout window");
    }
    if (scenario.flight_control_enabled
        && (scenario.step_ns != 5'000'000 || scenario.guidance_period_ns <= scenario.step_ns
            || scenario.guidance_period_ns % scenario.step_ns != 0 || scenario.guidance_horizon_steps < 2
            || !positive(scenario.guidance_horizon_step_s) || !finite(scenario.guidance_target_position)
            || !finite(scenario.guidance_target_velocity) || !positive(scenario.guidance_maximum_tilt)
            || !positive(scenario.guidance_lateral_acceleration) || !positive(scenario.guidance_glide_slope)
            || !nonnegative(scenario.guidance_fuel_reserve) || scenario.guidance_fuel_reserve >= 1.0
            || !std::isfinite(scenario.terminal_descent_altitude)
            || scenario.terminal_descent_altitude <= scenario.touchdown_altitude)) {
        throw std::invalid_argument("invalid flight control configuration");
    }
}

protocol::ActuatorCommand configured_command(const Scenario& scenario, protocol::Sequence sequence, TimeNs time_ns) {
    protocol::ActuatorCommand command;
    command.sequence = sequence;
    command.command_time_ns = time_ns;
    command.valid_until_ns = time_ns + scenario.step_ns;
    command.engines.reserve(scenario.engine_count);
    for (std::size_t index = 0; index < scenario.engine_count; ++index) {
        command.engines.push_back({static_cast<std::uint32_t>(index), scenario.command_throttle > 0.0,
                                   scenario.command_throttle, scenario.command_gimbal.x(), scenario.command_gimbal.y()});
    }
    return command;
}

}
