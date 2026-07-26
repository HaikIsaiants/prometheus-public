#include <prometheus/flight/rust_executive.hpp>

#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

namespace prometheus::flight {
namespace {

void available() {
#ifndef PROMETHEUS_WITH_RUST_CORE
    throw std::runtime_error("Rust flight core was not built");
#endif
}

#ifdef PROMETHEUS_WITH_RUST_CORE
void checked(std::uint32_t result) {
    if (result != PROMETHEUS_RUST_CORE_OK) {
        throw std::runtime_error("Rust flight core error " + std::to_string(result));
    }
}

GuidanceFallback fallback(std::uint32_t value) {
    if (value > static_cast<std::uint32_t>(GuidanceFallback::braking)) {
        throw std::runtime_error("invalid Rust fallback decision");
    }
    return static_cast<GuidanceFallback>(value);
}
#endif

}

RustFlightCore::RustFlightCore(const ExecutiveConfig& config)
    : maximum_throttle_(config.control.maximum_throttle),
      maximum_gimbal_rad_(config.control.maximum_gimbal_rad) {
    available();
#ifdef PROMETHEUS_WITH_RUST_CORE
    if (config.fault_debounce_ticks > std::numeric_limits<std::uint32_t>::max()
        || config.control.engine_count > PROMETHEUS_RUST_CORE_MAX_ENGINES) {
        throw std::invalid_argument("Rust flight core bounds exceeded");
    }
    if (prometheus_rust_core_abi_version() != PROMETHEUS_RUST_CORE_ABI_VERSION) {
        throw std::runtime_error("Rust flight core ABI mismatch");
    }
    PrometheusRustCoreConfig value{};
    value.abi_version = PROMETHEUS_RUST_CORE_ABI_VERSION;
    value.struct_size = sizeof(value);
    value.control_period_ns = config.control_period_ns;
    value.navigation_convergence_ns = config.navigation_convergence_ns;
    value.terminal_descent_altitude_m = config.terminal_descent_altitude_m;
    value.touchdown_altitude_m = config.touchdown_altitude_m;
    value.touchdown_tolerance_m = config.touchdown_tolerance_m;
    value.terminal_vertical_speed_mps = config.guidance.terminal_vertical_speed_mps;
    value.fault_debounce_ticks = static_cast<std::uint32_t>(config.fault_debounce_ticks);
    value.engine_count = static_cast<std::uint32_t>(config.control.engine_count);
    value.thrust_residual_limit = config.thrust_residual_limit;
    value.maximum_throttle = config.control.maximum_throttle;
    value.maximum_gimbal_rad = config.control.maximum_gimbal_rad;
    value.throttle_slew_per_s = config.control.throttle_slew_per_s;
    value.gimbal_slew_radps = config.control.gimbal_slew_radps;
    value.control_step_s = config.control.control_step_s;
    checked(prometheus_rust_core_init(&storage_, &value));
#else
    static_cast<void>(config);
#endif
}

RustPreDecision RustFlightCore::pre_step(const ExecutiveInput& input) {
    available();
#ifdef PROMETHEUS_WITH_RUST_CORE
    if (input.acknowledgement.engines.size() > PROMETHEUS_RUST_CORE_MAX_ENGINES) {
        throw std::invalid_argument("Rust flight core engine feedback exceeds bounds");
    }
    PrometheusRustCorePreStepInput value{};
    value.abi_version = PROMETHEUS_RUST_CORE_ABI_VERSION;
    value.struct_size = sizeof(value);
    value.time_ns = input.time_ns;
    value.altitude_m = input.navigation.position[2];
    value.vertical_speed_mps = input.navigation.velocity[2];
    value.imu_data_age_ns = input.navigation.diagnostics[0].data_age_ns;
    value.imu_health = static_cast<std::uint32_t>(input.navigation.diagnostics[0].health);
    value.navigation_valid = input.navigation.valid;
    value.engine_count = static_cast<std::uint32_t>(input.acknowledgement.engines.size());
    for (std::size_t index = 0; index < input.acknowledgement.engines.size(); ++index) {
        value.engines[index].ignited = input.acknowledgement.engines[index].ignited;
        value.engines[index].faulted = input.acknowledgement.engines[index].faulted;
    }
    PrometheusRustCorePreStepOutput output{};
    checked(prometheus_rust_core_pre_step(&storage_, &value, &output));
    if (output.abi_version != PROMETHEUS_RUST_CORE_ABI_VERSION || output.struct_size != sizeof(output)
        || output.mode > static_cast<std::uint32_t>(protocol::FlightMode::failure_declaration)
        || output.guidance_active > 1 || output.ignite > 1) {
        throw std::runtime_error("invalid Rust pre-step output");
    }
    return {static_cast<protocol::FlightMode>(output.mode), output.guidance_active != 0,
            output.ignite != 0};
#else
    static_cast<void>(input);
    throw std::runtime_error("Rust flight core was not built");
#endif
}

RustGuidanceDecision RustFlightCore::guidance(protocol::GuidanceStatus status,
                                              bool desired_thrust_available) {
    available();
#ifdef PROMETHEUS_WITH_RUST_CORE
    PrometheusRustCoreGuidanceInput value{};
    value.abi_version = PROMETHEUS_RUST_CORE_ABI_VERSION;
    value.struct_size = sizeof(value);
    value.guidance_status = static_cast<std::uint32_t>(status);
    value.desired_thrust_available = desired_thrust_available;
    PrometheusRustCoreGuidanceOutput output{};
    checked(prometheus_rust_core_guidance(&storage_, &value, &output));
    if (output.abi_version != PROMETHEUS_RUST_CORE_ABI_VERSION || output.struct_size != sizeof(output)
        || output.use_hover > 1) {
        throw std::runtime_error("invalid Rust guidance output");
    }
    return {fallback(output.fallback), output.use_hover != 0};
#else
    static_cast<void>(status);
    static_cast<void>(desired_thrust_available);
    throw std::runtime_error("Rust flight core was not built");
#endif
}

RustPostDecision RustFlightCore::post_step(const ExecutiveInput& input,
                                           protocol::GuidanceStatus status,
                                           const ControlOutput& control, double thrust_residual) {
    available();
#ifdef PROMETHEUS_WITH_RUST_CORE
    if (control.command.engines.size() > PROMETHEUS_RUST_CORE_MAX_ENGINES) {
        throw std::invalid_argument("Rust flight core actuator request exceeds bounds");
    }
    PrometheusRustCorePostStepInput value{};
    value.abi_version = PROMETHEUS_RUST_CORE_ABI_VERSION;
    value.struct_size = sizeof(value);
    for (std::size_t index = 0; index < input.navigation.diagnostics.size(); ++index) {
        const auto& diagnostic = input.navigation.diagnostics[index];
        value.diagnostics[index].data_age_ns = diagnostic.data_age_ns;
        value.diagnostics[index].accepted_count = diagnostic.accepted_count;
        value.diagnostics[index].rejected_count = diagnostic.rejected_count;
        value.diagnostics[index].health = static_cast<std::uint32_t>(diagnostic.health);
    }
    value.thrust_residual = thrust_residual;
    value.guidance_status = static_cast<std::uint32_t>(status);
    value.control_saturated = control.saturated;
    value.engine_count = static_cast<std::uint32_t>(control.command.engines.size());
    for (std::size_t index = 0; index < control.command.engines.size(); ++index) {
        const auto& engine = control.command.engines[index];
        value.engines[index].engine_id = engine.engine_id;
        value.engines[index].ignite = engine.ignite;
        value.engines[index].throttle = engine.throttle;
        value.engines[index].gimbal_x_rad = engine.gimbal_x_rad;
        value.engines[index].gimbal_y_rad = engine.gimbal_y_rad;
    }
    PrometheusRustCorePostStepOutput output{};
    checked(prometheus_rust_core_post_step(&storage_, &value, &output));
    if (output.abi_version != PROMETHEUS_RUST_CORE_ABI_VERSION || output.struct_size != sizeof(output)
        || output.engine_count != value.engine_count || output.safety_limited > 1
        || (output.faults & ~0x1fU) != 0) {
        throw std::runtime_error("invalid Rust post-step output");
    }
    RustPostDecision result;
    result.faults = output.faults;
    result.fallback = fallback(output.fallback);
    result.safety_limited = output.safety_limited != 0;
    result.command.sequence = control.command.sequence;
    result.command.command_time_ns = control.command.command_time_ns;
    result.command.valid_until_ns = control.command.valid_until_ns;
    result.command.engines.reserve(output.engine_count);
    for (std::size_t index = 0; index < output.engine_count; ++index) {
        const auto& engine = output.engines[index];
        if (engine.engine_id != index || engine.ignite > 1 || !std::isfinite(engine.throttle)
            || !std::isfinite(engine.gimbal_x_rad) || !std::isfinite(engine.gimbal_y_rad)
            || engine.throttle < 0.0 || engine.throttle > maximum_throttle_
            || std::abs(engine.gimbal_x_rad) > maximum_gimbal_rad_
            || std::abs(engine.gimbal_y_rad) > maximum_gimbal_rad_) {
            throw std::runtime_error("invalid Rust actuator output");
        }
        result.command.engines.push_back({engine.engine_id, engine.ignite != 0, engine.throttle,
                                          engine.gimbal_x_rad, engine.gimbal_y_rad});
    }
    return result;
#else
    static_cast<void>(input);
    static_cast<void>(status);
    static_cast<void>(control);
    static_cast<void>(thrust_residual);
    throw std::runtime_error("Rust flight core was not built");
#endif
}

}
