#include <prometheus/sim/engine.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace prometheus::sim {
namespace {

std::uint64_t splitmix(std::uint64_t value) {
    value += 0x9e3779b97f4a7c15ULL;
    value = (value ^ (value >> 30U)) * 0xbf58476d1ce4e5b9ULL;
    value = (value ^ (value >> 27U)) * 0x94d049bb133111ebULL;
    return value ^ (value >> 31U);
}

double unit(std::uint64_t value) {
    return static_cast<double>(splitmix(value) >> 11U) * 0x1.0p-53;
}

double move_toward(double current, double target, double time_constant, double slew, double dt) {
    const double remaining = target - current;
    double delta = remaining;
    // delta = remaining * (1.0 - std::exp(-dt / time_constant));
    // Apply first-order lag before enforcing the actuator slew envelope.
    if (time_constant > 0.0) {
        delta *= dt / time_constant;
    }
    const double limit = slew * dt;
    delta = std::clamp(delta, -limit, limit);
    delta = std::clamp(delta, std::min(0.0, remaining), std::max(0.0, remaining));
    return current + delta;
}

}

EngineCluster::EngineCluster(const Scenario& scenario) : scenario_(scenario), states_(scenario.engine_count) {
    mounts_.reserve(scenario.engine_count);
    acknowledgement_.engines.resize(scenario.engine_count);
    for (std::size_t index = 0; index < scenario.engine_count; ++index) {
        const double angle = scenario.engine_count == 1
                                 ? 0.0
                                 : 2.0 * std::numbers::pi * static_cast<double>(index)
                                       / static_cast<double>(scenario.engine_count);
        const double radius = scenario.engine_count == 1 ? 0.0 : scenario.engine_mount_radius;
        mounts_.emplace_back(radius * std::cos(angle), radius * std::sin(angle), 0.0);
        const double sample = 2.0 * unit(scenario.seed + 0x4d595df4d0f33173ULL + index) - 1.0;
        states_[index].uncertainty_scale = 1.0 + scenario.engine_thrust_uncertainty * sample;
        acknowledgement_.engines[index].engine_id = static_cast<std::uint32_t>(index);
    }
}

EngineOutput EngineCluster::update(TimeNs time_ns, double dt, double propellant_mass,
                                   const protocol::ActuatorCommand& command) {
    if (command.engines.size() != states_.size() || command.command_time_ns > time_ns
        || command.valid_until_ns < time_ns) {
        throw std::invalid_argument("invalid actuator command timing or size");
    }

    EngineOutput output;
    output.forces.resize(states_.size(), Vector3::Zero());
    output.mounts = mounts_;
    output.acknowledgement.sequence = command.sequence;
    output.acknowledgement.time_ns = time_ns;
    output.acknowledgement.engines.resize(states_.size());

    for (std::size_t index = 0; index < states_.size(); ++index) {
        const auto& requested = command.engines[index];
        auto& state = states_[index];
        if (requested.engine_id != index) {
            throw std::invalid_argument("invalid actuator command engine id");
        }

        if (requested.ignite && !state.ignition_requested) {
            state.ignition_requested = true;
            state.ignition_request_time_ns = time_ns;
        }
        if (state.ignition_requested && time_ns - state.ignition_request_time_ns >= scenario_.engine_ignition_delay_ns) {
            state.ignited = true;
        }

        double target_throttle = requested.ignite ? requested.throttle : 0.0;
        bool saturated = target_throttle < 0.0 || target_throttle > scenario_.engine_max_throttle;
        target_throttle = std::clamp(target_throttle, 0.0, scenario_.engine_max_throttle);
        if (target_throttle > 0.0 && target_throttle < scenario_.engine_min_throttle) {
            target_throttle = scenario_.engine_min_throttle;
            saturated = true;
        }

        const bool gimbal_degraded = scenario_.engine_gimbal_degradation_time_ns >= 0
                                     && time_ns >= scenario_.engine_gimbal_degradation_time_ns;
        const double gimbal_scale = gimbal_degraded ? scenario_.engine_gimbal_degradation_scale : 1.0;
        const double gimbal_limit = scenario_.engine_gimbal_limit * gimbal_scale;
        const double gimbal_slew = scenario_.engine_gimbal_slew * gimbal_scale;
        const double target_gimbal_x = std::clamp(requested.gimbal_x_rad, -gimbal_limit, gimbal_limit);
        const double target_gimbal_y = std::clamp(requested.gimbal_y_rad, -gimbal_limit, gimbal_limit);
        saturated = saturated || target_gimbal_x != requested.gimbal_x_rad || target_gimbal_y != requested.gimbal_y_rad;

        state.throttle = move_toward(state.throttle, state.ignited ? target_throttle : 0.0,
                                     scenario_.engine_throttle_time_constant, scenario_.engine_throttle_slew, dt);
        state.gimbal_x = move_toward(state.gimbal_x, target_gimbal_x, scenario_.engine_gimbal_time_constant,
                                     gimbal_slew, dt);
        state.gimbal_y = move_toward(state.gimbal_y, target_gimbal_y, scenario_.engine_gimbal_time_constant,
                                     gimbal_slew, dt);
        saturated = saturated || std::abs(state.throttle - target_throttle) > 1e-12
                    || std::abs(state.gimbal_x - target_gimbal_x) > 1e-12
                    || std::abs(state.gimbal_y - target_gimbal_y) > 1e-12;

        const bool failed = scenario_.engine_failure_index == static_cast<int>(index)
                            && time_ns >= scenario_.engine_failure_time_ns;
        const double failure_scale = failed ? scenario_.engine_failure_scale : 1.0;
        const bool dry = propellant_mass <= 0.0;
        double thrust = 0.0;
        if (state.ignited && !dry) {
            thrust = scenario_.engine_max_thrust * state.throttle * state.uncertainty_scale * failure_scale;
        }

        Vector3 direction{std::sin(state.gimbal_x), std::sin(state.gimbal_y),
                          std::cos(state.gimbal_x) * std::cos(state.gimbal_y)};
        direction.normalize();
        output.forces[index] = thrust * direction;
        output.mass_flow += thrust / (scenario_.engine_specific_impulse * 9.80665);

        protocol::EngineAcknowledgement acknowledgement;
        acknowledgement.engine_id = static_cast<std::uint32_t>(index);
        acknowledgement.ignited = state.ignited;
        acknowledgement.throttle = state.throttle;
        acknowledgement.gimbal_x_rad = state.gimbal_x;
        acknowledgement.gimbal_y_rad = state.gimbal_y;
        acknowledgement.saturated = saturated;
        acknowledgement.faulted = dry || (failed && failure_scale == 0.0);
        output.acknowledgement.engines[index] = acknowledgement;
    }

    acknowledgement_ = output.acknowledgement;
    return output;
}

const protocol::ActuatorAcknowledgement& EngineCluster::acknowledgement() const {
    return acknowledgement_;
}

}
