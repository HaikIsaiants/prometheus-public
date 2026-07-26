#include <prometheus/sim/simulator.hpp>

#include <prometheus/sim/scenario.hpp>
#include <prometheus/sim/telemetry.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <utility>

namespace prometheus::sim {
namespace {

Quaternion quaternion_from(const Eigen::Vector4d& value) {
    return {value[0], value[1], value[2], value[3]};
}

Eigen::Vector4d quaternion_vector(const Quaternion& value) {
    return {value.w(), value.x(), value.y(), value.z()};
}

VehicleState incremented(const VehicleState& state, const StateDerivative& derivative, double scale, TimeNs time_ns) {
    VehicleState result = state;
    result.time_ns = time_ns;
    result.position += scale * derivative.position;
    result.velocity += scale * derivative.velocity;
    result.attitude = quaternion_from(quaternion_vector(state.attitude) + scale * derivative.attitude);
    result.angular_velocity += scale * derivative.angular_velocity;
    result.propellant_mass += scale * derivative.propellant_mass;
    return result;
}

StateDerivative combined(const StateDerivative& a, const StateDerivative& b, const StateDerivative& c,
                         const StateDerivative& d) {
    StateDerivative result;
    result.position = (a.position + 2.0 * b.position + 2.0 * c.position + d.position) / 6.0;
    result.velocity = (a.velocity + 2.0 * b.velocity + 2.0 * c.velocity + d.velocity) / 6.0;
    result.attitude = (a.attitude + 2.0 * b.attitude + 2.0 * c.attitude + d.attitude) / 6.0;
    result.angular_velocity = (a.angular_velocity + 2.0 * b.angular_velocity + 2.0 * c.angular_velocity
                               + d.angular_velocity)
                              / 6.0;
    result.propellant_mass = (a.propellant_mass + 2.0 * b.propellant_mass + 2.0 * c.propellant_mass
                              + d.propellant_mass)
                             / 6.0;
    return result;
}

bool active(TimeNs time_ns, TimeNs start_ns, TimeNs end_ns) {
    return start_ns >= 0 && time_ns >= start_ns && time_ns < end_ns;
}

bool nonzero(const std::array<double, 6>& values) {
    return std::any_of(values.begin(), values.end(), [](double value) { return value != 0.0; });
}

std::uint32_t bit(InjectedFault fault) {
    return static_cast<std::uint32_t>(fault);
}

std::uint32_t injected_faults(const Scenario& scenario, TimeNs time_ns) {
    std::uint32_t result{};
    if (scenario.severe_wind) {
        result |= bit(InjectedFault::severe_wind);
    }
    if (scenario.gnss.enabled
        && active(time_ns, scenario.gnss.dropout_start_ns, scenario.gnss.dropout_end_ns)) {
        result |= bit(InjectedFault::gnss_dropout);
    }
    if (scenario.gnss.enabled && scenario.gnss.bias_step_time_ns >= 0
        && time_ns >= scenario.gnss.bias_step_time_ns
        && nonzero(scenario.gnss.bias_step)) {
        result |= bit(InjectedFault::gnss_bias_step);
    }
    if (scenario.radar_altimeter.enabled
        && active(time_ns, scenario.radar_altimeter.freeze_start_ns, scenario.radar_altimeter.freeze_end_ns)) {
        result |= bit(InjectedFault::radar_altimeter_freeze);
    }
    if (scenario.imu.enabled && scenario.imu.bias_step_time_ns >= 0
        && time_ns >= scenario.imu.bias_step_time_ns
        && nonzero(scenario.imu.bias_step)) {
        result |= bit(InjectedFault::imu_bias_step);
    }
    if (scenario.engine_failure_index >= 0 && time_ns >= scenario.engine_failure_time_ns
        && scenario.engine_failure_scale < 1.0) {
        result |= bit(scenario.engine_failure_scale == 0.0 ? InjectedFault::disabled_engine
                                                           : InjectedFault::partial_thrust_loss);
    }
    if (scenario.engine_gimbal_degradation_time_ns >= 0
        && time_ns >= scenario.engine_gimbal_degradation_time_ns) {
        result |= bit(InjectedFault::gimbal_degradation);
    }
    if (active(time_ns, scenario.guidance_timeout_start_ns, scenario.guidance_timeout_end_ns)) {
        result |= bit(InjectedFault::guidance_timeout);
    }
    return result;
}

}

MassProperties mass_properties(const Scenario& scenario, double propellant_mass, double propellant_rate) {
    const double fraction = scenario.propellant_mass > 0.0
                                ? std::clamp(propellant_mass / scenario.propellant_mass, 0.0, 1.0)
                                : 0.0;
    MassProperties result;
    result.mass = scenario.dry_mass + std::max(0.0, propellant_mass);
    result.center_of_mass = scenario.dry_com + fraction * (scenario.wet_com - scenario.dry_com);
    const Vector3 inertia = scenario.dry_inertia + fraction * (scenario.wet_inertia - scenario.dry_inertia);
    result.inertia = inertia.asDiagonal();
    if (scenario.propellant_mass > 0.0) {
        result.inertia_rate = ((scenario.wet_inertia - scenario.dry_inertia)
                               * (propellant_rate / scenario.propellant_mass))
                                  .asDiagonal();
    }
    return result;
}

double vehicle_tilt(const Quaternion& attitude) {
    const double cosine = std::clamp((attitude.normalized() * Vector3::UnitZ()).dot(Vector3::UnitZ()), -1.0, 1.0);
    return std::acos(cosine);
}

Simulator::Simulator(Scenario scenario)
    : scenario_(std::move(scenario)), environment_(scenario_), engines_(scenario_), sensors_(scenario_) {
    validate_scenario(scenario_);
    telemetry_.reserve(static_cast<std::size_t>(scenario_.duration_ns / scenario_.step_ns + 1));
    state_.position = scenario_.initial_position;
    state_.velocity = scenario_.initial_velocity;
    state_.attitude = scenario_.initial_attitude;
    state_.angular_velocity = scenario_.initial_angular_velocity;
    state_.propellant_mass = scenario_.propellant_mass;
    const auto mass = mass_properties(scenario_, state_.propellant_mass);
    const auto environment = environment_.sample(state_.time_ns, state_.position.z());
    const auto aerodynamic = environment_.aerodynamics(state_, mass, environment);
    sample_sensors({}, aerodynamic, mass);
    if (state_.position.z() <= scenario_.touchdown_altitude) {
        terminal_ = terminal_report(state_, true);
        finished_ = true;
    }
}

const Scenario& Simulator::scenario() const {
    return scenario_;
}

const VehicleState& Simulator::state() const {
    return state_;
}

const std::vector<protocol::SensorEnvelope>& Simulator::sensors() {
    if (sensor_batch_time_ != state_.time_ns) {
        sensor_batch_ = sensors_.release(state_.time_ns);
        protocol::SensorEnvelope clock;
        clock.sequence = static_cast<protocol::Sequence>(state_.time_ns / scenario_.step_ns);
        clock.sample_time_ns = state_.time_ns;
        clock.publish_time_ns = state_.time_ns;
        sensor_batch_.push_back(clock);
        sensor_batch_time_ = state_.time_ns;
    }
    return sensor_batch_;
}

const protocol::ActuatorAcknowledgement& Simulator::acknowledgement() const {
    return engines_.acknowledgement();
}

bool Simulator::finished() const {
    return finished_;
}

Wrench Simulator::engine_wrench(const EngineOutput& engines, const MassProperties& mass) const {
    Wrench result;
    for (std::size_t index = 0; index < engines.forces.size(); ++index) {
        result.force += engines.forces[index];
        result.moment += (engines.mounts[index] - mass.center_of_mass).cross(engines.forces[index]);
    }
    return result;
}

StateDerivative Simulator::derivative(const VehicleState& state, TimeNs time_ns, const EngineOutput& engines) const {
    const auto mass = mass_properties(scenario_, state.propellant_mass, -engines.mass_flow);
    const auto environment = environment_.sample(time_ns, state.position.z());
    const auto aerodynamic = environment_.aerodynamics(state, mass, environment);
    const auto propulsion = engine_wrench(engines, mass);
    const Quaternion attitude = state.attitude.normalized();

    StateDerivative result;
    result.position = state.velocity;
    result.velocity = attitude * (propulsion.force + aerodynamic.force) / mass.mass + environment_.gravity();
    const Vector3 angular_momentum = mass.inertia * state.angular_velocity;
    result.angular_velocity = mass.inertia.inverse()
                              * (propulsion.moment + aerodynamic.moment
                                 - state.angular_velocity.cross(angular_momentum)
                                 - mass.inertia_rate * state.angular_velocity);
    const Quaternion omega(0.0, state.angular_velocity.x(), state.angular_velocity.y(), state.angular_velocity.z());
    const Quaternion attitude_rate = attitude * omega;
    result.attitude = 0.5 * quaternion_vector(attitude_rate);
    result.propellant_mass = state.propellant_mass > 0.0 ? -engines.mass_flow : 0.0;
    return result;
}

VehicleState Simulator::integrate(const VehicleState& state, const EngineOutput& engines) const {
    const double dt = static_cast<double>(scenario_.step_ns) * 1e-9;
    const TimeNs half_time = state.time_ns + scenario_.step_ns / 2;
    const TimeNs end_time = state.time_ns + scenario_.step_ns;
    // Engine output stays fixed across all RK4 substeps in one tick.
    const auto k1 = derivative(state, state.time_ns, engines);
    const auto k2 = derivative(incremented(state, k1, 0.5 * dt, half_time), half_time, engines);
    const auto k3 = derivative(incremented(state, k2, 0.5 * dt, half_time), half_time, engines);
    const auto k4 = derivative(incremented(state, k3, dt, end_time), end_time, engines);
    auto result = incremented(state, combined(k1, k2, k3, k4), dt, end_time);
    result.propellant_mass = std::max(0.0, result.propellant_mass);
    result.attitude.normalize();
    if (!result.position.array().isFinite().all() || !result.velocity.array().isFinite().all()
        || !result.angular_velocity.array().isFinite().all() || !result.attitude.coeffs().array().isFinite().all()
        || !std::isfinite(result.propellant_mass)) {
        throw std::runtime_error("non-finite simulation state");
    }
    return result;
}

TerminalReport Simulator::terminal_report(const VehicleState& state, bool touchdown) const {
    TerminalReport report;
    report.touchdown = touchdown;
    report.time_ns = state.time_ns;
    report.position = state.position;
    report.velocity = state.velocity;
    report.tilt = vehicle_tilt(state.attitude);
    report.body_rate = state.angular_velocity.norm();
    report.fuel_reserve = scenario_.propellant_mass > 0.0 ? state.propellant_mass / scenario_.propellant_mass : 0.0;
    if (!touchdown) {
        report.violations.push_back("no_touchdown");
    }
    if (state.position.head<2>().norm() > scenario_.terminal_horizontal_position_limit) {
        report.violations.push_back("horizontal_position");
    }
    if (state.velocity.head<2>().norm() > scenario_.terminal_horizontal_speed_limit) {
        report.violations.push_back("horizontal_speed");
    }
    if (std::abs(state.velocity.z()) > scenario_.terminal_vertical_speed_limit) {
        report.violations.push_back("vertical_speed");
    }
    if (report.tilt > scenario_.terminal_tilt_limit) {
        report.violations.push_back("tilt");
    }
    if (report.body_rate > scenario_.terminal_body_rate_limit) {
        report.violations.push_back("body_rate");
    }
    report.constraints_satisfied = report.violations.empty();
    return report;
}

void Simulator::record(const protocol::ActuatorCommand& command, const EngineOutput& engines,
                       const protocol::NavigationTelemetry& navigation,
                       std::optional<protocol::FlightTelemetry> flight) {
    TelemetrySample sample;
    sample.state = state_;
    sample.mass = mass_properties(scenario_, state_.propellant_mass, -engines.mass_flow);
    sample.environment = environment_.sample(state_.time_ns, state_.position.z());
    sample.engine_wrench = engine_wrench(engines, sample.mass);
    sample.aerodynamic_wrench = environment_.aerodynamics(state_, sample.mass, sample.environment);
    sample.command = command;
    sample.acknowledgement = engines.acknowledgement;
    sample.sensors = sensor_batch_;
    sample.navigation = navigation;
    sample.flight = std::move(flight);
    sample.injected_fault_mask = injected_faults(scenario_, state_.time_ns);
    telemetry_.push_back(std::move(sample));
}

void Simulator::sample_sensors(const Wrench& propulsion, const Wrench& aerodynamic, const MassProperties& mass) {
    SensorTruth truth;
    truth.time_ns = state_.time_ns;
    truth.specific_force_b = (propulsion.force + aerodynamic.force) / mass.mass;
    truth.angular_rate_b = state_.angular_velocity;
    truth.position_n = state_.position;
    truth.velocity_n = state_.velocity;
    truth.altitude = state_.position.z();
    truth.height_above_ground = state_.position.z() - scenario_.touchdown_altitude;
    sensors_.sample(truth);
}

void Simulator::advance(const protocol::ActuatorCommand& command,
                        const protocol::NavigationTelemetry& navigation,
                        std::optional<protocol::FlightTelemetry> flight) {
    if (finished_) {
        throw std::logic_error("simulation already finished");
    }
    const double dt = static_cast<double>(scenario_.step_ns) * 1e-9;
    const auto output = engines_.update(state_.time_ns, dt, state_.propellant_mass, command);
    record(command, output, navigation, std::move(flight));
    const VehicleState previous = state_;
    VehicleState next = integrate(state_, output);
    const double ground = scenario_.touchdown_altitude;

    // Interpolate the crossing so touchdown state lands exactly on the ground plane.
    if (previous.position.z() > ground && next.position.z() <= ground) {
        const double fraction = (previous.position.z() - ground) / (previous.position.z() - next.position.z());
        state_.time_ns = previous.time_ns
                         + static_cast<TimeNs>(std::llround(fraction * static_cast<double>(scenario_.step_ns)));
        state_.position = previous.position + fraction * (next.position - previous.position);
        state_.position.z() = ground;
        state_.velocity = previous.velocity + fraction * (next.velocity - previous.velocity);
        state_.attitude = previous.attitude.slerp(fraction, next.attitude).normalized();
        state_.angular_velocity = previous.angular_velocity
                                  + fraction * (next.angular_velocity - previous.angular_velocity);
        state_.propellant_mass = previous.propellant_mass
                                 + fraction * (next.propellant_mass - previous.propellant_mass);
        terminal_ = terminal_report(state_, true);
        finished_ = true;
    } else {
        state_ = std::move(next);
        if (state_.time_ns >= scenario_.duration_ns) {
            terminal_ = terminal_report(state_, false);
            finished_ = true;
        }
    }
    if (!finished_) {
        const auto mass = mass_properties(scenario_, state_.propellant_mass, -output.mass_flow);
        const auto environment = environment_.sample(state_.time_ns, state_.position.z());
        const auto aerodynamic = environment_.aerodynamics(state_, mass, environment);
        sample_sensors(engine_wrench(output, mass), aerodynamic, mass);
    }
}

SimulationResult Simulator::result() const {
    if (!finished_) {
        throw std::logic_error("simulation is not finished");
    }
    SimulationResult result{terminal_, canonical_hash(scenario_, telemetry_, terminal_), telemetry_.size()};
    result.minimum_guidance_constraint_margin.fill(std::numeric_limits<double>::infinity());
    double position_error{};
    double attitude_error{};
    protocol::Sequence guidance_updates{};
    for (const auto& sample : telemetry_) {
        result.navigation_mode_mask |= 1U << static_cast<std::uint32_t>(sample.navigation.mode);
        result.injected_fault_mask |= sample.injected_fault_mask;
        if (!sample.navigation.valid || sample.navigation.time_ns != sample.state.time_ns) {
            continue;
        }
        const Vector3 position(sample.navigation.position[0], sample.navigation.position[1],
                               sample.navigation.position[2]);
        Quaternion attitude(sample.navigation.attitude_nb[0], sample.navigation.attitude_nb[1],
                            sample.navigation.attitude_nb[2], sample.navigation.attitude_nb[3]);
        attitude.normalize();
        position_error += (position - sample.state.position).squaredNorm();
        const double cosine = std::clamp(std::abs(attitude.dot(sample.state.attitude)), 0.0, 1.0);
        const double angle = 2.0 * std::acos(cosine);
        attitude_error += angle * angle;
        ++result.navigation_sample_count;
    }
    if (result.navigation_sample_count > 0) {
        const double count = static_cast<double>(result.navigation_sample_count);
        result.position_rmse_m = std::sqrt(position_error / count);
        result.attitude_rmse_deg = std::sqrt(attitude_error / count) * 180.0 / std::numbers::pi;
    }
    for (const auto& sample : telemetry_) {
        if (scenario_.engine_gimbal_degradation_time_ns >= 0
            && sample.state.time_ns >= scenario_.engine_gimbal_degradation_time_ns) {
            const auto engine_count = std::min(sample.command.engines.size(), sample.acknowledgement.engines.size());
            for (std::size_t index = 0; index < engine_count; ++index) {
                const auto& command = sample.command.engines[index];
                const auto& acknowledgement = sample.acknowledgement.engines[index];
                const double error = std::hypot(command.gimbal_x_rad - acknowledgement.gimbal_x_rad,
                                                command.gimbal_y_rad - acknowledgement.gimbal_y_rad);
                result.maximum_gimbal_tracking_error_rad = std::max(result.maximum_gimbal_tracking_error_rad, error);
            }
        }
        if (!sample.flight) {
            continue;
        }
        ++result.flight_sample_count;
        result.flight_mode_mask |= 1U << static_cast<std::uint32_t>(sample.flight->mode);
        result.flight_fault_mask |= sample.flight->faults;
        const bool updated = sample.flight->guidance_updates != guidance_updates;
        if (updated) {
            bool violated{};
            for (std::size_t index = 0; index < sample.flight->constraint_margin.size(); ++index) {
                const double margin = sample.flight->constraint_margin[index];
                result.minimum_guidance_constraint_margin[index] =
                    std::min(result.minimum_guidance_constraint_margin[index], margin);
                violated = violated || margin < -1e-4;
            }
            result.guidance_constraint_violation_count += violated;
        }
        const bool fallback = sample.flight->guidance_status == protocol::GuidanceStatus::shifted
                              || sample.flight->guidance_status == protocol::GuidanceStatus::braking
                              || sample.flight->guidance_status == protocol::GuidanceStatus::infeasible
                              || sample.flight->guidance_status == protocol::GuidanceStatus::timeout;
        if (fallback && sample.flight->guidance_updates != guidance_updates) {
            ++result.guidance_fallback_count;
        }
        guidance_updates = sample.flight->guidance_updates;
        if (sample.flight->mode == protocol::FlightMode::failure_declaration) {
            ++result.failure_sample_count;
        }
    }
    for (double& margin : result.minimum_guidance_constraint_margin) {
        if (!std::isfinite(margin)) {
            margin = 0.0;
        }
    }
    return result;
}

const std::vector<TelemetrySample>& Simulator::telemetry() const {
    return telemetry_;
}

}
