#include <prometheus/flight/guidance.hpp>

#include <guidance_model.h>
#include <osqp.h>

#include <Eigen/Sparse>

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <utility>

namespace prometheus::flight {
namespace {

constexpr std::size_t state_size = 7;
constexpr std::size_t control_size = 3;
constexpr std::size_t facets = 8;
constexpr double glide_buffer = 1e-3;

Vector7 vector(const DescentState& state) {
    Vector7 result;
    result << state.position, state.velocity, state.mass;
    return result;
}

DescentState state(const double* values) {
    DescentState result;
    result.position = {values[0], values[1], values[2]};
    result.velocity = {values[3], values[4], values[5]};
    result.mass = values[6];
    return result;
}

bool finite(const DescentState& value) {
    return value.position.array().isFinite().all() && value.velocity.array().isFinite().all()
           && std::isfinite(value.mass);
}

Vector3 bounded_thrust(const GuidanceConfig& config, const Vector3& requested, double mass) {
    Vector3 result = requested;
    result.z() = std::clamp(result.z(), config.minimum_thrust_n, config.maximum_thrust_n);
    const double cone = std::tan(std::min(config.maximum_gimbal_rad, config.maximum_tilt_rad));
    const double lateral_limit = std::min(cone * result.z(), config.lateral_acceleration_mps2 * mass);
    const double lateral = result.head<2>().norm();
    if (lateral > lateral_limit && lateral > 0.0) {
        result.head<2>() *= lateral_limit / lateral;
    }
    const double magnitude = result.norm();
    if (magnitude > config.maximum_thrust_n) {
        result *= config.maximum_thrust_n / magnitude;
    }
    if (result.z() < config.minimum_thrust_n) {
        result = {0.0, 0.0, config.minimum_thrust_n};
    }
    return result;
}

}

DynamicsLinearization linearize_dynamics(const DescentState& input, const Vector3& thrust,
                                         double dt, double gravity, double specific_impulse) {
    if (!finite(input) || input.mass <= 0.0 || !thrust.array().isFinite().all() || !std::isfinite(dt) || dt <= 0.0
        || !std::isfinite(gravity) || gravity < 0.0 || !std::isfinite(specific_impulse)
        || specific_impulse <= 0.0) {
        throw std::invalid_argument("invalid guidance dynamics input");
    }
    const Vector7 state_values = vector(input);
    const std::array<double, 3> parameters{dt, gravity, specific_impulse};
    std::array<double, 7> next{};
    std::array<double, 49> state_jacobian{};
    std::array<double, 21> thrust_jacobian{};
    const double* arguments[]{state_values.data(), thrust.data(), parameters.data()};
    double* results[]{next.data(), state_jacobian.data(), thrust_jacobian.data()};
    if (prometheus_guidance_model(arguments, results, nullptr, nullptr, 0) != 0) {
        throw std::runtime_error("guidance model evaluation failed");
    }
    DynamicsLinearization result;
    result.next = state(next.data());
    for (Eigen::Index column = 0; column < 7; ++column) {
        for (Eigen::Index row = 0; row < 7; ++row) {
            result.state_jacobian(row, column) = state_jacobian[static_cast<std::size_t>(row + 7 * column)];
        }
    }
    for (Eigen::Index column = 0; column < 3; ++column) {
        for (Eigen::Index row = 0; row < 7; ++row) {
            result.thrust_jacobian(row, column) = thrust_jacobian[static_cast<std::size_t>(row + 7 * column)];
        }
    }
    if (!finite(result.next) || !result.state_jacobian.array().isFinite().all()
        || !result.thrust_jacobian.array().isFinite().all()) {
        throw std::runtime_error("non-finite guidance model output");
    }
    return result;
}

Guidance::Guidance(GuidanceConfig config) : config_(std::move(config)) {
    const bool valid = config_.horizon_steps >= 2 && std::isfinite(config_.horizon_step_s)
                       && config_.horizon_step_s > 0.0 && std::isfinite(config_.solve_period_s)
                       && config_.solve_period_s > 0.0 && std::isfinite(config_.gravity) && config_.gravity >= 0.0
                       && std::isfinite(config_.specific_impulse_s) && config_.specific_impulse_s > 0.0
                       && std::isfinite(config_.dry_mass_kg) && config_.dry_mass_kg > 0.0
                       && std::isfinite(config_.initial_propellant_kg) && config_.initial_propellant_kg > 0.0
                       && std::isfinite(config_.minimum_thrust_n) && config_.minimum_thrust_n >= 0.0
                       && std::isfinite(config_.maximum_thrust_n)
                       && config_.maximum_thrust_n > config_.minimum_thrust_n
                       && std::isfinite(config_.maximum_gimbal_rad) && config_.maximum_gimbal_rad >= 0.0
                       && std::isfinite(config_.maximum_tilt_rad) && config_.maximum_tilt_rad > 0.0
                       && std::isfinite(config_.throttle_slew_per_s) && config_.throttle_slew_per_s > 0.0
                       && std::isfinite(config_.lateral_acceleration_mps2)
                       && config_.lateral_acceleration_mps2 > 0.0 && std::isfinite(config_.glide_slope)
                       && config_.glide_slope > 0.0 && std::isfinite(config_.fuel_reserve_fraction)
                       && config_.fuel_reserve_fraction >= 0.0 && config_.fuel_reserve_fraction < 1.0
                       && config_.target_position.array().isFinite().all()
                       && config_.target_velocity.array().isFinite().all()
                       && config_.terminal_horizontal_position_m > 0.0
                       && config_.terminal_horizontal_speed_mps > 0.0
                       && config_.terminal_vertical_speed_mps > 0.0 && config_.terminal_altitude_m > 0.0
                       && config_.maximum_iterations > 0 && std::isfinite(config_.solve_time_limit_s)
                       && config_.solve_time_limit_s >= 0.0;
    if (!valid) {
        throw std::invalid_argument("invalid guidance configuration");
    }
}

GuidancePlan Guidance::reference(const DescentState& initial) const {
    GuidancePlan result;
    result.knots.resize(config_.horizon_steps + 1);
    result.knots[0].state = initial;
    const double duration = static_cast<double>(config_.horizon_steps) * config_.horizon_step_s;
    const Vector3 delta = config_.target_position - initial.position;
    const Vector3 a2 = (3.0 * delta - (2.0 * initial.velocity + config_.target_velocity) * duration)
                       / (duration * duration);
    const Vector3 a3 = (-2.0 * delta + (initial.velocity + config_.target_velocity) * duration)
                       / (duration * duration * duration);
    for (std::size_t step = 0; step < config_.horizon_steps; ++step) {
        const double time = (static_cast<double>(step) + 0.5) * config_.horizon_step_s;
        const Vector3 acceleration = 2.0 * a2 + 6.0 * a3 * time;
        const double mass = result.knots[step].state.mass;
        const Vector3 requested = mass * (acceleration + Vector3{0.0, 0.0, config_.gravity});
        result.knots[step].thrust_n = bounded_thrust(config_, requested, mass);
        result.knots[step + 1].state = linearize_dynamics(result.knots[step].state,
                                                          result.knots[step].thrust_n,
                                                          config_.horizon_step_s, config_.gravity,
                                                          config_.specific_impulse_s).next;
    }
    result.knots.back().thrust_n = result.knots[result.knots.size() - 2].thrust_n;
    return result;
}

GuidancePlan Guidance::shifted() const {
    // Resample the previous plan at elapsed horizon time for fallback guidance.
    GuidancePlan result = fallback_plan_;
    result.status = protocol::GuidanceStatus::shifted;
    result.objective = 0.0;
    result.iterations = 0;
    for (std::size_t step = 0; step < result.knots.size(); ++step) {
        const double position = static_cast<double>(step) + fallback_elapsed_s_ / config_.horizon_step_s;
        const std::size_t index = static_cast<std::size_t>(position);
        if (index + 1 >= fallback_plan_.knots.size()) {
            result.knots[step] = fallback_plan_.knots.back();
            continue;
        }
        const double fraction = position - static_cast<double>(index);
        const auto& first = fallback_plan_.knots[index];
        const auto& second = fallback_plan_.knots[index + 1];
        auto& knot = result.knots[step];
        knot.state.position = first.state.position + fraction * (second.state.position - first.state.position);
        knot.state.velocity = first.state.velocity + fraction * (second.state.velocity - first.state.velocity);
        knot.state.mass = first.state.mass + fraction * (second.state.mass - first.state.mass);
        knot.thrust_n = first.thrust_n + fraction * (second.thrust_n - first.thrust_n);
    }
    result.feasible = true;
    return result;
}

GuidancePlan Guidance::braking(const DescentState& initial, const Vector3& previous_thrust) const {
    GuidancePlan result;
    result.status = protocol::GuidanceStatus::braking;
    result.knots.resize(config_.horizon_steps + 1);
    result.knots[0].state = initial;
    const double altitude = std::max(1.0, initial.position.z() - config_.target_position.z());
    const Vector3 horizontal = -0.2 * initial.position - 0.8 * initial.velocity;
    const double stop = initial.velocity.z() < 0.0 ? initial.velocity.z() * initial.velocity.z() / (2.0 * altitude) : 0.0;
    Vector3 requested{horizontal.x(), horizontal.y(), initial.mass * (config_.gravity + stop)};
    requested = bounded_thrust(config_, requested, initial.mass);
    const double slew = config_.maximum_thrust_n * config_.throttle_slew_per_s * config_.horizon_step_s;
    if (previous_thrust.norm() > 0.0 && std::abs(requested.norm() - previous_thrust.norm()) > slew) {
        const double magnitude = previous_thrust.norm() + std::copysign(slew, requested.norm() - previous_thrust.norm());
        requested = requested.normalized() * magnitude;
    }
    for (std::size_t step = 0; step < config_.horizon_steps; ++step) {
        result.knots[step].thrust_n = requested;
        result.knots[step + 1].state = linearize_dynamics(result.knots[step].state, requested,
                                                          config_.horizon_step_s, config_.gravity,
                                                          config_.specific_impulse_s).next;
    }
    result.knots.back().thrust_n = requested;
    result.feasible = true;
    result.constraint_margin = margins(result, previous_thrust);
    return result;
}

std::array<double, 8> Guidance::margins(const GuidancePlan& value, const Vector3& previous_thrust) const {
    std::array<double, 8> result;
    result.fill(std::numeric_limits<double>::infinity());
    double previous_magnitude = previous_thrust.norm();
    const double slew = config_.maximum_thrust_n * config_.throttle_slew_per_s * config_.horizon_step_s;
    const double reserve_mass = config_.dry_mass_kg
                                + config_.fuel_reserve_fraction * config_.initial_propellant_kg;
    for (std::size_t step = 0; step < value.knots.size(); ++step) {
        const auto& knot = value.knots[step];
        result[7] = std::min(result[7], knot.state.mass - reserve_mass);
        result[5] = std::min(result[5], config_.glide_slope
                                           * (knot.state.position.z() - config_.target_position.z())
                                       - (knot.state.position - config_.target_position).head<2>().norm());
        if (step == config_.horizon_steps) {
            break;
        }
        const double magnitude = knot.thrust_n.norm();
        result[0] = std::min(result[0], std::min(magnitude - config_.minimum_thrust_n,
                                                 config_.maximum_thrust_n - magnitude));
        const double angle = std::atan2(knot.thrust_n.head<2>().norm(), std::max(0.0, knot.thrust_n.z()));
        result[1] = std::min(result[1], config_.maximum_gimbal_rad - angle);
        result[2] = std::min(result[2], config_.maximum_tilt_rad - angle);
        result[3] = std::min(result[3], slew - std::abs(magnitude - previous_magnitude));
        result[4] = std::min(result[4], config_.lateral_acceleration_mps2
                                           - knot.thrust_n.head<2>().norm() / knot.state.mass);
        previous_magnitude = magnitude;
    }
    const auto& terminal = value.knots.back().state;
    result[6] = std::min({config_.terminal_horizontal_position_m
                              - (terminal.position - config_.target_position).head<2>().norm(),
                          terminal.position.z() - config_.target_position.z(),
                          config_.target_position.z() + config_.terminal_altitude_m - terminal.position.z(),
                          config_.terminal_horizontal_speed_mps
                              - (terminal.velocity - config_.target_velocity).head<2>().norm(),
                          config_.terminal_vertical_speed_mps - std::abs(terminal.velocity.z())});
    return result;
}

bool Guidance::constraints_satisfied(const GuidancePlan& value, const Vector3& previous_thrust,
                                     double tolerance) const {
    const auto constraint_margin = margins(value, previous_thrust);
    return std::all_of(constraint_margin.begin(), constraint_margin.end(),
                       [tolerance](double margin) { return std::isfinite(margin) && margin >= -tolerance; });
}

GuidancePlan Guidance::solve(const DescentState& initial, const Vector3& previous_thrust, GuidanceFault fault) {
    if (!finite(initial) || initial.mass <= config_.dry_mass_kg || !previous_thrust.array().isFinite().all()) {
        throw std::invalid_argument("invalid guidance state");
    }
    ++solve_count_;
    if (fault != GuidanceFault::none) {
        if (fallback_plan_.knots.size() == config_.horizon_steps + 1) {
            fallback_elapsed_s_ += config_.solve_period_s;
            plan_ = shifted();
        } else {
            plan_ = braking(initial, previous_thrust);
            fallback_plan_ = plan_;
            fallback_elapsed_s_ = 0.0;
        }
        plan_.solve_status = fault == GuidanceFault::timeout ? protocol::GuidanceStatus::timeout
                                                             : protocol::GuidanceStatus::infeasible;
        plan_.constraint_margin = margins(plan_, previous_thrust);
        return plan_;
    }

    GuidancePlan reference_plan = reference(initial);

    const OSQPInt state_count = static_cast<OSQPInt>(state_size * (config_.horizon_steps + 1));
    const OSQPInt variable_count = state_count
                                   + static_cast<OSQPInt>(control_size * config_.horizon_steps);
    const auto state_index = [](std::size_t step, std::size_t component) {
        return static_cast<OSQPInt>(state_size * step + component);
    };
    const auto control_index = [state_count](std::size_t step, std::size_t component) {
        return state_count + static_cast<OSQPInt>(control_size * step + component);
    };

    using Triplet = Eigen::Triplet<double, OSQPInt>;
    std::vector<Triplet> objective_entries;
    std::vector<double> linear(static_cast<std::size_t>(variable_count), 0.0);
    const auto add_quadratic = [&](OSQPInt index, double weight, double target) {
        objective_entries.emplace_back(index, index, 2.0 * weight);
        linear[static_cast<std::size_t>(index)] -= 2.0 * weight * target;
    };
    for (std::size_t step = 0; step <= config_.horizon_steps; ++step) {
        const bool terminal = step == config_.horizon_steps;
        const double position_weight = terminal ? 500.0 : 0.1;
        const double velocity_weight = terminal ? 200.0 : 0.5;
        const auto reference_state = vector(reference_plan.knots[step].state);
        for (std::size_t component = 0; component < 3; ++component) {
            const auto index = static_cast<Eigen::Index>(component);
            add_quadratic(state_index(step, component), position_weight,
                          reference_state[index]);
            add_quadratic(state_index(step, component + 3), velocity_weight,
                          reference_state[index + 3]);
            if (terminal) {
                add_quadratic(state_index(step, component), 1.0, config_.target_position[index]);
                add_quadratic(state_index(step, component + 3), 1.0, config_.target_velocity[index]);
            }
        }
        add_quadratic(state_index(step, 6), 1e-9, reference_state[6]);
    }
    linear[static_cast<std::size_t>(state_index(config_.horizon_steps, 6))] -= 0.05;
    for (std::size_t step = 0; step < config_.horizon_steps; ++step) {
        for (std::size_t component = 0; component < 3; ++component) {
            add_quadratic(control_index(step, component), 1e-8, 0.0);
            if (step > 0) {
                const OSQPInt previous = control_index(step - 1, component);
                const OSQPInt current = control_index(step, component);
                objective_entries.emplace_back(previous, previous, 2e-7);
                objective_entries.emplace_back(current, current, 2e-7);
                objective_entries.emplace_back(previous, current, -2e-7);
            }
        }
    }

    std::vector<Triplet> constraint_entries;
    std::vector<double> lower;
    std::vector<double> upper;
    const auto row = [&](const std::vector<std::pair<OSQPInt, double>>& entries, double minimum, double maximum) {
        const OSQPInt index = static_cast<OSQPInt>(lower.size());
        for (const auto& [column, value] : entries) {
            constraint_entries.emplace_back(index, column, value);
        }
        lower.push_back(minimum);
        upper.push_back(maximum);
    };
    const double infinity = OSQP_INFTY;
    const Vector7 initial_vector = vector(initial);
    for (std::size_t component = 0; component < state_size; ++component) {
        row({{state_index(0, component), 1.0}}, initial_vector[static_cast<Eigen::Index>(component)],
            initial_vector[static_cast<Eigen::Index>(component)]);
    }
    for (std::size_t step = 0; step < config_.horizon_steps; ++step) {
        const auto model = linearize_dynamics(reference_plan.knots[step].state,
                                              reference_plan.knots[step].thrust_n,
                                              config_.horizon_step_s, config_.gravity,
                                              config_.specific_impulse_s);
        const Vector7 reference_state = vector(reference_plan.knots[step].state);
        const Vector7 next_reference = vector(model.next);
        const Vector7 defect = next_reference - model.state_jacobian * reference_state
                               - model.thrust_jacobian * reference_plan.knots[step].thrust_n;
        for (std::size_t component = 0; component < state_size; ++component) {
            std::vector<std::pair<OSQPInt, double>> entries{{state_index(step + 1, component), 1.0}};
            for (std::size_t column = 0; column < state_size; ++column) {
                entries.emplace_back(state_index(step, column),
                                     -model.state_jacobian(static_cast<Eigen::Index>(component),
                                                           static_cast<Eigen::Index>(column)));
            }
            for (std::size_t column = 0; column < control_size; ++column) {
                entries.emplace_back(control_index(step, column),
                                     -model.thrust_jacobian(static_cast<Eigen::Index>(component),
                                                            static_cast<Eigen::Index>(column)));
            }
            row(entries, defect[static_cast<Eigen::Index>(component)],
                defect[static_cast<Eigen::Index>(component)]);
        }
    }

    const double reserve_mass = config_.dry_mass_kg
                                + config_.fuel_reserve_fraction * config_.initial_propellant_kg;
    const double facet_scale = std::cos(std::numbers::pi / static_cast<double>(facets));
    for (std::size_t step = 0; step <= config_.horizon_steps; ++step) {
        row({{state_index(step, 6), 1.0}}, reserve_mass, infinity);
        row({{state_index(step, 2), 1.0}}, config_.target_position.z(), infinity);
        for (std::size_t facet = 0; facet < facets; ++facet) {
            const double angle = 2.0 * std::numbers::pi * static_cast<double>(facet)
                                 / static_cast<double>(facets);
            const double x = std::cos(angle);
            const double y = std::sin(angle);
            row({{state_index(step, 0), x}, {state_index(step, 1), y},
                 {state_index(step, 2), -config_.glide_slope * facet_scale}},
                -infinity,
                x * config_.target_position.x() + y * config_.target_position.y()
                    - config_.glide_slope * facet_scale * config_.target_position.z()
                    - (step == 0 ? 0.0 : glide_buffer * facet_scale));
        }
    }

    // Linear facets approximate gimbal, tilt, and lateral acceleration cones.
    const double thrust_cone = std::tan(std::min(config_.maximum_gimbal_rad, config_.maximum_tilt_rad));
    const double maximum_vertical = config_.maximum_thrust_n / std::sqrt(1.0 + thrust_cone * thrust_cone);
    const double slew = config_.maximum_thrust_n * config_.throttle_slew_per_s * config_.horizon_step_s;
    for (std::size_t step = 0; step < config_.horizon_steps; ++step) {
        row({{control_index(step, 2), 1.0}}, config_.minimum_thrust_n, maximum_vertical);
        const double reference_mass = reference_plan.knots[step].state.mass;
        for (std::size_t facet = 0; facet < facets; ++facet) {
            const double angle = 2.0 * std::numbers::pi * static_cast<double>(facet)
                                 / static_cast<double>(facets);
            const double x = std::cos(angle);
            const double y = std::sin(angle);
            row({{control_index(step, 0), x}, {control_index(step, 1), y},
                 {control_index(step, 2), -std::tan(config_.maximum_gimbal_rad) * facet_scale}},
                -infinity, 0.0);
            row({{control_index(step, 0), x}, {control_index(step, 1), y},
                 {control_index(step, 2), -std::tan(config_.maximum_tilt_rad) * facet_scale}},
                -infinity, 0.0);
            row({{control_index(step, 0), x}, {control_index(step, 1), y}}, -infinity,
                reference_mass * config_.lateral_acceleration_mps2 * facet_scale);
        }
        Vector3 direction = reference_plan.knots[step].thrust_n;
        if (direction.norm() == 0.0) {
            direction = Vector3::UnitZ();
        } else {
            direction.normalize();
        }
        std::vector<std::pair<OSQPInt, double>> entries;
        for (std::size_t component = 0; component < 3; ++component) {
            entries.emplace_back(control_index(step, component), direction[static_cast<Eigen::Index>(component)]);
        }
        double reference_magnitude{};
        if (step == 0) {
            reference_magnitude = previous_thrust.norm();
        } else {
            reference_magnitude = reference_plan.knots[step - 1].thrust_n.norm();
            for (std::size_t component = 0; component < 3; ++component) {
                entries.emplace_back(control_index(step - 1, component),
                                     -direction[static_cast<Eigen::Index>(component)]);
            }
            reference_magnitude = 0.0;
        }
        row(entries, reference_magnitude - slew, reference_magnitude + slew);
    }

    const std::size_t terminal = config_.horizon_steps;
    for (std::size_t facet = 0; facet < facets; ++facet) {
        const double angle = 2.0 * std::numbers::pi * static_cast<double>(facet)
                             / static_cast<double>(facets);
        const double x = std::cos(angle);
        const double y = std::sin(angle);
        row({{state_index(terminal, 0), x}, {state_index(terminal, 1), y}}, -infinity,
            facet_scale * config_.terminal_horizontal_position_m
                + x * config_.target_position.x() + y * config_.target_position.y());
        row({{state_index(terminal, 3), x}, {state_index(terminal, 4), y}}, -infinity,
            facet_scale * config_.terminal_horizontal_speed_mps
                + x * config_.target_velocity.x() + y * config_.target_velocity.y());
    }
    row({{state_index(terminal, 2), 1.0}}, config_.target_position.z(),
        config_.target_position.z() + config_.terminal_altitude_m);
    row({{state_index(terminal, 5), 1.0}}, -config_.terminal_vertical_speed_mps, 0.0);

    Eigen::SparseMatrix<double, Eigen::ColMajor, OSQPInt> objective(variable_count, variable_count);
    objective.setFromTriplets(objective_entries.begin(), objective_entries.end());
    objective.makeCompressed();
    Eigen::SparseMatrix<double, Eigen::ColMajor, OSQPInt> constraints(
        static_cast<OSQPInt>(lower.size()), variable_count);
    constraints.setFromTriplets(constraint_entries.begin(), constraint_entries.end());
    constraints.makeCompressed();
    OSQPCscMatrix* objective_matrix = OSQPCscMatrix_new(variable_count, variable_count,
                                                        static_cast<OSQPInt>(objective.nonZeros()),
                                                        objective.valuePtr(), objective.innerIndexPtr(),
                                                        objective.outerIndexPtr());
    OSQPCscMatrix* constraint_matrix = OSQPCscMatrix_new(static_cast<OSQPInt>(lower.size()), variable_count,
                                                         static_cast<OSQPInt>(constraints.nonZeros()),
                                                         constraints.valuePtr(), constraints.innerIndexPtr(),
                                                         constraints.outerIndexPtr());
    if (objective_matrix == nullptr || constraint_matrix == nullptr) {
        OSQPCscMatrix_free(objective_matrix);
        OSQPCscMatrix_free(constraint_matrix);
        throw std::runtime_error("cannot allocate guidance matrices");
    }
    OSQPSettings settings;
    osqp_set_default_settings(&settings);
    settings.verbose = 0;
    settings.polishing = 0;
    settings.warm_starting = 1;
    settings.adaptive_rho = OSQP_ADAPTIVE_RHO_UPDATE_ITERATIONS;
    settings.adaptive_rho_interval = 25;
    settings.scaling = 10;
    settings.max_iter = static_cast<OSQPInt>(config_.maximum_iterations);
    settings.eps_abs = 5e-5;
    settings.eps_rel = 5e-5;
    settings.scaled_termination = 1;
    settings.check_termination = 1;
    settings.check_dualgap = 0;
    if (config_.solve_time_limit_s > 0.0) {
        settings.time_limit = config_.solve_time_limit_s;
    }
    OSQPSolver* solver{};
    const OSQPInt setup = osqp_setup(&solver, objective_matrix, linear.data(), constraint_matrix,
                                     lower.data(), upper.data(), static_cast<OSQPInt>(lower.size()),
                                     variable_count, &settings);
    std::vector<double> warm_start(static_cast<std::size_t>(variable_count));
    for (std::size_t step = 0; step <= config_.horizon_steps; ++step) {
        const Vector7 reference_state = vector(reference_plan.knots[step].state);
        for (std::size_t component = 0; component < state_size; ++component) {
            warm_start[static_cast<std::size_t>(state_index(step, component))] =
                reference_state[static_cast<Eigen::Index>(component)];
        }
        if (step < config_.horizon_steps) {
            for (std::size_t component = 0; component < control_size; ++component) {
                warm_start[static_cast<std::size_t>(control_index(step, component))] =
                    reference_plan.knots[step].thrust_n[static_cast<Eigen::Index>(component)];
            }
        }
    }
    const OSQPInt warm = setup == 0 ? osqp_warm_start(solver, warm_start.data(), nullptr) : setup;
    const OSQPInt solved = warm == 0 ? osqp_solve(solver) : warm;
    const bool time_limit_reached = config_.solve_time_limit_s > 0.0 && solver != nullptr
                                    && solver->info != nullptr
                                    && solver->info->run_time >= config_.solve_time_limit_s;
    const bool success = setup == 0 && solved == 0 && solver != nullptr && solver->solution != nullptr
                         && solver->info->status_val == OSQP_SOLVED && !time_limit_reached;
    const std::uint32_t attempt_iterations = solver != nullptr && solver->info != nullptr
                                                 ? static_cast<std::uint32_t>(solver->info->iter)
                                                 : 0;
    const double attempt_objective = solver != nullptr && solver->info != nullptr
                                         ? solver->info->obj_val
                                         : 0.0;

    GuidancePlan result;
    if (success) {
        result.status = protocol::GuidanceStatus::solved;
        result.solve_status = protocol::GuidanceStatus::solved;
        result.objective = solver->info->obj_val;
        result.iterations = static_cast<std::uint32_t>(solver->info->iter);
        result.knots.resize(config_.horizon_steps + 1);
        for (std::size_t step = 0; step <= config_.horizon_steps; ++step) {
            std::array<double, state_size> values{};
            for (std::size_t component = 0; component < state_size; ++component) {
                values[component] = solver->solution->x[state_index(step, component)];
            }
            result.knots[step].state = state(values.data());
            if (step == config_.horizon_steps) {
                continue;
            }
            for (std::size_t component = 0; component < 3; ++component) {
                result.knots[step].thrust_n[static_cast<Eigen::Index>(component)] =
                    solver->solution->x[control_index(step, component)];
            }
        }
        result.knots.back().thrust_n = result.knots[result.knots.size() - 2].thrust_n;
        result.constraint_margin = margins(result, previous_thrust);
        result.feasible = constraints_satisfied(result, previous_thrust, 1e-4);
    }
    if (solver != nullptr) {
        if (solver->info != nullptr && (solver->info->status_val == OSQP_MAX_ITER_REACHED
                                        || solver->info->status_val == OSQP_TIME_LIMIT_REACHED
                                        || time_limit_reached)) {
            result.solve_status = protocol::GuidanceStatus::timeout;
        }
        osqp_cleanup(solver);
    }
    OSQPCscMatrix_free(objective_matrix);
    OSQPCscMatrix_free(constraint_matrix);

    if (!success || !result.feasible) {
        if (fallback_plan_.knots.size() == config_.horizon_steps + 1) {
            fallback_elapsed_s_ += config_.solve_period_s;
            plan_ = shifted();
        } else {
            plan_ = braking(initial, previous_thrust);
            fallback_plan_ = plan_;
            fallback_elapsed_s_ = 0.0;
        }
        plan_.solve_status = result.solve_status == protocol::GuidanceStatus::timeout
                                 ? protocol::GuidanceStatus::timeout
                                 : protocol::GuidanceStatus::infeasible;
        plan_.iterations = attempt_iterations;
        plan_.objective = attempt_objective;
        plan_.constraint_margin = margins(plan_, previous_thrust);
        return plan_;
    }
    plan_ = std::move(result);
    fallback_plan_ = plan_;
    fallback_elapsed_s_ = 0.0;
    return plan_;
}

const GuidanceConfig& Guidance::config() const {
    return config_;
}

const GuidancePlan& Guidance::plan() const {
    return plan_;
}

std::uint64_t Guidance::solve_count() const {
    return solve_count_;
}

}
