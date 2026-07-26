#include <prometheus/flight/executive.hpp>
#include <prometheus/flight/rust_executive.hpp>

#include <algorithm>
#include <cmath>
#include <condition_variable>
#include <latch>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <thread>
#include <utility>

#ifdef _WIN32
#include <windows.h>
#endif

namespace prometheus::flight {
namespace {

bool terminal(protocol::FlightMode mode) {
    return mode == protocol::FlightMode::touchdown || mode == protocol::FlightMode::failure_declaration;
}

std::uint32_t bit(protocol::FlightFault fault) {
    return static_cast<std::uint32_t>(fault);
}

#ifdef PROMETHEUS_WITH_RUST_CORE
bool guidance_active(protocol::FlightMode mode) {
    return mode == protocol::FlightMode::powered_descent
           || mode == protocol::FlightMode::terminal_descent;
}

bool ignition_active(protocol::FlightMode mode) {
    return mode == protocol::FlightMode::ignition
           || mode == protocol::FlightMode::powered_descent
           || mode == protocol::FlightMode::terminal_descent;
}

GuidanceFallback fallback_for(protocol::GuidanceStatus status) {
    if (status == protocol::GuidanceStatus::shifted) {
        return GuidanceFallback::shifted;
    }
    if (status == protocol::GuidanceStatus::braking
        || status == protocol::GuidanceStatus::infeasible
        || status == protocol::GuidanceStatus::timeout) {
        return GuidanceFallback::braking;
    }
    return GuidanceFallback::none;
}

bool same_command(const protocol::ActuatorCommand& first, const protocol::ActuatorCommand& second) {
    if (first.sequence != second.sequence || first.command_time_ns != second.command_time_ns
        || first.valid_until_ns != second.valid_until_ns || first.engines.size() != second.engines.size()) {
        return false;
    }
    for (std::size_t index = 0; index < first.engines.size(); ++index) {
        const auto& left = first.engines[index];
        const auto& right = second.engines[index];
        if (left.engine_id != right.engine_id || left.ignite != right.ignite
            || left.throttle != right.throttle || left.gimbal_x_rad != right.gimbal_x_rad
            || left.gimbal_y_rad != right.gimbal_y_rad) {
            return false;
        }
    }
    return true;
}
#endif

}

class GuidanceWorker {
public:
    struct Request {
        protocol::TimeNs time_ns{};
        DescentState state;
        Vector3 previous_thrust{Vector3::Zero()};
        GuidanceFault fault{GuidanceFault::none};
    };

    struct Result {
        protocol::TimeNs time_ns{};
        GuidancePlan plan;
    };

    GuidanceWorker(GuidanceConfig config, std::uintptr_t affinity_mask)
        : guidance_(std::move(config)), affinity_mask_(affinity_mask),
          thread_([this](std::stop_token stop) { run(stop); }) {
        initialized_.wait();
        if (!initialized_ok_) {
            throw std::runtime_error("unable to isolate guidance worker");
        }
    }

    ~GuidanceWorker() {
        thread_.request_stop();
        ready_.notify_one();
    }

    bool submit(Request request) {
        std::lock_guard lock(mutex_);
        // One in-flight solve keeps each result tied to a single request epoch.
        if (request_ || result_ || working_) {
            return false;
        }
        request_ = std::move(request);
        ready_.notify_one();
        return true;
    }

    std::optional<Result> take() {
        std::lock_guard lock(mutex_);
        auto result = std::move(result_);
        result_.reset();
        return result;
    }

private:
    void run(std::stop_token stop) {
#ifdef _WIN32
        initialized_ok_ = affinity_mask_ == 0 || SetThreadAffinityMask(GetCurrentThread(), affinity_mask_);
#else
        initialized_ok_ = true;
#endif
        initialized_.count_down();
        if (!initialized_ok_) {
            return;
        }
        std::unique_lock lock(mutex_);
        while (!stop.stop_requested()) {
            ready_.wait(lock, [this, &stop] { return stop.stop_requested() || request_.has_value(); });
            if (stop.stop_requested()) {
                break;
            }
            Request request = std::move(*request_);
            request_.reset();
            working_ = true;
            lock.unlock();
            Result result{request.time_ns, guidance_.solve(request.state, request.previous_thrust, request.fault)};
            lock.lock();
            working_ = false;
            result_ = std::move(result);
        }
    }

    Guidance guidance_;
    std::uintptr_t affinity_mask_{};
    std::latch initialized_{1};
    bool initialized_ok_{};
    std::mutex mutex_;
    std::condition_variable ready_;
    std::optional<Request> request_;
    std::optional<Result> result_;
    bool working_{};
    std::jthread thread_;
};

FlightExecutive::FlightExecutive(ExecutiveConfig config)
    : config_(std::move(config)),
      guidance_(config_.asynchronous_guidance ? nullptr : std::make_unique<Guidance>(config_.guidance)),
      guidance_worker_(config_.asynchronous_guidance
                           ? std::make_unique<GuidanceWorker>(config_.guidance, config_.guidance_affinity_mask)
                           : nullptr),
      controller_(config_.control),
      estimated_mass_(config_.guidance.dry_mass_kg + config_.guidance.initial_propellant_kg) {
    if (config_.control_period_ns <= 0 || config_.guidance_period_ns <= config_.control_period_ns
        || config_.guidance_period_ns % config_.control_period_ns != 0 || config_.navigation_convergence_ns < 0
        || !std::isfinite(config_.terminal_descent_altitude_m) || !std::isfinite(config_.touchdown_altitude_m)
        || !std::isfinite(config_.touchdown_tolerance_m) || config_.touchdown_tolerance_m < 0.0
        || config_.terminal_descent_altitude_m <= config_.touchdown_altitude_m
        || config_.fault_debounce_ticks == 0 || !std::isfinite(config_.thrust_residual_limit)
        || config_.thrust_residual_limit <= 0.0
        || std::llround(config_.control.control_step_s * 1e9) != config_.control_period_ns
        || std::llround(config_.guidance.solve_period_s * 1e9) != config_.guidance_period_ns) {
        throw std::invalid_argument("invalid executive configuration");
    }
    if (config_.backend != ExecutiveBackend::cpp) {
        rust_core_ = std::make_unique<RustFlightCore>(config_);
    }
}

FlightExecutive::~FlightExecutive() = default;

Vector3 FlightExecutive::acknowledged_thrust(const protocol::ActuatorAcknowledgement& acknowledgement) const {
    Vector3 result{Vector3::Zero()};
    for (const auto& engine : acknowledgement.engines) {
        if (!engine.ignited || engine.faulted) {
            continue;
        }
        Vector3 direction{std::sin(engine.gimbal_x_rad), std::sin(engine.gimbal_y_rad),
                          std::cos(engine.gimbal_x_rad) * std::cos(engine.gimbal_y_rad)};
        result += config_.control.engine_maximum_thrust_n * engine.throttle * direction.normalized();
    }
    return result;
}

void FlightExecutive::update_thrust_scale(const ExecutiveInput& input) {
    const Vector3 nominal = acknowledged_thrust(input.acknowledgement);
    if (!input.specific_force_valid || nominal.squaredNorm() == 0.0) {
        return;
    }
    // Low-pass the observed thrust ratio before updating mass flow.
    const double observed = input.specific_force_b.dot(nominal) * estimated_mass_ / nominal.squaredNorm();
    thrust_scale_ += 0.01 * (std::clamp(observed, 0.5, 1.5) - thrust_scale_);
}

void FlightExecutive::update_mass(const protocol::ActuatorAcknowledgement& acknowledgement) {
    double thrust{};
    for (const auto& engine : acknowledgement.engines) {
        if (engine.ignited && !engine.faulted) {
            thrust += engine.throttle * config_.control.engine_maximum_thrust_n;
        }
    }
    const double dt = static_cast<double>(config_.control_period_ns) * 1e-9;
    estimated_mass_ = std::max(config_.guidance.dry_mass_kg,
                               estimated_mass_ - dt * thrust * thrust_scale_
                                                     / (config_.guidance.specific_impulse_s * 9.80665));
}

void FlightExecutive::update_mode(const ExecutiveInput& input) {
    if (terminal(mode_)) {
        return;
    }
    if (input.navigation.valid) {
        if (navigation_valid_since_ns_ < 0) {
            navigation_valid_since_ns_ = input.time_ns;
        }
    } else {
        navigation_valid_since_ns_ = -1;
    }
    const bool propulsion_lost = !input.acknowledgement.engines.empty()
                                 && std::all_of(input.acknowledgement.engines.begin(),
                                                input.acknowledgement.engines.end(),
                                                [](const auto& engine) { return engine.faulted; });
    const bool imu_failed = input.navigation.diagnostics[0].health == protocol::SensorHealth::failed
                            && input.navigation.diagnostics[0].data_age_ns >= config_.control_period_ns;
    if (propulsion_lost || (imu_failed && mode_ != protocol::FlightMode::initialization
                            && mode_ != protocol::FlightMode::navigation_convergence)) {
        mode_ = protocol::FlightMode::failure_declaration;
        return;
    }
    switch (mode_) {
    case protocol::FlightMode::initialization:
        if (control_count_ > 0) {
            mode_ = protocol::FlightMode::navigation_convergence;
        }
        break;
    case protocol::FlightMode::navigation_convergence:
        if (navigation_valid_since_ns_ >= 0
            && input.time_ns - navigation_valid_since_ns_ >= config_.navigation_convergence_ns) {
            mode_ = protocol::FlightMode::ignition;
        }
        break;
    case protocol::FlightMode::ignition:
        if (std::any_of(input.acknowledgement.engines.begin(), input.acknowledgement.engines.end(),
                        [](const auto& engine) { return engine.ignited && !engine.faulted; })) {
            mode_ = input.navigation.position[2] <= config_.terminal_descent_altitude_m
                        ? protocol::FlightMode::terminal_descent
                        : protocol::FlightMode::powered_descent;
        }
        break;
    case protocol::FlightMode::powered_descent:
        if (input.navigation.position[2] <= config_.terminal_descent_altitude_m) {
            mode_ = protocol::FlightMode::terminal_descent;
        }
        break;
    case protocol::FlightMode::terminal_descent:
        if (input.navigation.position[2] <= config_.touchdown_altitude_m + config_.touchdown_tolerance_m
            && input.navigation.velocity[2] >= -config_.guidance.terminal_vertical_speed_mps
            && input.navigation.velocity[2] <= 0.0) {
            mode_ = protocol::FlightMode::touchdown;
        }
        break;
    case protocol::FlightMode::touchdown:
    case protocol::FlightMode::failure_declaration:
        break;
    }
}

double FlightExecutive::thrust_residual(const ExecutiveInput& input) const {
    if (!input.specific_force_valid) {
        return 0.0;
    }
    return (input.specific_force_b - thrust_scale_ * acknowledged_thrust(input.acknowledgement)
                                        / estimated_mass_).norm();
}

DescentState FlightExecutive::guidance_state(const ExecutiveInput& input) const {
    DescentState state;
    state.position = {input.navigation.position[0], input.navigation.position[1], input.navigation.position[2]};
    state.velocity = {input.navigation.velocity[0], input.navigation.velocity[1], input.navigation.velocity[2]};
    state.mass = estimated_mass_;
    return state;
}

void FlightExecutive::apply_plan(GuidancePlan plan) {
    plan_ = std::move(plan);
    if (!plan_.knots.empty()) {
        desired_thrust_n_ = plan_.knots.front().thrust_n;
        previous_thrust_n_ = desired_thrust_n_;
    }
}

void FlightExecutive::update_faults(const ExecutiveInput& input, const GuidancePlan& plan,
                                    const ControlOutput& control, double residual) {
    bool sensor_timeout{};
    bool excessive_innovation{};
    for (std::size_t index = 0; index < input.navigation.diagnostics.size(); ++index) {
        const auto& diagnostic = input.navigation.diagnostics[index];
        sensor_timeout = sensor_timeout || diagnostic.health == protocol::SensorHealth::failed;
        if (diagnostic.health == protocol::SensorHealth::degraded
            && diagnostic.rejected_count > rejected_counts_[index]) {
            innovation_counts_[index] += static_cast<std::size_t>(diagnostic.rejected_count
                                                                  - rejected_counts_[index]);
        } else if (diagnostic.accepted_count > accepted_counts_[index]) {
            innovation_counts_[index] = 0;
        }
        excessive_innovation = excessive_innovation
                                || innovation_counts_[index] >= config_.fault_debounce_ticks;
        accepted_counts_[index] = diagnostic.accepted_count;
        rejected_counts_[index] = diagnostic.rejected_count;
    }
    if (excessive_innovation) {
        faults_ |= bit(protocol::FlightFault::excessive_innovation);
    }
    const bool actuator_saturation = control.saturated;
    const bool guidance_failure = plan.status == protocol::GuidanceStatus::shifted
                                  || plan.status == protocol::GuidanceStatus::braking
                                  || plan.status == protocol::GuidanceStatus::infeasible
                                  || plan.status == protocol::GuidanceStatus::timeout;
    const std::array conditions{sensor_timeout, residual > config_.thrust_residual_limit,
                                actuator_saturation, guidance_failure};
    const std::array bits{protocol::FlightFault::sensor_timeout, protocol::FlightFault::thrust_residual,
                          protocol::FlightFault::actuator_saturation, protocol::FlightFault::guidance_infeasible};
    const std::array indices{0U, 2U, 3U, 4U};
    for (std::size_t index = 0; index < conditions.size(); ++index) {
        auto& count = fault_counts_[indices[index]];
        count = conditions[index] ? count + 1 : 0;
        if (count >= config_.fault_debounce_ticks) {
            faults_ |= bit(bits[index]);
        }
    }
}

ExecutiveOutput FlightExecutive::step(const ExecutiveInput& input) {
    if (input.time_ns < 0 || input.navigation.time_ns != input.time_ns || input.navigation.sequence != input.sequence
        || !input.angular_rate_b.array().isFinite().all()
        || (input.specific_force_valid && !input.specific_force_b.array().isFinite().all())) {
        throw std::invalid_argument("invalid executive input");
    }
    update_thrust_scale(input);
    update_mass(input.acknowledgement);
#ifdef PROMETHEUS_WITH_RUST_CORE
    const bool rust_authoritative = config_.backend == ExecutiveBackend::rust;
    const bool comparing = config_.backend == ExecutiveBackend::compare;
    RustPreDecision rust_pre;
    if (rust_core_) {
        rust_pre = rust_core_->pre_step(input);
    }
    if (rust_authoritative) {
        mode_ = rust_pre.mode;
    } else {
        update_mode(input);
    }
    const bool cpp_guidance_active = guidance_active(mode_);
    const bool cpp_ignite = ignition_active(mode_);
    if (comparing && (rust_pre.mode != mode_ || rust_pre.guidance_active != cpp_guidance_active
                      || rust_pre.ignite != cpp_ignite)) {
        throw std::runtime_error("Rust flight-mode decision mismatch");
    }
    const bool run_guidance = rust_authoritative ? rust_pre.guidance_active : cpp_guidance_active;
#else
    update_mode(input);
    const bool run_guidance = mode_ == protocol::FlightMode::powered_descent
                              || mode_ == protocol::FlightMode::terminal_descent;
#endif
    if (input.navigation.valid && input.time_ns >= next_guidance_ns_ && run_guidance) {
        if (config_.asynchronous_guidance) {
            if (guidance_due_ns_) {
                const auto result = guidance_worker_->take();
                if (result && input.time_ns == *guidance_due_ns_) {
                    apply_plan(std::move(result->plan));
                } else if (!result && input.time_ns == *guidance_due_ns_) {
                    ++guidance_deadline_overruns_;
                }
                if (result) {
                    guidance_due_ns_.reset();
                }
            }
            if (!guidance_due_ns_) {
                if (guidance_worker_->submit({input.time_ns, guidance_state(input), previous_thrust_n_,
                                              input.guidance_fault})) {
                    guidance_due_ns_ = input.time_ns + config_.guidance_period_ns;
                    ++guidance_jobs_;
                } else {
                    ++guidance_drops_;
                }
            } else {
                ++guidance_drops_;
            }
        } else {
            apply_plan(guidance_->solve(guidance_state(input), previous_thrust_n_, input.guidance_fault));
        }
        next_guidance_ns_ = input.time_ns + config_.guidance_period_ns;
    }
#ifdef PROMETHEUS_WITH_RUST_CORE
    const bool cpp_hover = desired_thrust_n_.norm() == 0.0;
    RustGuidanceDecision rust_guidance;
    if (rust_core_) {
        rust_guidance = rust_core_->guidance(plan_.status, !cpp_hover);
    }
    if (comparing && (rust_guidance.fallback != fallback_for(plan_.status)
                      || rust_guidance.use_hover != cpp_hover)) {
        throw std::runtime_error("Rust fallback decision mismatch");
    }
    if (rust_authoritative ? rust_guidance.use_hover : cpp_hover) {
        desired_thrust_n_ = {0.0, 0.0, estimated_mass_ * config_.guidance.gravity};
    }
#else
    if (desired_thrust_n_.norm() == 0.0) {
        desired_thrust_n_ = {0.0, 0.0, estimated_mass_ * config_.guidance.gravity};
    }
#endif
    ControlInput control_input;
    control_input.sequence = input.sequence;
    control_input.time_ns = input.time_ns;
#ifdef PROMETHEUS_WITH_RUST_CORE
    control_input.ignite = rust_authoritative ? rust_pre.ignite : cpp_ignite;
#else
    control_input.ignite = mode_ == protocol::FlightMode::ignition
                           || mode_ == protocol::FlightMode::powered_descent
                           || mode_ == protocol::FlightMode::terminal_descent;
#endif
    control_input.desired_thrust_n = desired_thrust_n_ / thrust_scale_;
    control_input.attitude_nb = {input.navigation.attitude_nb[0], input.navigation.attitude_nb[1],
                                 input.navigation.attitude_nb[2], input.navigation.attitude_nb[3]};
    control_input.angular_rate_b = input.angular_rate_b;
    const auto control = controller_.update(control_input);
    const double residual = thrust_residual(input);
#ifdef PROMETHEUS_WITH_RUST_CORE
    if (!rust_authoritative) {
        update_faults(input, plan_, control, residual);
    }
    RustPostDecision rust_post;
    if (rust_core_) {
        rust_post = rust_core_->post_step(input, plan_.status, control, residual);
    }
    if (rust_authoritative) {
        faults_ = rust_post.faults;
    } else if (comparing && (rust_post.faults != faults_
                             || rust_post.fallback != fallback_for(plan_.status)
                             || !same_command(rust_post.command, control.command))) {
        throw std::runtime_error("Rust fault or actuator decision mismatch");
    }
#else
    update_faults(input, plan_, control, residual);
#endif

    ExecutiveOutput result;
#ifdef PROMETHEUS_WITH_RUST_CORE
    result.command = rust_authoritative ? std::move(rust_post.command) : control.command;
#else
    result.command = control.command;
#endif
    result.telemetry.sequence = input.sequence;
    result.telemetry.time_ns = input.time_ns;
    result.telemetry.mode = mode_;
    result.telemetry.guidance_status = plan_.status;
    result.telemetry.guidance_solve_status = plan_.solve_status;
    result.telemetry.faults = faults_;
    result.telemetry.desired_thrust_n = {desired_thrust_n_.x(), desired_thrust_n_.y(), desired_thrust_n_.z()};
    result.telemetry.target_attitude_nb = {control.target_attitude_nb.w(), control.target_attitude_nb.x(),
                                           control.target_attitude_nb.y(), control.target_attitude_nb.z()};
    result.telemetry.constraint_margin = plan_.constraint_margin;
    result.telemetry.objective = plan_.objective;
    result.telemetry.iterations = plan_.iterations;
    result.telemetry.guidance_updates = guidance_count();
#ifdef PROMETHEUS_WITH_RUST_CORE
    result.telemetry.control_saturated =
        control.saturated || (rust_authoritative && rust_post.safety_limited);
#else
    result.telemetry.control_saturated = control.saturated;
#endif
    result.telemetry.thrust_residual = residual;
    ++control_count_;
    return result;
}

protocol::FlightMode FlightExecutive::mode() const {
    return mode_;
}

std::uint64_t FlightExecutive::control_count() const {
    return control_count_;
}

std::uint64_t FlightExecutive::guidance_count() const {
    return config_.asynchronous_guidance ? guidance_jobs_ : guidance_->solve_count();
}

std::uint64_t FlightExecutive::guidance_deadline_overruns() const {
    return guidance_deadline_overruns_;
}

std::uint64_t FlightExecutive::guidance_drops() const {
    return guidance_drops_;
}

double FlightExecutive::estimated_mass() const {
    return estimated_mass_;
}

}
