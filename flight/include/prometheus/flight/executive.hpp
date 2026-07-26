#pragma once

#include <prometheus/flight/control.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>

namespace prometheus::flight {

class GuidanceWorker;
class RustFlightCore;

enum class ExecutiveBackend {
    cpp,
    rust,
    compare
};

struct ExecutiveConfig {
    protocol::TimeNs control_period_ns{5'000'000};
    protocol::TimeNs guidance_period_ns{50'000'000};
    protocol::TimeNs navigation_convergence_ns{500'000'000};
    double terminal_descent_altitude_m{20.0};
    double touchdown_altitude_m{};
    double touchdown_tolerance_m{0.15};
    std::size_t fault_debounce_ticks{3};
    double thrust_residual_limit{0.2};
    bool asynchronous_guidance{};
    std::uintptr_t guidance_affinity_mask{};
    ExecutiveBackend backend{ExecutiveBackend::cpp};
    GuidanceConfig guidance;
    ControlConfig control;
};

struct ExecutiveInput {
    protocol::Sequence sequence{};
    protocol::TimeNs time_ns{};
    protocol::NavigationTelemetry navigation;
    Vector3 angular_rate_b{Vector3::Zero()};
    Vector3 specific_force_b{Vector3::Zero()};
    bool specific_force_valid{};
    protocol::ActuatorAcknowledgement acknowledgement;
    GuidanceFault guidance_fault{GuidanceFault::none};
};

struct ExecutiveOutput {
    protocol::ActuatorCommand command;
    protocol::FlightTelemetry telemetry;
};

class FlightExecutive {
public:
    explicit FlightExecutive(ExecutiveConfig config = {});
    ~FlightExecutive();
    ExecutiveOutput step(const ExecutiveInput& input);
    protocol::FlightMode mode() const;
    std::uint64_t control_count() const;
    std::uint64_t guidance_count() const;
    std::uint64_t guidance_deadline_overruns() const;
    std::uint64_t guidance_drops() const;
    double estimated_mass() const;

private:
    Vector3 acknowledged_thrust(const protocol::ActuatorAcknowledgement& acknowledgement) const;
    void update_thrust_scale(const ExecutiveInput& input);
    void update_mass(const protocol::ActuatorAcknowledgement& acknowledgement);
    void update_mode(const ExecutiveInput& input);
    void update_faults(const ExecutiveInput& input, const GuidancePlan& plan,
                       const ControlOutput& control, double thrust_residual);
    double thrust_residual(const ExecutiveInput& input) const;
    void apply_plan(GuidancePlan plan);
    DescentState guidance_state(const ExecutiveInput& input) const;

    ExecutiveConfig config_;
    std::unique_ptr<Guidance> guidance_;
    std::unique_ptr<GuidanceWorker> guidance_worker_;
    std::unique_ptr<RustFlightCore> rust_core_;
    Controller controller_;
    protocol::FlightMode mode_{protocol::FlightMode::initialization};
    protocol::TimeNs next_guidance_ns_{};
    double estimated_mass_{};
    double thrust_scale_{1.0};
    Vector3 desired_thrust_n_{Vector3::Zero()};
    Vector3 previous_thrust_n_{Vector3::Zero()};
    GuidancePlan plan_;
    protocol::TimeNs navigation_valid_since_ns_{-1};
    std::array<protocol::Sequence, 4> accepted_counts_{};
    std::array<protocol::Sequence, 4> rejected_counts_{};
    std::array<std::size_t, 4> innovation_counts_{};
    std::array<std::size_t, 5> fault_counts_{};
    std::uint32_t faults_{};
    std::uint64_t control_count_{};
    std::uint64_t guidance_jobs_{};
    std::uint64_t guidance_deadline_overruns_{};
    std::uint64_t guidance_drops_{};
    std::optional<protocol::TimeNs> guidance_due_ns_;
};

}
