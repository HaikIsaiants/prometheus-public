#pragma once

#include <prometheus/protocol.hpp>

#include <Eigen/Core>

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace prometheus::flight {

using Vector3 = Eigen::Vector3d;
using Vector7 = Eigen::Matrix<double, 7, 1>;
using Matrix7 = Eigen::Matrix<double, 7, 7>;
using Matrix73 = Eigen::Matrix<double, 7, 3>;

struct DescentState {
    Vector3 position{Vector3::Zero()};
    Vector3 velocity{Vector3::Zero()};
    double mass{};
};

struct DynamicsLinearization {
    DescentState next;
    Matrix7 state_jacobian{Matrix7::Zero()};
    Matrix73 thrust_jacobian{Matrix73::Zero()};
};

struct GuidanceConfig {
    std::size_t horizon_steps{20};
    double horizon_step_s{0.5};
    double solve_period_s{0.05};
    double gravity{9.80665};
    double specific_impulse_s{300.0};
    double dry_mass_kg{1000.0};
    double initial_propellant_kg{100.0};
    double minimum_thrust_n{1000.0};
    double maximum_thrust_n{20'000.0};
    double maximum_gimbal_rad{0.17453292519943295};
    double maximum_tilt_rad{0.2617993877991494};
    double throttle_slew_per_s{1.0};
    double lateral_acceleration_mps2{4.0};
    double glide_slope{0.5};
    double fuel_reserve_fraction{0.03};
    Vector3 target_position{Vector3::Zero()};
    Vector3 target_velocity{0.0, 0.0, -0.5};
    double terminal_horizontal_position_m{2.0};
    double terminal_horizontal_speed_mps{1.0};
    double terminal_vertical_speed_mps{2.0};
    double terminal_altitude_m{0.5};
    std::uint32_t maximum_iterations{1000};
    double solve_time_limit_s{};
};

struct GuidanceKnot {
    DescentState state;
    Vector3 thrust_n{Vector3::Zero()};
};

enum class GuidanceFault {
    none,
    infeasible,
    timeout
};

struct GuidancePlan {
    protocol::GuidanceStatus status{protocol::GuidanceStatus::uninitialized};
    protocol::GuidanceStatus solve_status{protocol::GuidanceStatus::uninitialized};
    std::vector<GuidanceKnot> knots;
    std::array<double, 8> constraint_margin{};
    double objective{};
    std::uint32_t iterations{};
    bool feasible{};
};

DynamicsLinearization linearize_dynamics(const DescentState& state, const Vector3& thrust,
                                         double dt, double gravity, double specific_impulse);

class Guidance {
public:
    explicit Guidance(GuidanceConfig config = {});
    GuidancePlan solve(const DescentState& state, const Vector3& previous_thrust,
                       GuidanceFault fault = GuidanceFault::none);
    const GuidanceConfig& config() const;
    const GuidancePlan& plan() const;
    std::uint64_t solve_count() const;

private:
    GuidancePlan reference(const DescentState& state) const;
    GuidancePlan shifted() const;
    GuidancePlan braking(const DescentState& state, const Vector3& previous_thrust) const;
    std::array<double, 8> margins(const GuidancePlan& plan, const Vector3& previous_thrust) const;
    bool constraints_satisfied(const GuidancePlan& plan, const Vector3& previous_thrust, double tolerance) const;

    GuidanceConfig config_;
    GuidancePlan plan_;
    GuidancePlan fallback_plan_;
    double fallback_elapsed_s_{};
    std::uint64_t solve_count_{};
};

}
