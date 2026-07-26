#pragma once

#include <prometheus/protocol.hpp>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <cstddef>
#include <cstdint>
#include <array>
#include <optional>
#include <string>
#include <vector>

namespace prometheus::sim {

using Vector3 = Eigen::Vector3d;
using Matrix3 = Eigen::Matrix3d;
using Quaternion = Eigen::Quaterniond;
using TimeNs = protocol::TimeNs;

struct SensorModelConfig {
    bool enabled{};
    TimeNs period_ns{5'000'000};
    TimeNs latency_ns{};
    std::array<double, 6> noise_std{};
    std::array<double, 6> bias{};
    std::array<double, 6> bias_walk_std{};
    std::array<double, 6> bias_step{};
    TimeNs bias_step_time_ns{-1};
    std::array<double, 6> quantization{};
    TimeNs dropout_start_ns{-1};
    TimeNs dropout_end_ns{-1};
    TimeNs freeze_start_ns{-1};
    TimeNs freeze_end_ns{-1};
    TimeNs timestamp_fault_start_ns{-1};
    TimeNs timestamp_fault_end_ns{-1};
    TimeNs timestamp_offset_ns{};
};

enum class InjectedFault : std::uint32_t {
    severe_wind = 1U << 0U,
    gnss_dropout = 1U << 1U,
    gnss_bias_step = 1U << 2U,
    radar_altimeter_freeze = 1U << 3U,
    imu_bias_step = 1U << 4U,
    partial_thrust_loss = 1U << 5U,
    disabled_engine = 1U << 6U,
    gimbal_degradation = 1U << 7U,
    guidance_timeout = 1U << 8U
};

struct Scenario {
    std::uint32_t schema_version{1};
    std::string name{"scenario"};
    std::uint64_t seed{1};
    TimeNs step_ns{5'000'000};
    TimeNs duration_ns{1'000'000'000};
    double gravity{9.80665};
    Vector3 initial_position{0.0, 0.0, 100.0};
    Vector3 initial_velocity{Vector3::Zero()};
    Quaternion initial_attitude{Quaternion::Identity()};
    Vector3 initial_angular_velocity{Vector3::Zero()};
    double dry_mass{1000.0};
    double propellant_mass{100.0};
    Vector3 dry_com{0.0, 0.0, 1.0};
    Vector3 wet_com{0.0, 0.0, 1.2};
    Vector3 dry_inertia{500.0, 500.0, 100.0};
    Vector3 wet_inertia{600.0, 600.0, 120.0};
    double reference_area{1.0};
    double drag_coefficient{0.5};
    Vector3 center_of_pressure{0.0, 0.0, 0.8};
    double aero_damping{0.1};
    double air_density{1.225};
    double scale_height{8500.0};
    Vector3 steady_wind{Vector3::Zero()};
    Vector3 gust_amplitude{Vector3::Zero()};
    Vector3 gust_frequency{Vector3::Zero()};
    bool severe_wind{};
    std::size_t engine_count{1};
    double engine_mount_radius{};
    double engine_max_thrust{10'000.0};
    double engine_min_throttle{0.1};
    double engine_max_throttle{1.0};
    double engine_specific_impulse{300.0};
    TimeNs engine_ignition_delay_ns{};
    double engine_throttle_time_constant{};
    double engine_gimbal_time_constant{};
    double engine_throttle_slew{100.0};
    double engine_gimbal_slew{100.0};
    double engine_gimbal_limit{0.1};
    double engine_thrust_uncertainty{};
    int engine_failure_index{-1};
    TimeNs engine_failure_time_ns{};
    double engine_failure_scale{1.0};
    TimeNs engine_gimbal_degradation_time_ns{-1};
    double engine_gimbal_degradation_scale{1.0};
    double touchdown_altitude{};
    double command_throttle{};
    Eigen::Vector2d command_gimbal{Eigen::Vector2d::Zero()};
    double terminal_horizontal_position_limit{2.0};
    double terminal_horizontal_speed_limit{1.0};
    double terminal_vertical_speed_limit{2.0};
    double terminal_tilt_limit{0.08726646259971647};
    double terminal_body_rate_limit{0.08726646259971647};
    SensorModelConfig imu{};
    SensorModelConfig gnss{false, 100'000'000};
    SensorModelConfig barometer{false, 40'000'000};
    SensorModelConfig radar_altimeter{false, 20'000'000};
    bool flight_control_enabled{};
    TimeNs guidance_period_ns{50'000'000};
    std::size_t guidance_horizon_steps{20};
    double guidance_horizon_step_s{0.5};
    Vector3 guidance_target_position{Vector3::Zero()};
    Vector3 guidance_target_velocity{0.0, 0.0, -0.5};
    double guidance_maximum_tilt{0.2617993877991494};
    double guidance_lateral_acceleration{4.0};
    double guidance_glide_slope{0.5};
    double guidance_fuel_reserve{0.03};
    TimeNs guidance_timeout_start_ns{-1};
    TimeNs guidance_timeout_end_ns{-1};
    double terminal_descent_altitude{20.0};
};

struct VehicleState {
    TimeNs time_ns{};
    Vector3 position{Vector3::Zero()};
    Vector3 velocity{Vector3::Zero()};
    Quaternion attitude{Quaternion::Identity()};
    Vector3 angular_velocity{Vector3::Zero()};
    double propellant_mass{};
};

struct StateDerivative {
    Vector3 position{Vector3::Zero()};
    Vector3 velocity{Vector3::Zero()};
    Eigen::Vector4d attitude{Eigen::Vector4d::Zero()};
    Vector3 angular_velocity{Vector3::Zero()};
    double propellant_mass{};
};

struct MassProperties {
    double mass{};
    Vector3 center_of_mass{Vector3::Zero()};
    Matrix3 inertia{Matrix3::Identity()};
    Matrix3 inertia_rate{Matrix3::Zero()};
};

struct EnvironmentSample {
    double density{};
    Vector3 wind{Vector3::Zero()};
};

struct Wrench {
    Vector3 force{Vector3::Zero()};
    Vector3 moment{Vector3::Zero()};
};

struct EngineState {
    bool ignition_requested{};
    bool ignited{};
    TimeNs ignition_request_time_ns{};
    double throttle{};
    double gimbal_x{};
    double gimbal_y{};
    double uncertainty_scale{1.0};
};

struct EngineOutput {
    std::vector<Vector3> forces;
    std::vector<Vector3> mounts;
    double mass_flow{};
    protocol::ActuatorAcknowledgement acknowledgement;
};

struct TelemetrySample {
    VehicleState state;
    MassProperties mass;
    EnvironmentSample environment;
    Wrench engine_wrench;
    Wrench aerodynamic_wrench;
    protocol::ActuatorCommand command;
    protocol::ActuatorAcknowledgement acknowledgement;
    std::vector<protocol::SensorEnvelope> sensors;
    protocol::NavigationTelemetry navigation;
    std::optional<protocol::FlightTelemetry> flight;
    std::uint32_t injected_fault_mask{};
};

struct TerminalReport {
    bool touchdown{};
    TimeNs time_ns{};
    Vector3 position{Vector3::Zero()};
    Vector3 velocity{Vector3::Zero()};
    double tilt{};
    double body_rate{};
    double fuel_reserve{};
    bool constraints_satisfied{};
    std::vector<std::string> violations;
};

struct SimulationResult {
    TerminalReport terminal;
    std::string telemetry_hash;
    std::size_t sample_count{};
    std::size_t navigation_sample_count{};
    double position_rmse_m{};
    double attitude_rmse_deg{};
    std::size_t flight_sample_count{};
    std::size_t guidance_fallback_count{};
    std::size_t failure_sample_count{};
    std::uint32_t flight_mode_mask{};
    std::uint32_t flight_fault_mask{};
    std::uint32_t navigation_mode_mask{};
    std::uint32_t injected_fault_mask{};
    double maximum_gimbal_tracking_error_rad{};
    std::size_t guidance_constraint_violation_count{};
    std::array<double, 8> minimum_guidance_constraint_margin{};
};

}
