#pragma once

#include <prometheus/sim/scenario.hpp>
#include <prometheus/sim/simulator.hpp>

namespace prometheus::test {

inline sim::Scenario scenario() {
    sim::Scenario value;
    value.name = "test";
    value.step_ns = 5'000'000;
    value.duration_ns = 1'000'000'000;
    value.gravity = 0.0;
    value.initial_position = {0.0, 0.0, 100.0};
    value.initial_velocity.setZero();
    value.initial_attitude.setIdentity();
    value.initial_angular_velocity.setZero();
    value.dry_mass = 1000.0;
    value.propellant_mass = 100.0;
    value.dry_com = {0.0, 0.0, 1.0};
    value.wet_com = {0.0, 0.0, 1.2};
    value.dry_inertia = {500.0, 500.0, 500.0};
    value.wet_inertia = {600.0, 600.0, 600.0};
    value.reference_area = 0.0;
    value.drag_coefficient = 0.0;
    value.center_of_pressure.setZero();
    value.aero_damping = 0.0;
    value.air_density = 1.225;
    value.scale_height = 8500.0;
    value.steady_wind.setZero();
    value.gust_amplitude.setZero();
    value.gust_frequency.setZero();
    value.engine_count = 1;
    value.engine_mount_radius = 0.0;
    value.engine_max_thrust = 1000.0;
    value.engine_min_throttle = 0.0;
    value.engine_max_throttle = 1.0;
    value.engine_specific_impulse = 300.0;
    value.engine_ignition_delay_ns = 0;
    value.engine_throttle_time_constant = 0.0;
    value.engine_gimbal_time_constant = 0.0;
    value.engine_throttle_slew = 1000.0;
    value.engine_gimbal_slew = 1000.0;
    value.engine_gimbal_limit = 0.2;
    value.engine_thrust_uncertainty = 0.0;
    value.engine_failure_index = -1;
    value.engine_failure_time_ns = 0;
    value.engine_failure_scale = 1.0;
    value.touchdown_altitude = 0.0;
    value.command_throttle = 0.0;
    value.command_gimbal.setZero();
    value.terminal_horizontal_position_limit = 2.0;
    value.terminal_horizontal_speed_limit = 1.0;
    value.terminal_vertical_speed_limit = 2.0;
    value.terminal_tilt_limit = 0.08726646259971647;
    value.terminal_body_rate_limit = 0.08726646259971647;
    return value;
}

inline void run(sim::Simulator& simulator) {
    while (!simulator.finished()) {
        simulator.sensors();
        const auto sequence = static_cast<protocol::Sequence>(simulator.state().time_ns
                                                              / simulator.scenario().step_ns);
        simulator.advance(sim::configured_command(simulator.scenario(), sequence, simulator.state().time_ns));
    }
}

}
