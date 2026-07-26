#pragma once

#include <prometheus/flight/guidance.hpp>

#include <Eigen/Geometry>

#include <cstddef>

namespace prometheus::flight {

using Quaternion = Eigen::Quaterniond;

struct ControlConfig {
    std::size_t engine_count{1};
    double engine_maximum_thrust_n{20'000.0};
    double minimum_throttle{0.1};
    double maximum_throttle{1.0};
    double maximum_gimbal_rad{0.17453292519943295};
    double throttle_slew_per_s{1.0};
    double gimbal_slew_radps{0.5};
    double control_step_s{0.005};
    double thrust_lever_arm_m{1.0};
    Vector3 attitude_gain{6000.0, 6000.0, 1000.0};
    Vector3 rate_gain{2500.0, 2500.0, 500.0};
};

struct ControlInput {
    protocol::Sequence sequence{};
    protocol::TimeNs time_ns{};
    bool ignite{};
    Vector3 desired_thrust_n{Vector3::Zero()};
    Quaternion attitude_nb{Quaternion::Identity()};
    Vector3 angular_rate_b{Vector3::Zero()};
};

struct ControlOutput {
    protocol::ActuatorCommand command;
    Quaternion target_attitude_nb{Quaternion::Identity()};
    Vector3 desired_moment_b{Vector3::Zero()};
    bool saturated{};
};

Quaternion thrust_attitude(const Vector3& desired_thrust_n);
Vector3 shortest_quaternion_error(const Quaternion& current, const Quaternion& target);
Vector3 attitude_moment(const Quaternion& current, const Quaternion& target, const Vector3& angular_rate,
                        const Vector3& attitude_gain, const Vector3& rate_gain);

class Controller {
public:
    explicit Controller(ControlConfig config = {});
    ControlOutput update(const ControlInput& input);
    const ControlConfig& config() const;

private:
    ControlConfig config_;
    double throttle_{};
    double gimbal_x_{};
    double gimbal_y_{};
};

}
